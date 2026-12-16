//! RM690B0 2.41-inch AMOLED display driver (LilyGo T4-S3).
//!
//! A Rust port of the RM690B0 QSPI driver from the
//! [LilyGo-AMOLED-Series](https://github.com/Xinyuan-LilyGO/LilyGo-AMOLED-Series)
//! Arduino library, rebuilt on top of `esp-hal` SPI + GDMA and exposing an
//! [`embedded-graphics`](https://crates.io/crates/embedded-graphics)
//! [`DrawTarget<Rgb565>`] (see [`draw_target`]).
//!
//! # Framebuffer & 2×2 Alignment
//!
//! The RM690B0 controller requires partial-update windows (`CASET`/`RASET`) to
//! start on even coordinates and end on odd coordinates (even width and even
//! height, ≥ 2×2 pixels — the same reason `LV_Helper.cpp` installs
//! `lv_rounder_cb`). To support arbitrary 1-pixel `embedded-graphics` primitives
//! (`Circle`, `Triangle`, `Text`, lines) without corrupting neighboring pixels,
//! the driver renders into a caller-supplied RGB565 framebuffer (540 KB in the
//! T4-S3's 8 MB OPI PSRAM) and streams the 2×2-aligned dirty region over QSPI
//! DMA when [`RM690B0::flush`] is called.
//!
//! # Usage
//!
//! ```ignore
//! use j2::rm690b0::RM690B0;
//! use embedded_graphics::prelude::*;
//!
//! let mut display = /* ... */;          // RM690B0<'d>
//! display.clear(Rgb565::BLACK)?;
//! Rectangle::new(Point::new(10, 10), Size::new(200, 100))
//!     .into_styled(PrimitiveStyle::with_stroke(Rgb565::WHITE, 2))
//!     .draw(&mut display)?;
//! display.flush()?;
//! ```
//!
//! `mousefood` works out of the box with the same target by calling
//! `display.flush()` inside `EmbeddedBackendConfig::flush_callback`.

#![allow(static_mut_refs)]

mod draw_target;
mod init;
mod protocol;

use embassy_time::Timer;
use esp_hal::dma::DmaBufError;
use esp_hal::gpio::Output;
use esp_hal::spi::master::SpiDma;
use esp_hal::spi::Error as SpiError;
use esp_hal::Blocking;

pub use init::DEFAULT_BRIGHTNESS;

use init::{INIT_SEQUENCE, PANEL_HEIGHT, PANEL_WIDTH, ROTATIONS};
use protocol::{
    CMD_BRIGHTNESS, CMD_DISPLAY_ON, CMD_MADCTL, CMD_SLPIN, CMD_SLPOUT, MAX_CHUNK_PX, SpiHal,
    make_cmd_buf, make_tx_buf,
};

/// Number of `u16` pixels in the full-panel RGB565 framebuffer (`600 * 450`).
pub const FRAMEBUFFER_PIXELS: usize = (PANEL_WIDTH as usize) * (PANEL_HEIGHT as usize);

/// Display errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Underlying `esp-hal` SPI error.
    Spi(SpiError),
    /// DMA buffer configuration failed (e.g. not enough descriptors).
    DmaBuffer(DmaBufError),
    /// Provided framebuffer slice is smaller than [`FRAMEBUFFER_PIXELS`].
    FramebufferTooSmall,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Spi(e) => write!(f, "SPI error: {e:?}"),
            Error::DmaBuffer(e) => write!(f, "DMA buffer error: {e:?}"),
            Error::FramebufferTooSmall => write!(
                f,
                "framebuffer too small (need at least {FRAMEBUFFER_PIXELS} u16 pixels)"
            ),
        }
    }
}

/// RM690B0 2.41" AMOLED panel driven over QSPI (LilyGo T4-S3).
///
/// Created with [`RM690B0::new`], which performs the power-on reset, plays the
/// panel initialization sequence, clears the backing framebuffer to black, and
/// flushes it. Implements [`embedded_graphics::draw_target::DrawTarget`] for
/// `Rgb565` pixels; call [`RM690B0::flush`] to push dirty pixels to the panel.
pub struct RM690B0<'d> {
    hal: SpiHal<'d>,
    /// Backing framebuffer in big-endian RGB565 wire order (`600 * 450` pixels).
    fb: &'d mut [u16],
    /// Inclusive dirty rectangle `(x0, y0, x1, y1)` awaiting [`Self::flush`].
    dirty: Option<(u16, u16, u16, u16)>,
    /// Held so the pins keep their output configuration for the whole
    /// lifetime of the driver (dropping an esp-hal `Output` disconnects
    /// the pin, which would release the power-enable line). Never read,
    /// intentionally kept alive.
    #[allow(dead_code)]
    pwr: Output<'d>,
    #[allow(dead_code)]
    rst: Output<'d>,
    /// Logical width/height, offsets and rotation index.
    width: u16,
    height: u16,
    offset_x: u16,
    offset_y: u16,
    rotation: u8,
    brightness: u8,
}

impl core::fmt::Debug for RM690B0<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RM690B0")
            .field("size", &format_args!("{}x{}", self.width, self.height))
            .field("rotation", &self.rotation)
            .field("brightness", &self.brightness)
            .finish()
    }
}

impl<'d> RM690B0<'d> {
    /// Initializes the panel and binds `framebuffer` (at least
    /// [`FRAMEBUFFER_PIXELS`] `u16` elements, typically carved from OPI PSRAM).
    ///
    /// Mirrors `LilyGo_AMOLED::initBUS` + `beginAMOLED_241` from the C
    /// driver: enables the AMOLED power rail (`pwr`, GPIO9 on the T4-S3),
    /// performs the 200/300/200 ms hardware reset on `rst` (GPIO13), builds
    /// the DMA staging buffer, plays [`INIT_SEQUENCE`] with the required
    /// delays, ends at rotation 0, applies default brightness, and clears the
    /// screen to black.
    ///
    /// `cs` is the QSPI chip-select (GPIO11), idle high.
    pub async fn new(
        spi: SpiDma<'d, Blocking>,
        cs: Output<'d>,
        mut rst: Output<'d>,
        mut pwr: Output<'d>,
        framebuffer: &'d mut [u16],
    ) -> Result<Self, Error> {
        if framebuffer.len() < FRAMEBUFFER_PIXELS {
            return Err(Error::FramebufferTooSmall);
        }

        // Enable the AMOLED regulator (PMIC enable pin).
        pwr.set_high();

        // Hardware reset as in the C driver: 200 ms HIGH, 300 ms LOW,
        // 200 ms HIGH.
        rst.set_high();
        Timer::after_millis(200).await;
        rst.set_low();
        Timer::after_millis(300).await;
        rst.set_high();
        Timer::after_millis(200).await;

        let hal = SpiHal::new(spi, cs, make_tx_buf()?, make_cmd_buf()?);

        // Initialize PSRAM framebuffer to black so untouched pixels are never
        // random boot garbage.
        let fb = &mut framebuffer[..FRAMEBUFFER_PIXELS];
        fb.fill(0);

        let mut this = Self {
            hal,
            fb,
            dirty: None,
            pwr,
            rst,
            width: PANEL_WIDTH,
            height: PANEL_HEIGHT,
            offset_x: ROTATIONS[0].offset_x,
            offset_y: ROTATIONS[0].offset_y,
            rotation: 0,
            brightness: DEFAULT_BRIGHTNESS,
        };

        for &(cmd, params, delay_ms) in INIT_SEQUENCE {
            this.write_cmd(cmd, params)?;
            if delay_ms > 0 {
                Timer::after_millis(u64::from(delay_ms)).await;
            }
        }

        // The C driver ends initialization with `setRotation(0)`.
        this.set_rotation(0)?;
        this.set_brightness(this.brightness)?;
        this.flush_all()?;

        Ok(this)
    }

    /// Re-anchors this driver to `'static`.
    ///
    /// # Safety
    ///
    /// The caller must guarantee that this driver is the sole owner of the
    /// SPI2 peripheral, DMA channel, GPIO pins, and the backing framebuffer
    /// slice (which must live for `'static`, e.g., carved from PSRAM).
    pub unsafe fn into_static(self) -> RM690B0<'static> {
        core::mem::transmute(self)
    }

    /// Logical width in pixels (depends on the current rotation).
    pub fn width(&self) -> u16 {
        self.width
    }

    /// Logical height in pixels (depends on the current rotation).
    pub fn height(&self) -> u16 {
        self.height
    }

    /// Sets the panel brightness (0-255, register 0x51).
    pub fn set_brightness(&mut self, level: u8) -> Result<(), Error> {
        self.brightness = level;
        self.write_cmd(CMD_BRIGHTNESS, &[level])
    }

    /// Current brightness level (0-255).
    pub fn brightness(&self) -> u8 {
        self.brightness
    }

    /// Sets the display rotation (0-3) and updates the logical
    /// width/height/offsets, as in the C driver's `AMOLED_241` branch.
    pub fn set_rotation(&mut self, rotation: u8) -> Result<(), Error> {
        let rotation = rotation % 4;
        let rot = &ROTATIONS[rotation as usize];
        self.rotation = rotation;
        self.offset_x = rot.offset_x;
        self.offset_y = rot.offset_y;
        self.width = rot.width;
        self.height = rot.height;
        self.mark_full_dirty();
        self.write_cmd(CMD_MADCTL, &[rot.madctl])
    }

    /// Current display rotation (0-3).
    pub fn rotation(&self) -> u8 {
        self.rotation
    }

    /// Flushes the accumulated dirty region of the framebuffer to the panel.
    ///
    /// Coordinates are rounded outward to 2×2 pixel boundaries (even start, odd
    /// end) and transmitted in even-row DMA chunks to satisfy the RM690B0
    /// `CASET`/`RASET` alignment requirement.
    pub fn flush(&mut self) -> Result<(), Error> {
        let Some((rx0, ry0, rx1, ry1)) = self.dirty.take() else {
            return Ok(());
        };

        // Round outward to even start / odd end (matching LV_Helper's
        // `lv_rounder_cb`). Both `width` and `height` are even (600 / 450),
        // so `width - 1` and `height - 1` are always odd.
        let x0 = rx0 & !1;
        let y0 = ry0 & !1;
        let x1 = (rx1 | 1).min(self.width - 1);
        let y1 = (ry1 | 1).min(self.height - 1);

        let w = (x1 - x0 + 1) as usize;
        let stride = self.width as usize;

        // Round rows per DMA transfer DOWN to an even count so every chunk has
        // even `y0` and odd `y1` (for w <= 600, MAX_CHUNK_PX / w >= 27 -> 26).
        let max_rows = (MAX_CHUNK_PX / w) & !1;
        debug_assert!(max_rows >= 2);

        let mut y = y0;
        while y <= y1 {
            let remaining = (y1 - y + 1) as usize;
            let rows = remaining.min(max_rows);
            let batch_y1 = y + rows as u16 - 1;

            {
                let dst = self.hal.tx_pixels();
                for row in 0..rows {
                    let src_off = (y as usize + row) * stride + x0 as usize;
                    let dst_off = row * w;
                    dst[dst_off..dst_off + w].copy_from_slice(&self.fb[src_off..src_off + w]);
                }
            }

            if let Err(e) =
                self.hal
                    .set_window(self.offset_x, self.offset_y, x0, y, x1, batch_y1)
            {
                self.dirty = Some((x0, y, x1, y1));
                return Err(e);
            }
            self.hal.cs_assert();
            let result = self.hal.stream_tx(rows * w, true);
            self.hal.cs_deassert();
            if let Err(e) = result {
                self.dirty = Some((x0, y, x1, y1));
                return Err(e);
            }

            y += rows as u16;
        }

        Ok(())
    }

    /// Marks the entire framebuffer dirty and flushes it to the panel.
    pub fn flush_all(&mut self) -> Result<(), Error> {
        self.mark_full_dirty();
        self.flush()
    }

    /// Expands the tracked dirty bounding box to include `(x0..=x1, y0..=y1)`.
    pub(super) fn mark_dirty(&mut self, x0: u16, y0: u16, x1: u16, y1: u16) {
        self.dirty = Some(match self.dirty {
            Some((dx0, dy0, dx1, dy1)) => (dx0.min(x0), dy0.min(y0), dx1.max(x1), dy1.max(y1)),
            None => (x0, y0, x1, y1),
        });
    }

    /// Marks the full visible panel area dirty.
    pub(super) fn mark_full_dirty(&mut self) {
        self.dirty = Some((0, 0, self.width - 1, self.height - 1));
    }

    /// Puts the panel into sleep mode (0x10).
    pub fn sleep(&mut self) -> Result<(), Error> {
        self.write_cmd(CMD_SLPIN, &[0x00])
    }

    /// Wakes the panel from sleep mode (0x11).
    ///
    /// The panel needs ~120 ms after this command before it can be driven;
    /// `new` already applies that delay during initialization.
    pub fn wake(&mut self) -> Result<(), Error> {
        self.write_cmd(CMD_SLPOUT, &[0x00])
    }

    /// Turns the display on (0x29).
    pub fn display_on(&mut self) -> Result<(), Error> {
        self.write_cmd(CMD_DISPLAY_ON, &[])
    }

    /// Writes a register with zero or more parameter bytes.
    ///
    /// Low-level escape hatch equivalent to `writeCommand` in the C driver.
    pub fn write_cmd(&mut self, cmd: u8, data: &[u8]) -> Result<(), Error> {
        self.hal.write_cmd(cmd, data)
    }

    /// Sets the memory write window (inclusive `x0..=x1`, `y0..=y1`) in
    /// logical coordinates and starts a RAM write; raw pixels can then be
    /// streamed with [`write_pixels`](Self::write_pixels).
    ///
    /// Note: the RM690B0 requires `x0`/`y0` even and `x1`/`y1` odd.
    /// Equivalent to `setAddrWindow` in the C driver.
    pub fn set_window(&mut self, x0: u16, y0: u16, x1: u16, y1: u16) -> Result<(), Error> {
        self.hal
            .set_window(self.offset_x, self.offset_y, x0, y0, x1, y1)
    }

    /// Streams host-order 16-bit (RGB565) pixels to the panel (converting to
    /// big-endian wire order); call [`set_window`](Self::set_window) first.
    /// Equivalent to `pushColors` in the C driver (chunked QIO DMA writes with
    /// CS held asserted).
    pub fn write_pixels(&mut self, pixels: &[u16]) -> Result<(), Error> {
        self.hal.write_pixels(pixels)
    }
}
