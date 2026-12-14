//! RM690B0 2.41-inch AMOLED display driver (LilyGo T4-S3).
//!
//! A Rust port of the RM690B0 QSPI driver from the
//! [LilyGo-AMOLED-Series](https://github.com/Xinyuan-LilyGO/LilyGo-AMOLED-Series)
//! Arduino library, rebuilt on top of `esp-hal` SPI + GDMA and exposing an
//! [`embedded-graphics`](https://crates.io/crates/embedded-graphics)
//! [`DrawTarget<Rgb565>`] (see [`draw_target`]).
//!
//! # Usage
//!
//! Wire up the T4-S3 QSPI pins (see the `display` module of this crate),
//! then:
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
//! ```
//!
//! `mousefood` works out of the box with the same target:
//! `mousefood::EmbeddedBackend::new(&mut display, config)` requires a
//! `'static` `DrawTarget`, so re-anchor the driver first with
//! [`RM690B0::into_static`] (safe as long as no other owner of the
//! SPI2/DMA/GPIO peripherals exists).
//!
//! # Notes
//!
//! - The T-Display "TE" tearing-effect pin (GPIO18) is not used by this
//!   driver, mirroring the C driver which only feeds it to LVGL.
//! - The C driver releases a GPIO14 pin-hold after deep-sleep wakeups;
//!   `esp-hal::init` already resets the RTC/pin domain, so this is not
//!   replicated here.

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
    CMD_BRIGHTNESS, CMD_DISPLAY_ON, CMD_MADCTL, CMD_SLPIN, CMD_SLPOUT, SpiHal, make_cmd_buf,
    make_tx_buf,
};

/// Display errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Underlying `esp-hal` SPI error.
    Spi(SpiError),
    /// DMA buffer configuration failed (e.g. not enough descriptors).
    DmaBuffer(DmaBufError),
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Spi(e) => write!(f, "SPI error: {e:?}"),
            Error::DmaBuffer(e) => write!(f, "DMA buffer error: {e:?}"),
        }
    }
}

/// RM690B0 2.41" AMOLED panel driven over QSPI (LilyGo T4-S3).
///
/// Created with [`RM690B0::new`], which performs the power-on reset and
/// plays the panel initialization sequence. Implements
/// [`embedded_graphics::draw_target::DrawTarget`] for `Rgb565` pixels.
pub struct RM690B0<'d> {
    hal: SpiHal<'d>,
    /// Held so the pins keep their output configuration for the whole
    /// lifetime of the driver (dropping an esp-hal `Output` disconnects
    /// the pin, which would release the power-enable line). Never read,
    /// intentionally kept alive.
    #[allow(dead_code)]
    pwr: Output<'d>,
    #[allow(dead_code)]
    rst: Output<'d>,
    /// Logical width/height and panel offsets for the current rotation.
    width: u16,
    height: u16,
    offset_x: u16,
    offset_y: u16,
    brightness: u8,
}

impl core::fmt::Debug for RM690B0<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RM690B0")
            .field("size", &format_args!("{}x{}", self.width, self.height))
            .field("brightness", &self.brightness)
            .finish()
    }
}

impl<'d> RM690B0<'d> {
    /// Initializes the panel.
    ///
    /// Mirrors `LilyGo_AMOLED::initBUS` + `beginAMOLED_241` from the C
    /// driver: enables the AMOLED power rail (`pwr`, GPIO9 on the T4-S3),
    /// performs the 200/300/200 ms hardware reset on `rst` (GPIO13), builds
    /// the DMA staging buffer, plays [`INIT_SEQUENCE`] with the required
    /// delays, ends at rotation 0 and applies the default brightness.
    ///
    /// `cs` is the QSPI chip-select (GPIO11), idle high.
    pub async fn new(
        spi: SpiDma<'d, Blocking>,
        cs: Output<'d>,
        mut rst: Output<'d>,
        mut pwr: Output<'d>,
    ) -> Result<Self, Error> {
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

        let mut this = Self {
            hal,
            pwr,
            rst,
            width: PANEL_WIDTH,
            height: PANEL_HEIGHT,
            offset_x: ROTATIONS[0].offset_x,
            offset_y: ROTATIONS[0].offset_y,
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

        Ok(this)
    }

    /// Re-anchors this driver to `'static`.
    ///
    /// All `esp-hal` types owned by this driver only carry a zero-sized
    /// lifetime marker; the register blocks, DMA state and pin
    /// configuration are `'static`. This allows the driver to be stored in a
    /// static cell or passed to APIs that require a `'static` `DrawTarget`
    /// (e.g. `mousefood::EmbeddedBackend`).
    ///
    /// # Safety
    ///
    /// The caller must guarantee that this driver is the sole owner of the
    /// SPI2 peripheral, the DMA channel and the GPIO pins it was built
    /// with; no other instance of those peripherals may be alive.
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
        let rot = &ROTATIONS[(rotation % 4) as usize];
        self.offset_x = rot.offset_x;
        self.offset_y = rot.offset_y;
        self.width = rot.width;
        self.height = rot.height;
        self.write_cmd(CMD_MADCTL, &[rot.madctl])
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
    /// Equivalent to `setAddrWindow` in the C driver.
    pub fn set_window(&mut self, x0: u16, y0: u16, x1: u16, y1: u16) -> Result<(), Error> {
        self.hal
            .set_window(self.offset_x, self.offset_y, x0, y0, x1, y1)
    }

    /// Streams raw 16-bit (RGB565) pixels to the panel; call
    /// [`set_window`](Self::set_window) first. Equivalent to `pushColors`
    /// in the C driver (chunked QIO DMA writes with CS held asserted).
    pub fn write_pixels(&mut self, pixels: &[u16]) -> Result<(), Error> {
        self.hal.write_pixels(pixels)
    }
}
