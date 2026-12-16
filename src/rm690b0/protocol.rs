//! Low-level RM690B0 QSPI protocol, ported from `LilyGo_AMOLED.cpp`.
//!
//! The panel speaks a 4-wire QSPI dialect. A transaction consists of an
//! optional command phase, an optional address phase and a data phase; each
//! phase runs on 1, 2 or 4 data lines. The C driver uses:
//!
//! - **Register writes** (`writeCommand`): 8-bit *single-line* command
//!   `0x02`, 24-bit *single-line* address `reg << 8`, single-line data
//!   (1-1-1).
//! - **Pixel writes** (`pushColors`): 8-bit *single-line* command `0x32`,
//!   24-bit *single-line* address `0x002C00`, *quad* data (1-1-4). CS is
//!   asserted once and held across a series of chunked QIO data transfers.
//!
//! NOTE: the C driver sets `SPI_TRANS_MULTILINE_CMD`/`SPI_TRANS_MULTILINE_ADDR`
//! on register writes, which sounds like "quad" but actually means "same line\
//! count as the data phase". Because those transactions carry no
//! `SPI_TRANS_MODE_QIO` flag, the data phase is single-line, so the command and
//! address phases collapse to a single line too. The command/address phases must
//! therefore be driven on **one** line (SIO0), not four — otherwise the panel
//! samples a garbled command and the screen stays blank.

use core::mem::ManuallyDrop;
use core::ops::DerefMut;

use esp_hal::dma::{DmaDescriptor, DmaTxBuf};
use esp_hal::gpio::Output;
use esp_hal::spi::master::{Address, Command, DataMode, SpiDma};
use esp_hal::Blocking;

use crate::rm690b0::Error;

// --- LCD commands ---------------------------------------------------------

pub(super) const CMD_MADCTL: u8 = 0x36; // Memory data access control
pub(super) const CMD_CASET: u8 = 0x2A; // Column address set
pub(super) const CMD_RASET: u8 = 0x2B; // Row address set
pub(super) const CMD_RAMWR: u8 = 0x2C; // Memory (frame buffer) write
pub(super) const CMD_SLPIN: u8 = 0x10; // Sleep in
pub(super) const CMD_SLPOUT: u8 = 0x11; // Sleep out
pub(super) const CMD_DISPLAY_ON: u8 = 0x29; // Display on
pub(super) const CMD_BRIGHTNESS: u8 = 0x51; // Display brightness (0x00-0xFF)

// --- QSPI on-the-wire constants -------------------------------------------

/// Command phase (8 bit, quad) used for register writes.
const REG_WRITE_CMD: u16 = 0x02;
/// Command phase (8 bit, quad) used for the pixel write (RAMWR) transaction.
const RAM_WRITE_CMD: u16 = 0x32;
/// 24-bit quad address carrying the RAMWR command in bits [15:8],
/// exactly `0x002C00` as in the C driver.
const RAM_WRITE_ADDR: u32 = 0x00_2C_00;

// --- DMA staging buffer ----------------------------------------------------

/// Maximum pixels per DMA transfer: 32736 bytes, esp-hal's per-transfer DMA
/// limit. (The C driver chunks at 16384 pixels; we stay just under the limit.)
pub(super) const MAX_CHUNK_PX: usize = 16368;
const MAX_CHUNK_BYTES: usize = MAX_CHUNK_PX * 2;

/// One GDMA descriptor carries up to 4095 bytes, so 8 descriptors cover
/// `MAX_CHUNK_BYTES`.
const DESC_COUNT: usize = 8;

/// DMA descriptors; must live in internal DRAM.
static mut TX_DESCS: [DmaDescriptor; DESC_COUNT] = [DmaDescriptor::EMPTY; DESC_COUNT];
/// Staging buffer for outgoing pixels (big-endian RGB565 wire order).
static mut TX_BUF: [u16; MAX_CHUNK_PX] = [0u16; MAX_CHUNK_PX];

/// Command payloads are tiny (CASET/RASET = 4 bytes, init params <= 5
/// bytes); 16 bytes leaves headroom.
const CMD_BUF_BYTES: usize = 16;
const CMD_DESC_COUNT: usize = 2;

/// Descriptors for the command buffer (internal DRAM).
static mut CMD_DESCS: [DmaDescriptor; CMD_DESC_COUNT] = [DmaDescriptor::EMPTY; CMD_DESC_COUNT];
/// Staging buffer for register-write command + parameter bytes.
static mut CMD_BUF: [u8; CMD_BUF_BYTES] = [0u8; CMD_BUF_BYTES];

/// Creates the DMA TX buffer from the static pixel staging memory.
pub(super) fn make_tx_buf() -> Result<DmaTxBuf, Error> {
    // Descriptors must be in internal DRAM; on the S3 the buffer itself may
    // be in internal DRAM or PSRAM (GDMA can address both).
    //
    // `TX_BUF` is a `[u16; N]` static, so the byte pointer is 2-byte
    // aligned, which is all the DMA and the pixel re-interpretation need.
    #[allow(static_mut_refs)]
    let buf = unsafe {
        let buf: &mut [u16] = &mut TX_BUF;
        DmaTxBuf::new(
            &mut TX_DESCS,
            core::slice::from_raw_parts_mut(buf.as_mut_ptr() as *mut u8, MAX_CHUNK_BYTES),
        )
    };
    buf.map_err(Error::DmaBuffer)
}

/// Creates the DMA buffer for register-write transactions.
///
/// Kept separate from the pixel staging buffer: window setup (CASET/RASET)
/// must not clobber pixels that are about to be streamed.
pub(super) fn make_cmd_buf() -> Result<DmaTxBuf, Error> {
    #[allow(static_mut_refs)]
    let buf = unsafe { DmaTxBuf::new(&mut CMD_DESCS, &mut CMD_BUF) };
    buf.map_err(Error::DmaBuffer)
}

/// QSPI transport state: the SPI peripheral, the CS GPIO and the shared
/// DMA staging buffer.
///
/// `ManuallyDrop` is used because esp-hal's `SpiDma::half_duplex_write`
/// takes both the peripheral and the buffer by value and hands them back
/// once the transfer completes; this wrapper moves them in and out for
/// every transaction.
pub(super) struct SpiHal<'d> {
    spi: ManuallyDrop<SpiDma<'d, Blocking>>,
    cs: Output<'d>,
    /// Staging for pixel streams.
    tx_buf: ManuallyDrop<DmaTxBuf>,
    /// Staging for register writes (small, separate from `tx_buf`).
    cmd_buf: ManuallyDrop<DmaTxBuf>,
}

impl core::fmt::Debug for SpiHal<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SpiHal").finish_non_exhaustive()
    }
}

impl Drop for SpiHal<'_> {
    fn drop(&mut self) {
        unsafe {
            core::ptr::drop_in_place(self.spi.deref_mut());
            core::ptr::drop_in_place(self.tx_buf.deref_mut());
            core::ptr::drop_in_place(self.cmd_buf.deref_mut());
        }
    }
}

/// Which DMA buffer a transaction uses.
#[derive(Clone, Copy)]
enum BufSlot {
    Cmd,
    Pixel,
}

impl<'d> SpiHal<'d> {
    pub(super) fn new(
        spi: SpiDma<'d, Blocking>,
        cs: Output<'d>,
        tx_buf: DmaTxBuf,
        cmd_buf: DmaTxBuf,
    ) -> Self {
        Self {
            spi: ManuallyDrop::new(spi),
            cs,
            tx_buf: ManuallyDrop::new(tx_buf),
            cmd_buf: ManuallyDrop::new(cmd_buf),
        }
    }

    fn put_back(&mut self, slot: BufSlot, spi: SpiDma<'d, Blocking>, buf: DmaTxBuf) {
        self.spi = ManuallyDrop::new(spi);
        match slot {
            BufSlot::Cmd => self.cmd_buf = ManuallyDrop::new(buf),
            BufSlot::Pixel => self.tx_buf = ManuallyDrop::new(buf),
        }
    }

    /// Runs one half-duplex SPI transaction on the given buffer slot.
    ///
    /// The CS line is **not** touched here; callers manage it so that pixel
    /// streams can hold CS asserted across multiple transactions.
    fn transfer(
        &mut self,
        slot: BufSlot,
        data_mode: DataMode,
        cmd: Command,
        addr: Address,
        len: usize,
    ) -> Result<(), Error> {
        let buf = match slot {
            BufSlot::Cmd => unsafe { ManuallyDrop::take(&mut self.cmd_buf) },
            BufSlot::Pixel => unsafe { ManuallyDrop::take(&mut self.tx_buf) },
        };
        let spi = unsafe { ManuallyDrop::take(&mut self.spi) };
        let transfer = spi.half_duplex_write(data_mode, cmd, addr, 0, len, buf);
        let (spi, buf) = match transfer {
            Ok(t) => t.wait(),
            Err((err, spi, buf)) => {
                self.put_back(slot, spi, buf);
                return Err(Error::Spi(err));
            }
        };
        self.put_back(slot, spi, buf);
        Ok(())
    }

    /// Writes a register (`writeCommand` in the C driver).
    ///
    /// Wire format: **single-line** command `0x02`, **single-line** address
    /// `reg << 8`, then the parameter bytes on a single line (1-1-1). The C
    /// driver sets `SPI_TRANS_MULTILINE_CMD|SPI_TRANS_MULTILINE_ADDR` but *no*
    /// `SPI_TRANS_MODE_QIO`, and esp-idf resolves "multiline" to `data_lines`
    /// (= 1 here), so the command and address phases run on one line each.
    /// Driving them on four lines instead makes the panel sample a garbled
    /// command and ignore every register write (blank screen). CS cycles
    /// low/high around the transaction.
    pub(super) fn write_cmd(&mut self, cmd: u8, data: &[u8]) -> Result<(), Error> {
        debug_assert!(data.len() <= CMD_BUF_BYTES, "payload too large");
        self.cmd_buf.deref_mut().fill(data);
        self.cs.set_low();
        let result = self.transfer(
            BufSlot::Cmd,
            DataMode::Single,
            Command::_8Bit(REG_WRITE_CMD, DataMode::Single),
            Address::_24Bit((cmd as u32) << 8, DataMode::Single),
            data.len(),
        );
        self.cs.set_high();
        result
    }

    /// Sets the column/row address window and starts a RAM write
    /// (`setAddrWindow` in the C driver). `offset_x`/`offset_y` are the
    /// rotation-dependent panel offsets applied by the caller.
    pub(super) fn set_window(
        &mut self,
        offset_x: u16,
        offset_y: u16,
        x0: u16,
        y0: u16,
        x1: u16,
        y1: u16,
    ) -> Result<(), Error> {
        let x0 = (x0 as u32 + offset_x as u32) as u16;
        let y0 = (y0 as u32 + offset_y as u32) as u16;
        let x1 = (x1 as u32 + offset_x as u32) as u16;
        let y1 = (y1 as u32 + offset_y as u32) as u16;

        let mut bytes = [0u8; 4];
        bytes[0] = (x0 >> 8) as u8;
        bytes[1] = x0 as u8;
        bytes[2] = (x1 >> 8) as u8;
        bytes[3] = x1 as u8;
        self.write_cmd(CMD_CASET, &bytes)?;

        bytes[0] = (y0 >> 8) as u8;
        bytes[1] = y0 as u8;
        bytes[2] = (y1 >> 8) as u8;
        bytes[3] = y1 as u8;
        self.write_cmd(CMD_RASET, &bytes)?;

        // Start the memory write; the pixels follow via `write_pixels`.
        self.write_cmd(CMD_RAMWR, &[])
    }

    /// The staging buffer as a mutable slice of 16-bit wire-order pixels.
    ///
    /// The RM690B0 expects big-endian RGB565 on the QSPI wire (high byte
    /// `RRRRRGGG` first, low byte `GGGBBBBB` second — matching
    /// `LV_COLOR_16_SWAP 1` / `lv_draw_sw_rgb565_swap` / `setSwapBytes(1)` in
    /// the LilyGo-AMOLED-Series reference). Callers staging host-order `u16`
    /// pixels on the little-endian ESP32-S3 must convert with `.to_be()`.
    pub(super) fn tx_pixels(&mut self) -> &mut [u16] {
        let bytes = self.tx_buf.deref_mut().as_mut_slice();
        // `TX_BUF` is a `[u16; N]` static, so the base pointer is aligned.
        unsafe { core::slice::from_raw_parts_mut(bytes.as_mut_ptr() as *mut u16, bytes.len() / 2) }
    }

    /// Streams `pixels` pixels that already sit at the **start** of the
    /// staging buffer.
    ///
    /// `first` indicates that the RAMWR header (quad command `0x32` + quad
    /// address `0x002C00`) must be prefixed; subsequent chunks while CS stays
    /// asserted are bare QIO data, exactly as in `pushColors` in the C
    /// driver.
    /// Starts/continues a pixel stream. Callers must hold CS asserted for
    /// the whole stream (see [`stream_pixels`](Self::write_pixels)).
    pub(super) fn stream_tx(&mut self, pixels: usize, first: bool) -> Result<(), Error> {
        let bytes = pixels * 2;
        self.tx_buf.deref_mut().set_length(bytes);
        // The RAMWR header (command `0x32` + address `0x002C00`) runs on a
        // single line each, matching the C driver's `pushColors`: it sets
        // `SPI_TRANS_MODE_QIO` (quad *data*) but no MULTILINE flags, so
        // esp-idf keeps the command and address phases on one line (1-1-4).
        let (cmd, addr) = if first {
            (
                Command::_8Bit(RAM_WRITE_CMD, DataMode::Single),
                Address::_24Bit(RAM_WRITE_ADDR, DataMode::Single),
            )
        } else {
            (Command::None, Address::None)
        };
        self.transfer(BufSlot::Pixel, DataMode::Quad, cmd, addr, bytes)
    }

    /// Asserts the CS line (start of a QIO pixel stream).
    pub(super) fn cs_assert(&mut self) {
        self.cs.set_low();
    }

    /// De-asserts the CS line (end of a QIO pixel stream).
    pub(super) fn cs_deassert(&mut self) {
        self.cs.set_high();
    }

    /// Pushes raw 16-bit pixels to the panel, chunked to the DMA transfer
    /// limit (`pushColors` in the C driver). CS is held asserted for the
    /// whole stream.
    pub(super) fn write_pixels(&mut self, pixels: &[u16]) -> Result<(), Error> {
        self.cs.set_low();
        let result = self.stream_pixels(pixels);
        self.cs.set_high();
        result
    }

    fn stream_pixels(&mut self, pixels: &[u16]) -> Result<(), Error> {
        let mut offset = 0;
        let mut first = true;
        while offset < pixels.len() {
            let chunk = core::cmp::min(MAX_CHUNK_PX, pixels.len() - offset);
            let dst = self.tx_pixels();
            for (d, &p) in dst[..chunk]
                .iter_mut()
                .zip(&pixels[offset..offset + chunk])
            {
                *d = p.to_be();
            }
            self.stream_tx(chunk, first)?;
            offset += chunk;
            first = false;
        }
        Ok(())
    }
}
