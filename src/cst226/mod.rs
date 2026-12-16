//! CST226SE capacitive touch controller driver (LilyGo T4-S3).
//!
//! Async Rust/Embassy port of `TouchDrvCST226` from `SensorLib` /
//! [LilyGo-AMOLED-Series](https://github.com/Xinyuan-LilyGO/LilyGo-AMOLED-Series).
//!
//! # Hardware wiring (LilyGo T4-S3)
//!
//! | Signal | GPIO | Notes |
//! |--------|------|-------|
//! | SDA    | 6    | Shared `I2C0` bus (with SY6970 PMU and QWIIC header) |
//! | SCL    | 7    | Shared `I2C0` bus |
//! | IRQ    | 8    | Active-low touch interrupt |
//! | RST    | 17   | Active-low hardware reset |
//! | I2C addr | `0x5A` | 7-bit address (`DEFAULT_ADDRESS`) |

use embassy_futures::select::select;
use embassy_time::Timer;
use embedded_hal_async::i2c::I2c;
use esp_hal::gpio::{Input, Output};

/// Default 7-bit I2C address of the CST226SE / CST3240 touch controller.
pub const DEFAULT_ADDRESS: u8 = 0x5A;

/// Maximum number of simultaneous touch points reported by the CST226SE.
pub const MAX_TOUCH_POINTS: usize = 5;

const STATUS_REG: u8 = 0x00;
const POINT_BUFFER_SIZE: usize = 28;

const CMD_ENTER_COMMAND_MODE: [u8; 2] = [0xD1, 0x01];
const CMD_SLEEP: [u8; 2] = [0xD1, 0x05];
const CMD_EXIT_COMMAND_MODE: [u8; 2] = [0xD1, 0x09];
const CMD_SOFT_RESET: [u8; 2] = [0xD1, 0x0E];
const CMD_READ_RESOLUTION: [u8; 2] = [0xD1, 0xF8];
const CMD_READ_CHECKCODE: [u8; 2] = [0xD1, 0xFC];
const CMD_READ_CHIP_TYPE: [u8; 2] = [0xD2, 0x04];
const CMD_READ_FW_VERSION: [u8; 2] = [0xD2, 0x08];
const CMD_CLEAR_STATUS: [u8; 2] = [0x00, 0xAB];

const CST226SE_CHIPTYPE: u16 = 0x00A8;
const CST328_CHIPTYPE: u16 = 0x0048;
const CST3240_CHIPTYPE: u16 = 0x3240;

/// Supported controller variants in the CST226 family.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum ChipModel {
    Cst226Se,
    Cst328,
    Cst3240,
}

impl ChipModel {
    pub const fn as_str(self) -> &'static str {
        match self {
            ChipModel::Cst226Se => "CST226SE",
            ChipModel::Cst328 => "CST328",
            ChipModel::Cst3240 => "CST3240",
        }
    }
}

impl core::fmt::Display for ChipModel {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Hardware/firmware metadata read from the CST226 during initialization.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct ChipInfo {
    pub model: ChipModel,
    pub chip_type: u16,
    pub project_id: u16,
    pub fw_version: u32,
    pub checksum: u32,
    pub checkcode: u32,
    pub resolution_x: u16,
    pub resolution_y: u16,
}

/// A single reported touch contact.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct TouchPoint {
    pub x: u16,
    pub y: u16,
    pub pressure: u8,
    pub id: u8,
    pub event: u8,
}

/// Parsed touch report containing up to [`MAX_TOUCH_POINTS`] contacts.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct TouchReport {
    points: [TouchPoint; MAX_TOUCH_POINTS],
    len: usize,
    /// Set when the controller reports the dedicated home/center button frame
    /// (`[0x83, 0x17, ..., 0x80]`).
    pub home_button: bool,
}

impl TouchReport {
    pub fn points(&self) -> &[TouchPoint] {
        &self.points[..self.len]
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn first(&self) -> Option<TouchPoint> {
        self.points().first().copied()
    }
}

/// Coordinate transformation applied to raw touch coordinates.
///
/// Mirrors `TouchDrvInterface::updateXY` in SensorLib:
/// 1. Swap X/Y (if `swap_xy`)
/// 2. Mirror X (`max_x - x`, if `mirror_x`)
/// 3. Mirror Y (`max_y - y`, if `mirror_y`)
/// 4. Clamp to `[0, max_x]` / `[0, max_y]`
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct TouchTransform {
    pub max_x: u16,
    pub max_y: u16,
    pub swap_xy: bool,
    pub mirror_x: bool,
    pub mirror_y: bool,
}

impl TouchTransform {
    /// Identity transform (raw panel coordinates).
    pub const IDENTITY: Self = Self {
        max_x: 0,
        max_y: 0,
        swap_xy: false,
        mirror_x: false,
        mirror_y: false,
    };

    /// Coordinate transform matching `LilyGo_AMOLED::setRotation` (`AMOLED_241`
    /// branch) for the LilyGo T4-S3 (600x450 landscape / 450x600 portrait).
    pub const fn for_t4_s3_rotation(rotation: u8) -> Self {
        match rotation % 4 {
            1 => Self {
                max_x: 450,
                max_y: 600,
                swap_xy: false,
                mirror_x: false,
                mirror_y: false,
            },
            2 => Self {
                max_x: 600,
                max_y: 450,
                swap_xy: true,
                mirror_x: true,
                mirror_y: false,
            },
            3 => Self {
                max_x: 450,
                max_y: 600,
                swap_xy: false,
                mirror_x: true,
                mirror_y: true,
            },
            // Rotation 0 (default landscape, 600x450).
            _ => Self {
                max_x: 600,
                max_y: 450,
                swap_xy: true,
                mirror_x: false,
                mirror_y: true,
            },
        }
    }

    /// Transforms raw coordinates into logical screen coordinates.
    pub fn apply(&self, mut x: u16, mut y: u16) -> (u16, u16) {
        if self.swap_xy {
            core::mem::swap(&mut x, &mut y);
        }
        if self.mirror_x && self.max_x > 0 {
            x = self.max_x.saturating_sub(x);
        }
        if self.mirror_y && self.max_y > 0 {
            y = self.max_y.saturating_sub(y);
        }
        if self.max_x > 0 {
            x = x.min(self.max_x);
        }
        if self.max_y > 0 {
            y = y.min(self.max_y);
        }
        (x, y)
    }
}

/// Touch driver errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error<E> {
    /// Underlying async I2C bus error.
    I2c(E),
    /// Checkcode high halfword did not match `0xCACA`.
    InvalidCheckcode(u32),
    /// Controller reported `0xA5A5A5A5` (no firmware loaded).
    MissingFirmware,
    /// Unrecognized chip type ID (expected CST226SE `0x00A8`, CST328 `0x0048`,
    /// or CST3240 `0x3240`).
    UnknownChip(u16),
}

impl<E: core::fmt::Debug> core::fmt::Display for Error<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::I2c(e) => write!(f, "I2C error: {e:?}"),
            Error::InvalidCheckcode(code) => write!(f, "invalid CST226 checkcode: 0x{code:08X}"),
            Error::MissingFirmware => write!(f, "CST226 chip reports missing firmware"),
            Error::UnknownChip(id) => write!(f, "unknown CST226 chip type: 0x{id:04X}"),
        }
    }
}

/// Async Embassy driver for the CST226SE / CST328 / CST3240 touch controller.
pub struct Cst226<'d, I2C> {
    i2c: I2C,
    addr: u8,
    rst: Option<Output<'d>>,
    irq: Option<Input<'d>>,
    info: ChipInfo,
    transform: TouchTransform,
}

impl<'d, I2C> Cst226<'d, I2C>
where
    I2C: I2c,
{
    /// Resets and initializes the CST226SE at [`DEFAULT_ADDRESS`] (`0x5A`),
    /// configured for LilyGo T4-S3 rotation 0 (600x450 landscape).
    pub async fn new(
        i2c: I2C,
        rst: Option<Output<'d>>,
        irq: Option<Input<'d>>,
    ) -> Result<Self, Error<I2C::Error>> {
        Self::new_with_address(i2c, DEFAULT_ADDRESS, rst, irq).await
    }

    /// Resets and initializes the CST226SE at a custom 7-bit I2C address.
    pub async fn new_with_address(
        i2c: I2C,
        addr: u8,
        rst: Option<Output<'d>>,
        irq: Option<Input<'d>>,
    ) -> Result<Self, Error<I2C::Error>> {
        let mut this = Self {
            i2c,
            addr,
            rst,
            irq,
            info: ChipInfo {
                model: ChipModel::Cst226Se,
                chip_type: 0,
                project_id: 0,
                fw_version: 0,
                checksum: 0,
                checkcode: 0,
                resolution_x: 0,
                resolution_y: 0,
            },
            transform: TouchTransform::for_t4_s3_rotation(0),
        };

        this.reset().await?;
        this.info = this.read_chip_info().await?;
        Ok(this)
    }

    /// Resets the controller via the hardware reset pin (100 ms LOW, 100 ms
    /// HIGH), or falls back to the software reset command (`0xD1 0x0E`, 20 ms)
    /// when no reset pin is provided.
    pub async fn reset(&mut self) -> Result<(), Error<I2C::Error>> {
        if let Some(rst) = self.rst.as_mut() {
            rst.set_low();
            Timer::after_millis(100).await;
            rst.set_high();
            Timer::after_millis(100).await;
        } else {
            self.write_bytes(&CMD_SOFT_RESET).await?;
            Timer::after_millis(20).await;
        }
        Ok(())
    }

    /// Puts the touch controller into deep sleep mode (`0xD1 0x05`).
    ///
    /// Waking from sleep requires a hardware reset via [`wake`](Self::wake) /
    /// [`reset`](Self::reset).
    pub async fn sleep(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_bytes(&CMD_SLEEP).await
    }

    /// Wakes the touch controller from sleep mode by pulsing reset.
    pub async fn wake(&mut self) -> Result<(), Error<I2C::Error>> {
        self.reset().await
    }

    /// Updates coordinate mapping to match `RM690B0::set_rotation(rotation)`.
    pub fn set_rotation(&mut self, rotation: u8) {
        self.transform = TouchTransform::for_t4_s3_rotation(rotation);
    }

    /// Sets a custom coordinate transformation.
    pub fn set_transform(&mut self, transform: TouchTransform) {
        self.transform = transform;
    }

    /// Returns the active coordinate transformation.
    pub fn transform(&self) -> TouchTransform {
        self.transform
    }

    /// Returns chip model, firmware version, and native resolution read at
    /// initialization.
    pub fn info(&self) -> &ChipInfo {
        &self.info
    }

    /// Returns `true` when the active-low IRQ line is currently asserted.
    ///
    /// Always returns `false` if no IRQ pin was configured.
    pub fn is_pressed(&self) -> bool {
        self.irq.as_ref().is_some_and(Input::is_low)
    }

    /// Awaits a touch interrupt (active-low on `IRQ`).
    ///
    /// If no IRQ pin was provided, waits 10 ms to act as a polite polling pace.
    pub async fn wait_for_touch(&mut self) {
        if let Some(irq) = self.irq.as_mut() {
            irq.wait_for_low().await;
        } else {
            Timer::after_millis(10).await;
        }
    }

    /// Awaits the falling edge of the `IRQ` pin (start of a new touch packet).
    ///
    /// If no IRQ pin was provided, waits 10 ms.
    pub async fn wait_for_falling_edge(&mut self) {
        if let Some(irq) = self.irq.as_mut() {
            irq.wait_for_falling_edge().await;
        } else {
            Timer::after_millis(10).await;
        }
    }

    /// Reads the current touch frame from register `0x00` (28 bytes) and
    /// applies the configured coordinate transformation.
    pub async fn read_touch(&mut self) -> Result<TouchReport, Error<I2C::Error>> {
        let mut buf = [0u8; POINT_BUFFER_SIZE];
        self.write_then_read(&[STATUS_REG], &mut buf).await?;

        let mut report = TouchReport::default();

        // Dedicated home/center button packet (mirrors TouchDrvCST226.cpp).
        if buf[0] == 0x83 && buf[1] == 0x17 && buf[5] == 0x80 {
            report.home_button = true;
            return Ok(report);
        }

        if buf[6] != 0xAB || buf[0] == 0xAB || buf[0] == 0x00 || buf[5] == 0x80 {
            return Ok(report);
        }

        let num_points = (buf[5] & 0x7F) as usize;
        if num_points == 0 || num_points > MAX_TOUCH_POINTS {
            self.write_bytes(&CMD_CLEAR_STATUS).await?;
            return Ok(report);
        }

        let mut index = 0usize;
        for i in 0..num_points {
            let raw_x = ((buf[index + 1] as u16) << 4) | (((buf[index + 3] as u16) >> 4) & 0x0F);
            let raw_y = ((buf[index + 2] as u16) << 4) | ((buf[index + 3] as u16) & 0x0F);
            let (x, y) = self.transform.apply(raw_x, raw_y);
            let pressure = buf[index + 4];
            let id = (buf[index] & 0xF0) >> 4;
            let event = buf[index] & 0x0F;

            report.points[i] = TouchPoint {
                x,
                y,
                pressure,
                id,
                event,
            };
            index = if i == 0 { index + 7 } else { index + 5 };
        }
        report.len = num_points;

        Ok(report)
    }

    /// Waits asynchronously until a non-empty touch report (or home button
    /// event) is received.
    ///
    /// Wakes immediately on an active-low `IRQ` edge/level, with a 20 ms
    /// fallback poll so touches are still captured even if an IRQ pulse was
    /// missed.
    pub async fn next_touch(&mut self) -> Result<TouchReport, Error<I2C::Error>> {
        loop {
            let _ = select(self.wait_for_touch(), Timer::after_millis(20)).await;
            let report = self.read_touch().await?;
            if !report.is_empty() || report.home_button {
                return Ok(report);
            }
            // Yield briefly so we do not busy-spin if IRQ stays low across an
            // empty/release status frame.
            Timer::after_millis(10).await;
        }
    }

    /// Runs the CST226 command-mode probe sequence from `TouchDrvCST226::initImpl`.
    async fn read_chip_info(&mut self) -> Result<ChipInfo, Error<I2C::Error>> {
        // Enter command mode.
        self.write_bytes(&CMD_ENTER_COMMAND_MODE).await?;
        Timer::after_millis(10).await;

        let mut buf4 = [0u8; 4];

        self.write_then_read(&CMD_READ_CHECKCODE, &mut buf4).await?;
        let checkcode = u32::from_le_bytes(buf4);

        self.write_then_read(&CMD_READ_RESOLUTION, &mut buf4)
            .await?;
        let resolution_x = u16::from_le_bytes([buf4[0], buf4[1]]);
        let resolution_y = u16::from_le_bytes([buf4[2], buf4[3]]);

        self.write_then_read(&CMD_READ_CHIP_TYPE, &mut buf4).await?;
        let project_id = u16::from_le_bytes([buf4[0], buf4[1]]);
        let chip_type = u16::from_le_bytes([buf4[2], buf4[3]]);

        let mut buf8 = [0u8; 8];
        self.write_then_read(&CMD_READ_FW_VERSION, &mut buf8)
            .await?;
        let fw_version = u32::from_le_bytes([buf8[0], buf8[1], buf8[2], buf8[3]]);
        let checksum = u32::from_le_bytes([buf8[4], buf8[5], buf8[6], buf8[7]]);

        // Always leave command mode before returning an error so the controller
        // is not left stuck in command mode.
        let _ = self.write_bytes(&CMD_EXIT_COMMAND_MODE).await;

        if fw_version == 0xA5A5_A5A5 {
            return Err(Error::MissingFirmware);
        }
        if (checkcode & 0xFFFF_0000) != 0xCACA_0000 {
            return Err(Error::InvalidCheckcode(checkcode));
        }

        let model = match chip_type {
            CST226SE_CHIPTYPE => ChipModel::Cst226Se,
            CST328_CHIPTYPE => ChipModel::Cst328,
            CST3240_CHIPTYPE => ChipModel::Cst3240,
            other => return Err(Error::UnknownChip(other)),
        };

        Ok(ChipInfo {
            model,
            chip_type,
            project_id,
            fw_version,
            checksum,
            checkcode,
            resolution_x,
            resolution_y,
        })
    }

    async fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(self.addr, bytes).await.map_err(Error::I2c)
    }

    async fn write_then_read(
        &mut self,
        write: &[u8],
        read: &mut [u8],
    ) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write_read(self.addr, write, read)
            .await
            .map_err(Error::I2c)
    }
}
