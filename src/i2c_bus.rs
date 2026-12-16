//! Shared async I2C bus wrapper backed by `embassy_sync::mutex::Mutex`.
//!
//! On the LilyGo T4-S3, `I2C0` (GPIO6 SDA / GPIO7 SCL) is shared by the
//! onboard CST226SE touch controller (`0x5A`), the SY6970 PMU (`0x6A`), and
//! the QWIIC header (e.g., SCD4x CO2 sensor in `sense_task`).

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embedded_hal_async::i2c::{ErrorType, I2c as AsyncI2c, Operation};
use esp_hal::i2c::master::{Error as EspI2cError, I2c};
use esp_hal::Async;

/// Shared `I2C0` bus guarded by an async Embassy mutex.
pub type SharedI2cBus = Mutex<CriticalSectionRawMutex, I2c<'static, Async>>;

/// Lightweight handle to a [`SharedI2cBus`] implementing
/// [`embedded_hal_async::i2c::I2c`].
///
/// Each transaction acquires the mutex for its duration, so independent
/// Embassy tasks can safely share the physical bus.
#[derive(Clone, Copy)]
pub struct SharedI2cDevice<'a> {
    bus: &'a SharedI2cBus,
}

impl<'a> SharedI2cDevice<'a> {
    pub const fn new(bus: &'a SharedI2cBus) -> Self {
        Self { bus }
    }
}

impl ErrorType for SharedI2cDevice<'_> {
    type Error = EspI2cError;
}

impl AsyncI2c for SharedI2cDevice<'_> {
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        let mut bus = self.bus.lock().await;
        AsyncI2c::transaction(&mut *bus, address, operations).await
    }
}
