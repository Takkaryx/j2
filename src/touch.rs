//! T4-S3 board wiring for the CST226SE capacitive touch controller, ported
//! from `AMOLED_241_TOUCH_PINS` in `LilyGo_AMOLED.h`.
//!
//! | Signal | GPIO |
//! |--------|------|
//! | SDA    | 6 (shared `I2C0`) |
//! | SCL    | 7 (shared `I2C0`) |
//! | IRQ    | 8 (active low) |
//! | RST    | 17 (active low) |

use esp_hal::gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull};
use esp_hal::i2c::master::Error as EspI2cError;
use esp_hal::peripherals::{GPIO8, GPIO17};

use crate::cst226::{Cst226, Error};
use crate::i2c_bus::SharedI2cDevice;

/// Builds and initializes the CST226SE touch controller on the LilyGo T4-S3.
pub async fn touch_config<'d>(
    i2c: SharedI2cDevice<'d>,
    rst: GPIO17<'d>,
    irq: GPIO8<'d>,
) -> Result<Cst226<'d, SharedI2cDevice<'d>>, Error<EspI2cError>> {
    let rst = Output::new(rst, Level::High, OutputConfig::default());
    let irq = Input::new(irq, InputConfig::default().with_pull(Pull::Up));
    Cst226::new(i2c, Some(rst), Some(irq)).await
}
