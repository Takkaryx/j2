//! T4-S3 board wiring for the RM690B0 AMOLED, ported from the
//! `RM690B0_AMOLED` board configuration in the LilyGo-AMOLED-Series
//! library.
//!
//! QSPI pins (as on the T4-S3):
//!
//! | Signal | GPIO |
//! |--------|------|
//! | SCK    | 15   |
//! | D0 (MOSI)  | 14 |
//! | D1 (MISO)  | 10 |
//! | D2         | 16 |
//! | D3         | 12 |
//! | CS         | 11 |
//! | RST        | 13 |
//! | AMOLED power enable | 9  |
//! | TE (unused) | 18 |

use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::peripherals::{DMA_CH0, GPIO9, GPIO10, GPIO11, GPIO12, GPIO13, GPIO14, GPIO15, GPIO16, SPI2};
use esp_hal::spi::master::{Config as SpiConfig, Spi};
use esp_hal::time::Rate;

use crate::rm690b0::{Error, RM690B0};

/// QSPI pixel-clock used by the C driver for the RM690B0.
const QSPI_FREQ: u32 = 36; // MHz

/// Builds the RM690B0 driver for the T4-S3, binds the backing RGB565
/// framebuffer (at least [`crate::rm690b0::FRAMEBUFFER_PIXELS`] `u16`s), and
/// runs the full panel initialization (power on, reset, init sequence, clear).
#[allow(clippy::too_many_arguments)] // board wiring takes every display pin
pub async fn display_config<'d>(
    mosi: GPIO14<'d>,
    miso: GPIO10<'d>,
    sck: GPIO15<'d>,
    cs: GPIO11<'d>,
    sio2: GPIO16<'d>,
    sio3: GPIO12<'d>,
    rst: GPIO13<'d>,
    pwr: GPIO9<'d>,
    dma: DMA_CH0<'d>,
    spi: SPI2<'d>,
    framebuffer: &'d mut [u16],
) -> Result<RM690B0<'d>, Error> {
    // The panel uses all four data lines; in esp-hal those are SIO0-SIO3.
    // CS is handled manually by the driver (it must stay asserted across
    // chunked pixel streams), so no CS pin is attached to the SPI driver.
    let spi = Spi::new(spi, SpiConfig::default().with_frequency(Rate::from_mhz(QSPI_FREQ)))
        .expect("failed to initialize SPI2")
        .with_sck(sck)
        .with_sio0(mosi)
        .with_sio1(miso)
        .with_sio2(sio2)
        .with_sio3(sio3)
        .with_dma(dma);

    let cs = Output::new(cs, Level::High, OutputConfig::default());
    let rst = Output::new(rst, Level::High, OutputConfig::default());
    let pwr = Output::new(pwr, Level::High, OutputConfig::default());

    RM690B0::new(spi, cs, rst, pwr, framebuffer).await
}
