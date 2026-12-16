use embassy_sync::watch::DynReceiver;
use embassy_time::{Delay, Duration, Timer};
use libscd::asynchronous::scd4x::Scd4x;
use rtt_target::rprintln;
use serde::Serialize;

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, watch::Watch};

use crate::i2c_bus::SharedI2cDevice;

#[derive(Clone, Default, Serialize)]
pub struct SensorData {
    pub co2: u16,
    pub humidity: u16,
    pub temperature: u16,
    pub time: u64,
}

const C02_CONSUMERS: usize = 1;
static C02: Watch<CriticalSectionRawMutex, SensorData, C02_CONSUMERS> = Watch::new();

pub fn get_receiver() -> Option<DynReceiver<'static, SensorData>> {
    C02.dyn_receiver()
}

#[embassy_executor::task]
pub async fn sense_task(i2c: SharedI2cDevice<'static>) -> ! {
    let mut c02_sensor = Scd4x::new(i2c, Delay);
    Timer::after_millis(50).await;

    let _ = c02_sensor.stop_periodic_measurement().await;

    Timer::after_millis(100).await;

    rprintln!(
        "Sensor Serial number: {:?}",
        c02_sensor.serial_number().await
    );

    if let Err(e) = c02_sensor.start_periodic_measurement().await {
        rprintln!("Failed to start periodic measurement: {:?}", e);
    }

    let tx = C02.sender();
    loop {
        match c02_sensor.data_ready().await {
            Ok(true) => match c02_sensor.read_measurement().await {
                Ok(m) => {
                    let current_time_ms = embassy_time::Instant::now().as_millis();
                    rprintln!(
                        "C02: {}, Humidity: {}, Temperature: {}",
                        m.co2,
                        m.humidity as u16,
                        m.temperature as u16
                    );
                    tx.send(SensorData {
                        co2: m.co2,
                        humidity: m.humidity as u16,
                        temperature: m.temperature as u16,
                        time: current_time_ms,
                    });
                }
                Err(e) => rprintln!("SCD4x read_measurement error: {:?}", e),
            },
            Ok(false) => {}
            Err(e) => rprintln!("SCD4x data_ready error: {:?}", e),
        }
        Timer::after(Duration::from_secs(1)).await;
    }
}
