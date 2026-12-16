#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]

use j2::i2c_bus::{SharedI2cBus, SharedI2cDevice};
use j2::rm690b0::{FRAMEBUFFER_PIXELS, RM690B0};
use j2::{
    config_wifi, connection, display_config, net_task, sense_task, touch_config, udp_broadcast,
};

use embassy_executor::Spawner;
use embassy_sync::mutex::Mutex;
use embassy_time::Timer;
use esp_hal::{
    clock::CpuClock,
    i2c::master::{Config as I2cConfig, I2c},
    timer::systimer::SystemTimer,
};
use rtt_target::rprintln;
use static_cell::StaticCell;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

extern crate alloc;

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal_embassy::main]
async fn main(spawner: Spawner) {
    // generator version: 0.5.0

    // Channel 0 carries the `rprintln!` text log, channel 1 (named "defmt") carries
    // defmt frames; probe-rs decodes the channel named "defmt" as defmt log output.
    let channels = rtt_target::rtt_init! {
        up: {
            0: {
                size: 1024,
                mode: rtt_target::ChannelMode::NoBlockSkip,
                name: "Terminal"
            }
            1: {
                size: 1024,
                mode: rtt_target::ChannelMode::NoBlockSkip,
                name: "defmt"
            }
        }
    };
    rtt_target::set_print_channel(channels.up.0);
    rtt_target::set_defmt_channel(channels.up.1);

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    defmt::info!("j2 starting");

    esp_alloc::heap_allocator!(size: 64 * 1024);
    esp_alloc::heap_allocator!(#[unsafe(link_section = ".dram2_uninit")] size: 64 * 1024);

    let timer0 = SystemTimer::new(peripherals.SYSTIMER);
    esp_hal_embassy::init(timer0.alarm0);

    rprintln!("Embassy initialized!");

    let (stack, wifi_controller, runner) =
        config_wifi(peripherals.RNG, peripherals.TIMG0, peripherals.WIFI);

    spawner.spawn(connection(wifi_controller)).ok();
    spawner.spawn(net_task(runner)).ok();
    spawner.spawn(udp_broadcast(stack)).ok();

    // Shared I2C0 bus on GPIO6 (SDA) / GPIO7 (SCL) used by both the onboard
    // CST226SE touch controller and external QWIIC sensors (SCD4x).
    let i2c = I2c::new(peripherals.I2C0, I2cConfig::default())
        .expect("failed to begin I2C0")
        .with_sda(peripherals.GPIO6)
        .with_scl(peripherals.GPIO7)
        .into_async();
    static I2C_BUS: StaticCell<SharedI2cBus> = StaticCell::new();
    let i2c_bus = I2C_BUS.init(Mutex::new(i2c));

    spawner.must_spawn(sense_task(SharedI2cDevice::new(i2c_bus)));

    // Carve the 540 KB RGB565 display framebuffer from the T4-S3's 8 MB OPI PSRAM.
    let (psram_ptr, psram_len) = esp_hal::psram::psram_raw_parts(&peripherals.PSRAM);
    rprintln!("PSRAM detected: {} bytes at {:p}", psram_len, psram_ptr);
    assert!(
        psram_len >= FRAMEBUFFER_PIXELS * core::mem::size_of::<u16>(),
        "OPI PSRAM too small or not initialized (got {psram_len} bytes)"
    );
    assert!(
        (psram_ptr as usize) % core::mem::align_of::<u16>() == 0,
        "PSRAM base pointer not 2-byte aligned"
    );
    // Safe: `peripherals.PSRAM` is exclusively owned here and never added to the
    // global heap, so no other code aliases this PSRAM region.
    let framebuffer: &'static mut [u16] =
        unsafe { core::slice::from_raw_parts_mut(psram_ptr as *mut u16, FRAMEBUFFER_PIXELS) };

    // Initialize the 2.41" AMOLED over QSPI (36 MHz).
    let display = display_config(
        peripherals.GPIO14,
        peripherals.GPIO10,
        peripherals.GPIO15,
        peripherals.GPIO11,
        peripherals.GPIO16,
        peripherals.GPIO12,
        peripherals.GPIO13,
        peripherals.GPIO9,
        peripherals.DMA_CH0,
        peripherals.SPI2,
        framebuffer,
    )
    .await
    .expect("failed to initialize the display");

    rprintln!(
        "Display ready: {}x{} px, brightness {}",
        display.width(),
        display.height(),
        display.brightness()
    );

    // Re-anchor the driver to 'static so it can live in a static cell and be
    // shared with APIs that require a 'static DrawTarget (mousefood).
    //
    // Safe: this task is the sole owner of SPI2, DMA_CH0 and the display
    // pins for the rest of the program.
    let display = unsafe { display.into_static() };

    static DISPLAY: StaticCell<RM690B0<'static>> = StaticCell::new();
    let display = DISPLAY.init(display);

    // Demo 1: embedded-graphics primitives.
    embedded_graphics_demo(display).await;

    // Demo 2: mousefood terminal backend on the same target.
    mousefood_demo(display);

    // Initialize the CST226SE capacitive touch controller on the shared I2C0 bus.
    {
        use alloc::format;
        use embedded_graphics::{
            mono_font::{ascii::FONT_10X20, MonoTextStyle},
            pixelcolor::Rgb565,
            prelude::*,
            primitives::{Circle, PrimitiveStyle, Rectangle},
            text::{Baseline, Text},
        };

        match touch_config(
            SharedI2cDevice::new(i2c_bus),
            peripherals.GPIO17,
            peripherals.GPIO8,
        )
        .await
        {
            Ok(mut touch) => {
                touch.set_rotation(display.rotation());
                let info = touch.info();
                let status = format!(
                    "Touch ready: {} ({}x{}) fw 0x{:08X}",
                    info.model, info.resolution_x, info.resolution_y, info.fw_version
                );
                rprintln!("{}", status);
                let _ = Text::with_baseline(
                    &status,
                    Point::new(10, 90),
                    MonoTextStyle::new(&FONT_10X20, Rgb565::GREEN),
                    Baseline::Top,
                )
                .draw(display);
                let _ = display.flush();

                // Interactive touch loop: draw a cyan marker at each touch point
                // and display the latest coordinates.
                loop {
                    match touch.next_touch().await {
                        Ok(report) => {
                            if report.home_button {
                                rprintln!("Touch: home button");
                            }
                            for pt in report.points() {
                                rprintln!(
                                    "Touch id={} ({}, {}) pressure={} event={}",
                                    pt.id,
                                    pt.x,
                                    pt.y,
                                    pt.pressure,
                                    pt.event
                                );
                                let _ = Circle::with_center(
                                    Point::new(pt.x as i32, pt.y as i32),
                                    10,
                                )
                                .into_styled(PrimitiveStyle::with_fill(Rgb565::CYAN))
                                .draw(display);
                            }
                            if let Some(pt) = report.first() {
                                let _ = Rectangle::new(Point::new(10, 120), Size::new(340, 24))
                                    .into_styled(PrimitiveStyle::with_fill(Rgb565::BLACK))
                                    .draw(display);
                                let coord = format!("X: {:3}  Y: {:3}  P: {:3}", pt.x, pt.y, pt.pressure);
                                let _ = Text::with_baseline(
                                    &coord,
                                    Point::new(10, 120),
                                    MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE),
                                    Baseline::Top,
                                )
                                .draw(display);
                            }
                            let _ = display.flush();
                        }
                        Err(e) => {
                            rprintln!("Touch read error: {}", e);
                            Timer::after_millis(50).await;
                        }
                    }
                }
            }
            Err(e) => {
                let msg = format!("Touch init failed: {}", e);
                rprintln!("{}", msg);
                let _ = Text::with_baseline(
                    &msg,
                    Point::new(10, 90),
                    MonoTextStyle::new(&FONT_10X20, Rgb565::RED),
                    Baseline::Top,
                )
                .draw(display);
                let _ = display.flush();
                loop {
                    Timer::after_secs(1).await;
                }
            }
        }
    }
}

/// Draws a few embedded-graphics primitives (text, rectangles, circle,
/// triangle) and holds them on screen for a couple of seconds.
async fn embedded_graphics_demo(display: &mut RM690B0<'static>) {
    use embedded_graphics::{
        mono_font::{ascii::FONT_10X20, MonoTextStyle},
        pixelcolor::{Rgb565, Rgb888},
        prelude::*,
        primitives::{Circle, PrimitiveStyleBuilder, Rectangle, Triangle},
        text::{Baseline, Text},
    };

    display
        .clear(Rgb565::from(Rgb888::new(5, 5, 20)))
        .expect("clear failed");

    let title_style = MonoTextStyle::new(&FONT_10X20, Rgb565::from(Rgb888::new(80, 255, 120)));
    Text::with_baseline(
        "LilyGo T4-S3 / RM690B0",
        Point::new(20, 20),
        title_style,
        Baseline::Top,
    )
    .draw(display)
    .expect("text draw failed");

    // A row of colored panels (fast path: fill_solid -> fill_contiguous).
    let palette = [
        Rgb565::from(Rgb888::new(255, 64, 96)),
        Rgb565::from(Rgb888::new(255, 160, 0)),
        Rgb565::from(Rgb888::new(0, 200, 80)),
        Rgb565::from(Rgb888::new(0, 128, 255)),
        Rgb565::from(Rgb888::new(160, 0, 255)),
    ];
    for (i, color) in palette.iter().enumerate() {
        let x = 20 + (i * 112) as i32;
        Rectangle::new(Point::new(x, 90), Size::new(100, 120))
            .into_styled(
                PrimitiveStyleBuilder::new()
                    .fill_color(*color)
                    .stroke_color(Rgb565::WHITE)
                    .stroke_width(2)
                    .build(),
            )
            .draw(display)
            .expect("rectangle draw failed");
    }

    Circle::new(Point::new(320, 260), 150)
        .into_styled(
            PrimitiveStyleBuilder::new()
                .stroke_color(Rgb565::WHITE)
                .stroke_width(3)
                .fill_color(Rgb565::from(Rgb888::new(30, 30, 80)))
                .build(),
        )
        .draw(display)
        .expect("circle draw failed");

    Triangle::new(
        Point::new(120, 260),
        Point::new(240, 260),
        Point::new(180, 380),
    )
    .into_styled(
        PrimitiveStyleBuilder::new()
            .stroke_color(Rgb565::CYAN)
            .stroke_width(2)
            .fill_color(Rgb565::from(Rgb888::new(0, 40, 60)))
            .build(),
    )
    .draw(display)
    .expect("triangle draw failed");

    display.flush().expect("flush failed");

    rprintln!("embedded-graphics demo rendered");
    Timer::after_millis(2000).await;
}

/// Runs a small terminal-style frame through `mousefood::EmbeddedBackend`,
/// which draws directly into the `DrawTarget` implementation of the panel.
///
/// Note: the full `ratatui::Terminal` double-buffers every cell in a heap
/// buffer (~500 kB for 600x450), which does not fit in internal RAM on this
/// esp-hal version (PSRAM support is quad-only here, the T4-S3 has OPI).
/// Drawing backend cells directly keeps the demo heap-light; switch to a
/// real `ratatui` app once PSRAM is enabled.
fn mousefood_demo(display: &mut RM690B0<'static>) {
    use alloc::boxed::Box;
    use alloc::string::ToString;
    use alloc::vec::Vec;
    use mousefood::{EmbeddedBackend, EmbeddedBackendConfig};
    use ratatui_core::backend::Backend;
    use ratatui_core::buffer::Cell;
    use ratatui_core::style::{Color, Style};

    let config = EmbeddedBackendConfig {
        flush_callback: Box::new(|display: &mut RM690B0<'static>| {
            let _ = display.flush();
        }),
        ..Default::default()
    };
    let mut backend = EmbeddedBackend::new(display, config);

    backend.clear().expect("backend clear failed");

    let lines: [(&str, Style); 3] = [
        ("Mousefood on RM690B0", Style::default().fg(Color::Yellow)),
        (
            "embedded-graphics DrawTarget",
            Style::default().fg(Color::Cyan),
        ),
        (
            "QSPI @ 36 MHz, 600x450x16",
            Style::default().fg(Color::White),
        ),
    ];
    for (row, (line, style)) in lines.iter().enumerate() {
        let mut cells: Vec<Cell> = Vec::new();
        for ch in line.chars() {
            let mut cell = Cell::default();
            cell.set_symbol(&ch.to_string());
            cell.set_style(*style);
            cells.push(cell);
        }
        let items = cells
            .iter()
            .enumerate()
            .map(|(i, cell)| (i as u16, row as u16, cell));
        backend.draw(items).expect("backend draw failed");
    }

    backend
        .set_cursor_position((10, 5))
        .expect("cursor position failed");
    backend.show_cursor().expect("show cursor failed");
    backend.flush().expect("backend flush failed");

    rprintln!("mousefood demo rendered");
}
