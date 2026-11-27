use defmt::info;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_executor::Spawner;
use embassy_futures::yield_now;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{DriveMode, Input, InputConfig, Pull};
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::interrupt::software::SoftwareInterruptControl;
use esp_hal::ledc::{
    LSGlobalClkSource, Ledc, LowSpeed,
    channel::{self, ChannelIFace},
    timer::{self, TimerIFace},
};
use esp_hal::pcnt::Pcnt;
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::uart::{Config as UartConfig, Uart};
use static_cell::StaticCell;

use crate::config;
use crate::drivers::{encoder, motor, oled, pin, sense};
use crate::events;
use crate::monitor;

type SharedI2c = Mutex<CriticalSectionRawMutex, I2c<'static, esp_hal::Async>>;

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
pub async fn run(spawner: Spawner) -> ! {
    static MOTOR_TIMER: StaticCell<esp_hal::ledc::timer::Timer<'static, LowSpeed>> =
        StaticCell::new();
    static I2C_BUS: StaticCell<SharedI2c> = StaticCell::new();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: config::APP_HEAP_SIZE);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_interrupt = SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    let i2c = I2c::new(
        peripherals.I2C0,
        I2cConfig::default().with_frequency(Rate::from_khz(config::APP_I2C_FREQ_KHZ)),
    )
    .unwrap()
    .with_sda(peripherals.GPIO11)
    .with_scl(peripherals.GPIO10)
    .into_async();
    let i2c_bus = I2C_BUS.init(Mutex::new(i2c));

    let mut ledc = Ledc::new(peripherals.LEDC);
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);

    let mut motor_timer = ledc.timer::<LowSpeed>(timer::Number::Timer1);
    motor_timer
        .configure(timer::config::Config {
            duty: timer::config::Duty::Duty11Bit,
            clock_source: timer::LSClockSource::APBClk,
            frequency: Rate::from_hz(config::MOTOR_PWM_FREQ_HZ),
        })
        .unwrap();
    let motor_timer = MOTOR_TIMER.init(motor_timer);

    let mut motor_channel = ledc.channel(channel::Number::Channel1, peripherals.GPIO18);
    motor_channel
        .configure(channel::config::Config {
            timer: motor_timer,
            duty_pct: 0,
            drive_mode: DriveMode::PushPull,
        })
        .unwrap();

    let start_button = Input::new(
        peripherals.GPIO20,
        InputConfig::default().with_pull(Pull::Down),
    );
    let stop_button = Input::new(
        peripherals.GPIO19,
        InputConfig::default().with_pull(Pull::Up),
    );
    let encoder_input = Input::new(
        peripherals.GPIO2,
        InputConfig::default().with_pull(Pull::Up),
    );
    let pcnt = Pcnt::new(peripherals.PCNT);
    if !config::ENCODER_ENABLED {
        info!("encoder: disabled, running open-loop");
    }

    // Telemetry UART0: GPIO16 TX / GPIO17 RX.
    let monitor_uart = Uart::new(
        peripherals.UART0,
        UartConfig::default().with_baudrate(config::MONITOR_BAUD),
    )
    .unwrap()
    .with_tx(peripherals.GPIO16)
    .with_rx(peripherals.GPIO17)
    .into_async();

    spawner
        .spawn(pin::runner(
            start_button,
            &events::PIN_PUBSUB,
            events::PinEvent::Start,
        ))
        .unwrap();
    spawner
        .spawn(pin::runner(
            stop_button,
            &events::PIN_PUBSUB,
            events::PinEvent::Stop,
        ))
        .unwrap();
    spawner
        .spawn(oled::runner(
            oled::Screen::new(config::OLED_I2C_ADDR, I2cDevice::new(i2c_bus)),
            &events::MOTOR_PUBSUB,
        ))
        .unwrap();
    spawner
        .spawn(sense::runner(
            sense::Sense::new(config::SENSE_I2C_ADDR, I2cDevice::new(i2c_bus)),
            &events::VOLTAGE_PUBSUB,
        ))
        .unwrap();
    if config::ENCODER_ENABLED {
        spawner
            .spawn(encoder::runner(
                encoder::HallEncoder::new(pcnt.unit0, encoder_input),
                &events::ENCODER_PUBSUB,
            ))
            .unwrap();
    }
    spawner
        .spawn(motor::runner(
            motor::Motor::new(motor_channel, &events::MOTOR_PUBSUB),
            &events::PIN_PUBSUB,
            &events::ENCODER_PUBSUB,
            &events::VOLTAGE_PUBSUB,
        ))
        .unwrap();
    spawner
        .spawn(monitor::runner(
            monitor::Monitor::new(monitor_uart),
            &events::PIN_PUBSUB,
            &events::MOTOR_PUBSUB,
            &events::ENCODER_PUBSUB,
            &events::VOLTAGE_PUBSUB,
        ))
        .unwrap();

    loop {
        yield_now().await;
    }
}
