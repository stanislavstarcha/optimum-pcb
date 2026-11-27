use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::adc::{self, Adc, AdcChannel};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Input, OutputType, Pull};
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usart::{self, UartTx};
use embassy_stm32::{bind_interrupts, dma, interrupt, peripherals, timer};

use crate::config;
use crate::drivers::{encoder, fault, motor, oled, pin, sense};
use crate::events;
use crate::monitor;

bind_interrupts!(struct Irqs {
    ADC1_2 => adc::InterruptHandler<peripherals::ADC1>;
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    EXTI3 => exti::InterruptHandler<interrupt::typelevel::EXTI3>;
    TIM2 => timer::CaptureCompareInterruptHandler<peripherals::TIM2>;
    DMA1_CHANNEL4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    DMA1_CHANNEL6 => dma::InterruptHandler<peripherals::DMA1_CH6>;
    DMA1_CHANNEL7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
});

pub async fn run(spawner: Spawner) {
    let mut rcc = embassy_stm32::Config::default();
    {
        use embassy_stm32::rcc::*;
        rcc.rcc.hse = Some(Hse {
            freq: Hertz(config::APP_HSE_HZ),
            mode: HseMode::Oscillator,
        });
        rcc.rcc.pll = Some(Pll {
            src: PllSource::HSE,
            prediv: PllPreDiv::DIV2,
            mul: PllMul::MUL6,
        });
        rcc.rcc.sys = Sysclk::PLL1_P;
        rcc.rcc.apb1_pre = APBPrescaler::DIV2;
        // ADC from PLL / 2 = 36 MHz. Not Hclk: embassy writes CKMODE into
        // ADC12_COMMON before the ADC clock is on and Adc::new then resets
        // it, leaving the ADC unclocked and calibration hung forever.
        rcc.rcc.adc = AdcClockSource::Pll(AdcPllPrescaler::DIV2);
    }
    let p = embassy_stm32::init(rcc);
    info!("app: clocks ok");

    // Motor PWM: PB1 = TIM3_CH4 -> TLP250 opto -> IR2127 -> Q1 gate. A high
    // output turns the MOSFET on; the pin idles low (motor off) until here.
    let pwm = SimplePwm::new(
        p.TIM3,
        None,
        None,
        None,
        Some(PwmPin::new(p.PB1, OutputType::PushPull)),
        Hertz(config::MOTOR_PWM_FREQ_HZ),
        CountingMode::EdgeAlignedUp,
    );
    let motor_channel = pwm.split().ch4;

    let i2c = I2c::new(
        p.I2C1,
        p.PB8,
        p.PB9,
        p.DMA1_CH6,
        p.DMA1_CH7,
        Irqs,
        {
            let mut c = i2c::Config::default();
            c.frequency = Hertz(config::APP_I2C_FREQ_HZ);
            c
        },
    );

    // Telemetry USART1 TX on PA9 (PA10 RX is wired but nothing listens).
    let monitor_uart = UartTx::new(p.USART1, p.PA9, p.DMA1_CH4, Irqs, {
        let mut c = usart::Config::default();
        c.baudrate = config::MONITOR_BAUD;
        c
    })
    .unwrap();

    // All buttons/switches have external pull-ups; see config::PIN_POLL_MS.
    let start_button = Input::new(p.PB12, Pull::None);
    let stop_button = Input::new(p.PB13, Pull::None);
    let dir_right = Input::new(p.PC13, Pull::None);
    let dir_left = Input::new(p.PC14, Pull::None);
    // !FAULT pulses can be shorter than a PWM period, so it is edge-triggered.
    let fault_input = ExtiInput::new(p.PA3, p.EXTI3, Pull::None, Irqs);

    if !config::ENCODER_ENABLED {
        info!("encoder: disabled, running open-loop");
    } else if !config::MOTOR_CLOSED_LOOP {
        info!("encoder: read-only, running open-loop");
    }

    spawner.spawn(
        pin::runner(start_button, "drive-on", &events::PIN_PUBSUB, events::PinEvent::Start).unwrap(),
    );
    spawner.spawn(
        pin::runner(stop_button, "drive-off", &events::PIN_PUBSUB, events::PinEvent::Stop).unwrap(),
    );
    spawner.spawn(
        pin::runner(dir_right, "dir-r", &events::PIN_PUBSUB, events::PinEvent::Clockwise).unwrap(),
    );
    spawner.spawn(
        pin::runner(
            dir_left,
            "dir-l",
            &events::PIN_PUBSUB,
            events::PinEvent::CounterClockwise,
        )
        .unwrap(),
    );
    spawner.spawn(fault::runner(fault_input, &events::PIN_PUBSUB).unwrap());
    spawner.spawn(
        oled::runner(
            oled::Screen::new(config::OLED_I2C_ADDR, i2c),
            &events::MOTOR_PUBSUB,
        )
        .unwrap(),
    );
    spawner.spawn(
        sense::runner(
            sense::Sense::new(
                Adc::new(p.ADC1, Irqs),
                p.PA0.degrade_adc(),
                p.PA1.degrade_adc(),
            ),
            &events::VOLTAGE_PUBSUB,
        )
        .unwrap(),
    );
    if config::ENCODER_ENABLED {
        spawner.spawn(
            encoder::runner(
                encoder::HallEncoder::new(p.TIM2, p.PA15, Irqs),
                &events::ENCODER_PUBSUB,
            )
            .unwrap(),
        );
    }
    spawner.spawn(
        motor::runner(
            motor::Motor::new(motor_channel, &events::MOTOR_PUBSUB),
            &events::PIN_PUBSUB,
            &events::ENCODER_PUBSUB,
            &events::VOLTAGE_PUBSUB,
        )
        .unwrap(),
    );
    spawner.spawn(
        monitor::runner(
            monitor::Monitor::new(monitor_uart),
            &events::PIN_PUBSUB,
            &events::MOTOR_PUBSUB,
            &events::ENCODER_PUBSUB,
            &events::VOLTAGE_PUBSUB,
        )
        .unwrap(),
    );
    info!("app: init done");
}
