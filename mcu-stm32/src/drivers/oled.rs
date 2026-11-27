use core::fmt::Write;

use defmt::{error, info};
use embassy_futures::select::{Either, select};
use embassy_stm32::i2c::{I2c as StmI2c, Master};
use embassy_stm32::mode::Async;
use embassy_time::{Duration, Ticker};
use embedded_graphics::{
    mono_font::MonoTextStyle,
    pixelcolor::BinaryColor,
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle},
    text::{Baseline, Text},
};
use embedded_hal_async::i2c::I2c;
use heapless::String;
use profont::{PROFONT_7_POINT, PROFONT_24_POINT};

use crate::config::OLED_RENDER_MS;
use crate::drivers::sh1106::{self, Sh1106};
use crate::events::{MotorEvent, MotorPubSub, MotorState};

const FAULT_LABEL: &str = "FAULT";
const DISPLAY_W: i32 = sh1106::WIDTH as i32;
const DISPLAY_H: i32 = sh1106::HEIGHT as i32;

pub struct Screen<I2C> {
    state: MotorState,
    /// Set on a gate driver fault, cleared on the next start.
    fault: bool,
    current: i16,
    actual_rpm: i16,
    target_rpm: i16,
    blink_tick: u8,
    blink_on: bool,
    display: Sh1106<I2C>,
}

impl<I> Screen<I>
where
    I: I2c,
{
    pub fn new(addr: u8, i2c: I) -> Self {
        let display = Sh1106::new(i2c, addr);
        Self {
            state: MotorState::Stopped,
            fault: false,
            current: 0,
            actual_rpm: 0,
            target_rpm: 0,
            blink_tick: 0,
            blink_on: true,
            display,
        }
    }

    pub fn set_state(&mut self, state: MotorState) {
        if state == MotorState::Running {
            self.fault = false;
        }
        self.state = state;
    }
    pub fn set_fault(&mut self) {
        self.fault = true;
    }
    pub fn set_actual_rpm(&mut self, rpm: i16) {
        self.actual_rpm = rpm;
    }
    pub fn set_target_rpm(&mut self, rpm: i16) {
        self.target_rpm = rpm;
    }
    pub fn set_current(&mut self, amp: i16) {
        self.current = amp;
    }

    fn advance_blink(&mut self) {
        if self.state != MotorState::Running {
            self.blink_on = true;
            self.blink_tick = 0;
            return;
        }
        // 1..=5 across 0..2500 RPM (one step per 500 RPM).
        let speed = (self.target_rpm.unsigned_abs() as u32 / 500 + 1).min(5) as u8;
        let ticks_per_toggle = 6 - speed;
        self.blink_tick += 1;
        if self.blink_tick >= ticks_per_toggle {
            self.blink_tick = 0;
            self.blink_on = !self.blink_on;
        }
    }

    pub async fn init(&mut self) -> Result<(), &'static str> {
        self.display.init().await.map_err(|_| "Display init failed")
    }

    pub async fn render(&mut self) -> Result<(), &'static str> {
        self.advance_blink();
        self.display.clear_buffer();

        let big = MonoTextStyle::new(&PROFONT_24_POINT, BinaryColor::On);
        let small = MonoTextStyle::new(&PROFONT_7_POINT, BinaryColor::On);

        let big_w = PROFONT_24_POINT.character_size.width as i32;
        let small_w = PROFONT_7_POINT.character_size.width as i32;

        // TODO: temporary frame to locate the visible area, remove later.
        Rectangle::new(Point::zero(), Size::new(DISPLAY_W as u32, DISPLAY_H as u32))
            .into_styled(PrimitiveStyle::with_stroke(BinaryColor::On, 1))
            .draw(&mut self.display)
            .map_err(|_| "Display draw failed")?;

        if self.blink_on {
            let mut target = String::<8>::new();
            let _ = write!(target, "{}", self.target_rpm);
            let x = (DISPLAY_W - target.len() as i32 * big_w) / 2;
            Text::with_baseline(&target, Point::new(x, 0), big, Baseline::Top)
                .draw(&mut self.display)
                .map_err(|_| "Display draw failed")?;
        }

        let bottom_y: i32 = 23;

        let ma = self.current.max(0) as u32;
        let mut current_line = String::<16>::new();
        let _ = write!(current_line, "{}.{:02}A", ma / 1000, (ma % 1000) / 10);
        Text::with_baseline(&current_line, Point::new(0, bottom_y), small, Baseline::Top)
            .draw(&mut self.display)
            .map_err(|_| "Display draw failed")?;

        let mut rpm_line = String::<16>::new();
        let _ = write!(rpm_line, "{}", self.actual_rpm);
        let x = (DISPLAY_W - rpm_line.len() as i32 * small_w) / 2;
        Text::with_baseline(&rpm_line, Point::new(x, bottom_y), small, Baseline::Top)
            .draw(&mut self.display)
            .map_err(|_| "Display draw failed")?;

        if self.fault {
            let x = DISPLAY_W - FAULT_LABEL.len() as i32 * small_w;
            Text::with_baseline(FAULT_LABEL, Point::new(x, bottom_y), small, Baseline::Top)
                .draw(&mut self.display)
                .map_err(|_| "Display draw failed")?;
        }

        self.display
            .flush()
            .await
            .map_err(|_| "Display flush failed")
    }
}

#[embassy_executor::task]
pub async fn runner(
    mut screen: Screen<StmI2c<'static, Async, Master>>,
    motor_pubsub: &'static MotorPubSub,
) {
    // Subscribe before the I2C init: the motor publishes each value only on
    // change, so the first target RPM (sent right after boot) would otherwise
    // be missed and the screen would show 0 until the pot moves.
    let mut motor_sub = motor_pubsub.subscriber().unwrap();
    if let Err(e) = screen.init().await {
        error!("oled: init failed: {=str}", e);
        return;
    }
    info!("oled: init ok");

    let mut ticker = Ticker::every(Duration::from_millis(OLED_RENDER_MS));
    loop {
        match select(ticker.next(), motor_sub.next_message_pure()).await {
            Either::First(_) => {
                if let Err(e) = screen.render().await {
                    error!("oled: render failed: {=str}", e);
                }
            }
            Either::Second(event) => match event {
                MotorEvent::TargetRpm(rpm) => screen.set_target_rpm(rpm),
                MotorEvent::ActualRpm(rpm) => screen.set_actual_rpm(rpm),
                MotorEvent::Current(amp) => screen.set_current(amp),
                MotorEvent::State(s) => screen.set_state(s),
                MotorEvent::Fault => screen.set_fault(),
                // Direction comes from the external switch; not shown on screen.
                MotorEvent::Direction(_) | MotorEvent::Stalled => {}
                // Duty telemetry is for the monitor only; the OLED ignores it.
                MotorEvent::Duty(_) | MotorEvent::DutyDelta(_) | MotorEvent::Error(_) => {}
            },
        }
    }
}
