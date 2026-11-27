use defmt::{debug, info, warn};
use embassy_stm32::peripherals::TIM3;
use embassy_stm32::timer::simple_pwm::SimplePwmChannel;

use crate::config::{
    ENCODER_ENABLED, MOTOR_ADJUST_PERIOD_MS, MOTOR_CLOSED_LOOP, MOTOR_CONTROLLER, MOTOR_MAX_CURRENT,
    MOTOR_MAX_DUTY_RAW, MOTOR_MAX_RPM, MOTOR_MIN_RPM, MOTOR_PWM_PERIOD, SENSE_ADC_MAX_COUNTS, SENSE_ADC_VREF_UV,
    SENSE_CURRENT_DIVIDER_DEN, SENSE_CURRENT_DIVIDER_NUM, SENSE_CURRENT_OFFSET_UV,
    SENSE_CURRENT_SENSITIVITY_UV_PER_MA, SENSE_POT_MAX_UV, SENSE_ZERO_ENABLED,
    SENSE_ZERO_MAX_DEVIATION_UV, SENSE_ZERO_SAMPLES, SpeedControllerKind,
};
use crate::drivers::control::{ControlCtx, Controller, SpeedController};
use crate::events::{
    Direction, EncoderPubSub, MotorEvent, MotorPubSub, MotorState, PinEvent, PinPubSub, PinState,
    VoltageEvent, VoltagePubSub,
};
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_sync::pubsub::PubSubBehavior;
use embassy_time::{Duration, Ticker};

fn ceil_to_10(value: i16) -> i16 {
    let v = value as i32;
    let rounded = if v >= 0 {
        (v + 9) / 10 * 10
    } else {
        v / 10 * 10
    };
    rounded.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}

/// Raw ADC counts to microvolts at the pin. i64: counts * VREF overflows i32.
fn counts_to_uv(counts: i16) -> i32 {
    (counts.max(0) as i64 * SENSE_ADC_VREF_UV as i64 / SENSE_ADC_MAX_COUNTS as i64) as i32
}

/// Auto-zero of the current sensor (see SENSE_ZERO_ENABLED): averages the
/// readings taken while the motor is stopped into the 0A sensor voltage.
struct ZeroCal {
    sum: i64,
    n: u32,
}

impl ZeroCal {
    fn new() -> Self {
        Self { sum: 0, n: 0 }
    }

    /// Add one reading; once SENSE_ZERO_SAMPLES are in, returns the average
    /// voltage at the sensor output (divider undone) in microvolts. Summing raw
    /// counts keeps the sub-count resolution the averaging buys.
    fn feed(&mut self, counts: i16) -> Option<i32> {
        self.sum += counts.max(0) as i64;
        self.n += 1;
        if self.n < SENSE_ZERO_SAMPLES {
            return None;
        }
        let v_adc_uv = self.sum * SENSE_ADC_VREF_UV as i64
            / (SENSE_ADC_MAX_COUNTS as i64 * self.n as i64);
        Some((v_adc_uv * SENSE_CURRENT_DIVIDER_NUM as i64 / SENSE_CURRENT_DIVIDER_DEN as i64) as i32)
    }
}

pub struct Motor<'a> {
    channel: SimplePwmChannel<'a, TIM3>,
    pubsub: &'static MotorPubSub,
    state: MotorState,
    direction: Direction,
    /// Raw duty ceiling (MOTOR_PWM_PERIOD * MOTOR_MAX_DUTY).
    pub max_duty: u32,
    /// Current PWM duty in raw timer counts (0..=max_duty).
    pub duty: u32,
    /// Signed step in raw counts the controller last applied (telemetry only).
    pub duty_delta: i16,
    /// Speed error as a percentage of the target (telemetry only).
    pub error: f32,
    pub actual_rpm: i16,
    pub target_rpm: i16,
    pub current: i16,
    /// Sensor output at 0A in microvolts: SENSE_CURRENT_OFFSET_UV until the
    /// auto-zero (if enabled) replaces it with the measured value.
    current_offset_uv: i32,
    /// Pending auto-zero; `None` once done or when disabled.
    zero_cal: Option<ZeroCal>,
    /// The closed-loop speed controller, selected by config at construction.
    controller: Controller,
}

impl<'a> Motor<'a> {
    pub fn new(mut channel: SimplePwmChannel<'a, TIM3>, pubsub: &'static MotorPubSub) -> Self {
        // The controllers and the config work in raw counts of this period.
        assert_eq!(channel.max_duty_cycle(), MOTOR_PWM_PERIOD);
        channel.set_duty_cycle(0);
        channel.enable();
        let kind = if MOTOR_CLOSED_LOOP {
            MOTOR_CONTROLLER
        } else {
            SpeedControllerKind::OpenLoop
        };
        info!(
            "motor: init, period={} max_duty={} ctrl={}",
            MOTOR_PWM_PERIOD, MOTOR_MAX_DUTY_RAW, kind
        );
        Self {
            channel,
            pubsub,
            state: MotorState::Stopped,
            direction: Direction::Clockwise,
            max_duty: MOTOR_MAX_DUTY_RAW,
            duty: 0,
            duty_delta: 0,
            error: 0.0,
            actual_rpm: 0,
            target_rpm: 0,
            current: 0,
            current_offset_uv: SENSE_CURRENT_OFFSET_UV,
            zero_cal: SENSE_ZERO_ENABLED.then(ZeroCal::new),
            // Without (or with a read-only) encoder there is nothing to close
            // the loop on, so the configured controller is bypassed for a
            // plain throttle.
            controller: Controller::new(kind),
        }
    }

    pub fn start(&mut self) {
        self.set_state(MotorState::Running);
        // Begin from the current duty (0 after a stop); the controller ramps it
        // up to the target RPM one step at a time.
        self.set_duty(self.duty);
    }

    pub fn stop(&mut self) {
        // Reset to 0 so the next start ramps up gradually from rest again.
        self.set_duty(0);
        self.set_duty_delta(0);
        self.set_error(0.0);
        self.controller.reset();
        self.set_state(MotorState::Stopped);
    }

    /// The gate driver already cut the gate in hardware; stop so the
    /// controller doesn't keep re-triggering it every PWM cycle.
    pub fn fault(&mut self) {
        if self.state == MotorState::Running {
            warn!("motor: gate fault, stopping");
            self.stop();
            self.pubsub.publish_immediate(MotorEvent::Fault);
        }
    }

    /// Push the raw duty to the PWM channel. Clamps to `[0, max_duty]`;
    /// writes and publishes only when the duty actually changes.
    pub fn set_duty(&mut self, duty: u32) {
        let clamped = duty.min(self.max_duty);
        if clamped == self.duty {
            return;
        }
        self.channel.set_duty_cycle(clamped);
        self.duty = clamped;
        self.pubsub.publish_immediate(MotorEvent::Duty(clamped as i16));
    }

    /// Record and publish the step the controller applied this cycle. Telemetry
    /// only; published on change so a steady hold shows a flat 0.
    fn set_duty_delta(&mut self, delta: i16) {
        if delta != self.duty_delta {
            self.duty_delta = delta;
            self.pubsub.publish_immediate(MotorEvent::DutyDelta(delta));
        }
    }

    /// Record and publish the speed error (% of target). Telemetry only.
    fn set_error(&mut self, error: f32) {
        if error != self.error {
            self.error = error;
            self.pubsub.publish_immediate(MotorEvent::Error(error));
        }
    }

    /// Feed the pending auto-zero. Only readings taken with the motor stopped
    /// and the gate off count; a start mid-way just pauses the calibration.
    fn calibrate_zero(&mut self, counts: i16) {
        if self.state != MotorState::Stopped || self.duty != 0 {
            return;
        }
        let Some(cal) = self.zero_cal.as_mut() else {
            return;
        };
        let Some(zero_uv) = cal.feed(counts) else {
            return;
        };
        self.zero_cal = None;
        if (zero_uv - SENSE_CURRENT_OFFSET_UV).abs() > SENSE_ZERO_MAX_DEVIATION_UV {
            warn!(
                "motor: auto-zero {} uV too far from {} uV, keeping configured offset",
                zero_uv, SENSE_CURRENT_OFFSET_UV
            );
            return;
        }
        info!(
            "motor: auto-zero {} uV (configured {} uV)",
            zero_uv, SENSE_CURRENT_OFFSET_UV
        );
        self.current_offset_uv = zero_uv;
    }

    pub fn set_current_from_counts(&mut self, counts: i16) {
        self.calibrate_zero(counts);
        let v_adc_uv = counts_to_uv(counts);
        let v_sensor_uv = v_adc_uv * SENSE_CURRENT_DIVIDER_NUM / SENSE_CURRENT_DIVIDER_DEN;
        let raw_ma = (v_sensor_uv - self.current_offset_uv) / SENSE_CURRENT_SENSITIVITY_UV_PER_MA;
        let rounded_ma = (raw_ma.max(0) + 5) / 10 * 10;
        let current = rounded_ma.min(i16::MAX as i32) as i16;
        if current != self.current {
            debug!("motor: current {} mA (counts={})", current, counts);
            self.current = current;
            self.pubsub.publish_immediate(MotorEvent::Current(current));
        }
        if current > MOTOR_MAX_CURRENT && self.state == MotorState::Running {
            warn!(
                "motor: overcurrent {} > {} mA, stopping",
                current, MOTOR_MAX_CURRENT
            );
            self.stop();
        }
    }

    pub fn set_actual_rpm(&mut self, rpm: i16) {
        if rpm != self.actual_rpm {
            debug!("motor: actual {} rpm", rpm);
            self.actual_rpm = rpm;
            self.pubsub.publish_immediate(MotorEvent::ActualRpm(rpm));
        }
    }

    pub fn set_target_rpm(&mut self, counts: i16) {
        let uv = counts_to_uv(counts).min(SENSE_POT_MAX_UV);
        let span = (MOTOR_MAX_RPM - MOTOR_MIN_RPM) as i64;
        let raw_rpm = MOTOR_MIN_RPM + (uv as i64 * span / SENSE_POT_MAX_UV as i64) as i32;
        let rpm = ceil_to_10(raw_rpm as i16);
        if rpm != self.target_rpm {
            info!(
                "pot: target {} -> {} rpm ({} mV, counts={})",
                self.target_rpm, rpm, uv / 1000, counts
            );
            self.target_rpm = rpm;
            self.pubsub.publish_immediate(MotorEvent::TargetRpm(rpm));
        }
    }

    /// Closed-loop control, run once per `MOTOR_ADJUST_PERIOD_MS`. Delegates the
    /// duty computation to the configured [`Controller`]; this method owns only
    /// the shared policy: stop/zero-target handling, the overcurrent ceiling,
    /// and publishing telemetry.
    pub fn adjust(&mut self) {
        if self.state != MotorState::Running {
            return;
        }

        // A target of zero is not a stop (the motor stays Running), but there's
        // nothing to track toward, so cut the duty and clear the controller state.
        if self.target_rpm == 0 {
            self.set_error(0.0);
            self.set_duty_delta(0);
            self.set_duty(0);
            self.controller.reset();
            return;
        }

        // Speed error as a percentage of the target — telemetry only; the
        // controller computes its own error from the raw RPMs. Open-loop runs
        // have no measured RPM, so the figure would be a constant 100%.
        let error = if ENCODER_ENABLED {
            (self.target_rpm - self.actual_rpm) as f32 / self.target_rpm as f32 * 100.0
        } else {
            0.0
        };
        self.set_error(error);

        // Under an overcurrent, forbid raising the duty by capping the ceiling at
        // the current duty (the controller's anti-windup respects this bound).
        let max_duty = if self.current >= MOTOR_MAX_CURRENT {
            self.duty
        } else {
            self.max_duty
        };

        let ctx = ControlCtx {
            target_rpm: self.target_rpm,
            actual_rpm: self.actual_rpm,
            duty: self.duty,
            max_duty,
            dt: MOTOR_ADJUST_PERIOD_MS as f32 / 1000.0,
        };
        let new_duty = self.controller.compute(&ctx);

        self.set_duty_delta(new_duty as i16 - self.duty as i16);
        self.set_duty(new_duty);
    }

    fn set_state(&mut self, state: MotorState) {
        if state != self.state {
            info!("motor: {} -> {}", self.state, state);
            self.state = state;
            self.pubsub.publish_immediate(MotorEvent::State(state));
        }
    }

    pub fn set_direction(&mut self, direction: Direction) {
        if direction != self.direction {
            info!("motor: dir {} -> {}", self.direction, direction);
            self.direction = direction;
            self.pubsub
                .publish_immediate(MotorEvent::Direction(direction));
        }
    }
}

#[embassy_executor::task]
pub async fn runner(
    mut motor: Motor<'static>,
    pin_pubsub: &'static PinPubSub,
    encoder_pubsub: &'static EncoderPubSub,
    voltage_pubsub: &'static VoltagePubSub,
) {
    let mut pin_sub = pin_pubsub.subscriber().unwrap();
    let mut encoder_sub = encoder_pubsub.subscriber().unwrap();
    let mut voltage_sub = voltage_pubsub.subscriber().unwrap();
    // Drives the closed-loop duty adjustment on a fixed cadence.
    let mut ticker = Ticker::every(Duration::from_millis(MOTOR_ADJUST_PERIOD_MS));

    loop {
        match select(
            ticker.next(),
            select3(
                pin_sub.next_message_pure(),
                encoder_sub.next_message_pure(),
                voltage_sub.next_message_pure(),
            ),
        )
        .await
        {
            Either::First(()) => motor.adjust(),
            // All inputs are active-low (external pull-ups, contact to GND).
            Either::Second(Either3::First(pin_event)) => match pin_event {
                PinEvent::Start(PinState::Falling) => {
                    info!("motor: drive on");
                    motor.start()
                }
                PinEvent::Stop(PinState::Falling) => {
                    info!("motor: drive off");
                    motor.stop()
                }
                PinEvent::Clockwise(PinState::Falling) => motor.set_direction(Direction::Clockwise),
                PinEvent::CounterClockwise(PinState::Falling) => {
                    motor.set_direction(Direction::CounterClockwise)
                }
                PinEvent::Fault(PinState::Falling) => motor.fault(),
                _ => {}
            },
            Either::Second(Either3::Second(encoder_event)) => {
                motor.set_actual_rpm(encoder_event.rpm)
            }
            Either::Second(Either3::Third(voltage_event)) => match voltage_event {
                VoltageEvent::Motor(v) => motor.set_current_from_counts(v),
                VoltageEvent::Pot(v) => motor.set_target_rpm(v),
            },
        }
    }
}
