use defmt::info;
use esp_hal::ledc::{
    LowSpeed,
    channel::{self, ChannelHW},
};

use crate::config::{
    ENCODER_ENABLED, MOTOR_ADJUST_PERIOD_MS, MOTOR_CONTROLLER, MOTOR_MAX_CURRENT,
    MOTOR_MAX_DUTY_RAW, MOTOR_MAX_RPM, SENSE_ADS_UV_PER_COUNT, SENSE_CURRENT_DIVIDER_DEN,
    SENSE_CURRENT_DIVIDER_NUM, SENSE_CURRENT_OFFSET_UV, SENSE_CURRENT_SENSITIVITY_UV_PER_MA,
    SENSE_POT_MAX_COUNTS, SpeedControllerKind,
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

pub struct Motor<'a> {
    channel: channel::Channel<'a, LowSpeed>,
    pubsub: &'static MotorPubSub,
    state: MotorState,
    direction: Direction,
    /// Raw duty ceiling (2^MOTOR_PWM_DUTY_BITS * MOTOR_MAX_DUTY).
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
    /// The closed-loop speed controller, selected by config at construction.
    controller: Controller,
}

impl<'a> Motor<'a> {
    pub fn new(channel: channel::Channel<'a, LowSpeed>, pubsub: &'static MotorPubSub) -> Self {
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
            // Without a hall sensor there is nothing to close the loop on, so
            // the configured controller is bypassed for a plain throttle.
            controller: Controller::new(if ENCODER_ENABLED {
                MOTOR_CONTROLLER
            } else {
                SpeedControllerKind::OpenLoop
            }),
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

    /// Push the raw duty to the PWM channel via `set_duty_hw`. Clamps to
    /// `[0, max_duty]`; writes and publishes only when the duty actually changes.
    pub fn set_duty(&mut self, duty: u32) {
        let clamped = duty.min(self.max_duty);
        if clamped == self.duty {
            return;
        }
        self.channel.set_duty_hw(clamped);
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

    pub fn set_current_from_counts(&mut self, counts: i16) {
        let v_adc_uv = counts as i32 * SENSE_ADS_UV_PER_COUNT;
        let v_sensor_uv = v_adc_uv * SENSE_CURRENT_DIVIDER_NUM / SENSE_CURRENT_DIVIDER_DEN;
        let raw_ma = (v_sensor_uv - SENSE_CURRENT_OFFSET_UV) / SENSE_CURRENT_SENSITIVITY_UV_PER_MA;
        let rounded_ma = (raw_ma.max(0) + 5) / 10 * 10;
        let current = rounded_ma.min(i16::MAX as i32) as i16;
        if current != self.current {
            info!(
                "motor: current {} -> {} mA (counts={})",
                self.current, current, counts
            );
            self.current = current;
            self.pubsub.publish_immediate(MotorEvent::Current(current));
        }
        if current > MOTOR_MAX_CURRENT && self.state == MotorState::Running {
            info!(
                "motor: overcurrent {} mA > {} mA, stopping",
                current, MOTOR_MAX_CURRENT
            );
            self.stop();
        }
    }

    pub fn set_actual_rpm(&mut self, rpm: i16) {
        let rpm = ceil_to_10(rpm);
        if rpm != self.actual_rpm {
            info!("motor: actual_rpm {} -> {}", self.actual_rpm, rpm);
            self.actual_rpm = rpm;
            self.pubsub.publish_immediate(MotorEvent::ActualRpm(rpm));
        }
    }

    pub fn set_target_rpm(&mut self, counts: i16) {
        let clamped = counts.max(0).min(SENSE_POT_MAX_COUNTS);
        let raw_rpm = ((clamped as i32 * MOTOR_MAX_RPM) / SENSE_POT_MAX_COUNTS as i32) as i16;
        let rpm = ceil_to_10(raw_rpm);
        if rpm != self.target_rpm {
            info!("motor: target_rpm {} -> {}", self.target_rpm, rpm);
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
            info!(
                "motor: state {:?} -> {:?} (duty={})",
                self.state, state, self.duty
            );
            self.state = state;
            self.pubsub.publish_immediate(MotorEvent::State(state));
        }
    }

    pub fn set_direction(&mut self, direction: Direction) {
        if direction != self.direction {
            info!("motor: direction {:?} -> {:?}", self.direction, direction);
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
            Either::Second(Either3::First(pin_event)) => match pin_event {
                PinEvent::Start(PinState::Raising) => motor.start(),
                PinEvent::Stop(PinState::Falling) => motor.stop(),
                PinEvent::Clockwise(PinState::Raising) => motor.set_direction(Direction::Clockwise),
                PinEvent::CounterClockwise(PinState::Raising) => {
                    motor.set_direction(Direction::CounterClockwise)
                }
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
