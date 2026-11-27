use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pubsub::PubSubChannel;

#[derive(Debug, Clone, Copy)]
pub enum VoltageEvent {
    Pot(i16),
    Motor(i16),
}

#[derive(Debug, Clone, Copy)]
pub struct EncoderEvent {
    pub rpm: i16,
}

#[derive(Debug, Clone, Copy)]
pub enum PinState {
    Raising,
    Falling,
}

#[derive(Debug, Clone, Copy)]
pub enum PinEvent {
    Start(PinState),
    Stop(PinState),
    Clockwise(PinState),
    CounterClockwise(PinState),
    /// IR2127 !FAULT (via the TLP2361 opto): Falling = overcurrent detected.
    Fault(PinState),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum MotorState {
    Stopped,
    Running,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Direction {
    Clockwise,
    CounterClockwise,
}

#[derive(Debug, Clone, Copy)]
pub enum MotorEvent {
    Stalled,
    /// The gate driver tripped on overcurrent and the motor was stopped.
    Fault,
    State(MotorState),
    Direction(Direction),
    TargetRpm(i16),
    ActualRpm(i16),
    Current(i16),
    /// Current PWM duty in raw timer counts (0..=max_duty), driven by the
    /// closed-loop controller.
    Duty(i16),
    /// Signed step in raw counts the controller applied to the duty this cycle.
    DutyDelta(i16),
    /// Speed error as a percentage of the target (target - actual) / target.
    Error(f32),
}

// The third const generic is the max subscriber count. Two consumers exist for
// each channel: the original driver (motor/oled) plus the telemetry monitor.
pub type PinPubSub = PubSubChannel<CriticalSectionRawMutex, PinEvent, 10, 2, 2>;
pub type MotorPubSub = PubSubChannel<CriticalSectionRawMutex, MotorEvent, 10, 2, 2>;
pub type EncoderPubSub = PubSubChannel<CriticalSectionRawMutex, EncoderEvent, 10, 2, 2>;
pub type VoltagePubSub = PubSubChannel<CriticalSectionRawMutex, VoltageEvent, 10, 2, 2>;

pub static PIN_PUBSUB: PinPubSub = PubSubChannel::new();
pub static VOLTAGE_PUBSUB: VoltagePubSub = PubSubChannel::new();
pub static MOTOR_PUBSUB: MotorPubSub = PubSubChannel::new();
pub static ENCODER_PUBSUB: EncoderPubSub = PubSubChannel::new();
