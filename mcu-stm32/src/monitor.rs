//! Telemetry monitor.
//!
//! Subscribes to every event channel in the system and streams the latest
//! value of each metric out over UART (USART1, PA9 TX) for an external
//! visualiser.
//!
//! The monitor keeps the last value of every circulating event, so a frame is
//! always complete: a metric is emitted as soon as it changes, and otherwise
//! its last known state is repeated on a fixed cadence.
//!
//! Frame layout (little-endian values):
//!
//! ```text
//! 0xEA 0xBC                      header (not covered by the CRC)
//! repeated, one per metric:
//!     id    : u8                 metric identifier (see `MetricId`)
//!     tag   : u8                 value type (see `Value::tag`)
//!     value : 1..2 bytes         little-endian, width/signedness per `tag`
//! crc : u8                       wrapping byte sum across the payload
//! ```

use defmt::{error, info};
use embassy_futures::select::{Either, Either4, select, select4};
use embassy_stm32::mode::Async;
use embassy_stm32::usart::UartTx;
use embassy_time::{Duration, Ticker};
use heapless::Vec;

use crate::config::{MONITOR_BAUD, MONITOR_FRAME_MS, MONITOR_HEADER};
use crate::events::{
    Direction, EncoderEvent, EncoderPubSub, MotorEvent, MotorPubSub, MotorState, PinEvent,
    PinPubSub, PinState, VoltageEvent, VoltagePubSub,
};

/// Upper bound on the encoded frame size; the live frame is ~120 bytes.
const FRAME_CAPACITY: usize = 256;

type Frame = Vec<u8, FRAME_CAPACITY>;

/// Stable, one-byte identifier for each metric in a frame. The receiver maps
/// these back to names; keep the discriminants stable across firmware versions.
#[derive(Clone, Copy)]
#[repr(u8)]
enum MetricId {
    Pot = 0x01,
    VMotor = 0x02,
    EncRpm = 0x03,
    Start = 0x04,
    Stop = 0x05,
    Cw = 0x06,
    Ccw = 0x07,
    Stalled = 0x08,
    State = 0x09,
    Dir = 0x0A,
    TargetRpm = 0x0B,
    ActualRpm = 0x0C,
    Current = 0x0D,
    Duty = 0x0E,
    DutyDelta = 0x0F,
    Error = 0x10,
    Fault = 0x11,
}

/// A tagged metric value. The tag travels with the value so the receiver can
/// decode the exact width and signedness of each metric.
#[derive(Clone, Copy)]
enum Value {
    /// Unsigned 8-bit: flags and enum discriminants.
    U8(u8),
    /// Signed 16-bit: measured quantities (counts, rpm, current).
    I16(i16),
    /// 32-bit float: fractional quantities (duty delta, error %).
    F32(f32),
}

impl Value {
    fn tag(self) -> u8 {
        match self {
            Value::U8(_) => 0x01,
            Value::I16(_) => 0x04,
            Value::F32(_) => 0x05,
        }
    }

    fn write_le(self, out: &mut Frame) {
        match self {
            Value::U8(v) => {
                let _ = out.push(v);
            }
            Value::I16(v) => {
                let _ = out.extend_from_slice(&v.to_le_bytes());
            }
            Value::F32(v) => {
                let _ = out.extend_from_slice(&v.to_le_bytes());
            }
        }
    }
}

fn pin_state(state: PinState) -> u8 {
    match state {
        PinState::Raising => 1,
        PinState::Falling => 0,
    }
}

/// Holds the last value of every event so a full frame can always be built.
pub struct Monitor {
    uart: UartTx<'static, Async>,
    // VoltageEvent (raw 12-bit ADC counts).
    pot: i16,
    vmotor: i16,
    // EncoderEvent.
    enc_rpm: i16,
    // PinEvent (last observed edge level per line).
    start: u8,
    stop: u8,
    cw: u8,
    ccw: u8,
    // 1 while the gate driver's !FAULT line is asserted (low).
    fault: u8,
    // MotorEvent.
    stalled: u8,
    state: u8,
    dir: u8,
    target_rpm: i16,
    actual_rpm: i16,
    current: i16,
    duty: i16,
    duty_delta: i16,
    error: f32,
}

impl Monitor {
    pub fn new(uart: UartTx<'static, Async>) -> Self {
        Self {
            uart,
            pot: 0,
            vmotor: 0,
            enc_rpm: 0,
            start: 0,
            stop: 0,
            cw: 0,
            ccw: 0,
            fault: 0,
            stalled: 0,
            state: 0,
            dir: 0,
            target_rpm: 0,
            actual_rpm: 0,
            current: 0,
            duty: 0,
            duty_delta: 0,
            error: 0.0,
        }
    }

    fn apply_voltage(&mut self, event: VoltageEvent) {
        match event {
            VoltageEvent::Pot(v) => self.pot = v,
            VoltageEvent::Motor(v) => self.vmotor = v,
        }
    }

    fn apply_encoder(&mut self, event: EncoderEvent) {
        self.enc_rpm = event.rpm;
    }

    fn apply_pin(&mut self, event: PinEvent) {
        match event {
            PinEvent::Start(s) => self.start = pin_state(s),
            PinEvent::Stop(s) => self.stop = pin_state(s),
            PinEvent::Clockwise(s) => self.cw = pin_state(s),
            PinEvent::CounterClockwise(s) => self.ccw = pin_state(s),
            PinEvent::Fault(s) => self.fault = 1 - pin_state(s),
        }
    }

    fn apply_motor(&mut self, event: MotorEvent) {
        match event {
            MotorEvent::Stalled => self.stalled = 1,
            // Already reported through the !FAULT pin metric.
            MotorEvent::Fault => {}
            MotorEvent::State(s) => {
                self.state = match s {
                    MotorState::Stopped => 0,
                    MotorState::Running => 1,
                }
            }
            MotorEvent::Direction(d) => {
                self.dir = match d {
                    Direction::Clockwise => 0,
                    Direction::CounterClockwise => 1,
                }
            }
            MotorEvent::TargetRpm(v) => self.target_rpm = v,
            MotorEvent::ActualRpm(v) => self.actual_rpm = v,
            MotorEvent::Current(v) => self.current = v,
            MotorEvent::Duty(v) => self.duty = v,
            MotorEvent::DutyDelta(v) => self.duty_delta = v,
            MotorEvent::Error(v) => self.error = v,
        }
    }

    /// The full metric set, in frame order, as `(id, tagged value)` pairs.
    fn metrics(&self) -> [(MetricId, Value); 17] {
        [
            (MetricId::Pot, Value::I16(self.pot)),
            (MetricId::VMotor, Value::I16(self.vmotor)),
            (MetricId::EncRpm, Value::I16(self.enc_rpm)),
            (MetricId::Start, Value::U8(self.start)),
            (MetricId::Stop, Value::U8(self.stop)),
            (MetricId::Cw, Value::U8(self.cw)),
            (MetricId::Ccw, Value::U8(self.ccw)),
            (MetricId::Stalled, Value::U8(self.stalled)),
            (MetricId::State, Value::U8(self.state)),
            (MetricId::Dir, Value::U8(self.dir)),
            (MetricId::TargetRpm, Value::I16(self.target_rpm)),
            (MetricId::ActualRpm, Value::I16(self.actual_rpm)),
            (MetricId::Current, Value::I16(self.current)),
            (MetricId::Duty, Value::I16(self.duty)),
            (MetricId::DutyDelta, Value::I16(self.duty_delta)),
            (MetricId::Error, Value::F32(self.error)),
            (MetricId::Fault, Value::U8(self.fault)),
        ]
    }

    fn encode(&self) -> Frame {
        let mut frame = Frame::new();
        let _ = frame.extend_from_slice(&MONITOR_HEADER);

        for (id, value) in self.metrics() {
            let _ = frame.push(id as u8);
            let _ = frame.push(value.tag());
            value.write_le(&mut frame);
        }

        // CRC: one-byte wrapping sum across the payload (header excluded).
        let crc = frame[MONITOR_HEADER.len()..]
            .iter()
            .fold(0u8, |acc, &b| acc.wrapping_add(b));
        let _ = frame.push(crc);

        frame
    }

    async fn send(&mut self) {
        let frame = self.encode();
        if self.uart.write(&frame).await.is_err() {
            error!("monitor: uart write failed");
        }
    }
}

#[embassy_executor::task]
pub async fn runner(
    mut monitor: Monitor,
    pin_pubsub: &'static PinPubSub,
    motor_pubsub: &'static MotorPubSub,
    encoder_pubsub: &'static EncoderPubSub,
    voltage_pubsub: &'static VoltagePubSub,
) {
    let mut pin_sub = pin_pubsub.subscriber().unwrap();
    let mut motor_sub = motor_pubsub.subscriber().unwrap();
    let mut encoder_sub = encoder_pubsub.subscriber().unwrap();
    let mut voltage_sub = voltage_pubsub.subscriber().unwrap();
    let mut ticker = Ticker::every(Duration::from_millis(MONITOR_FRAME_MS));

    info!("monitor: init, {} baud, frame {} ms", MONITOR_BAUD, MONITOR_FRAME_MS);

    loop {
        // Update on any event as it arrives; otherwise re-emit on the ticker.
        match select(
            ticker.next(),
            select4(
                pin_sub.next_message_pure(),
                motor_sub.next_message_pure(),
                encoder_sub.next_message_pure(),
                voltage_sub.next_message_pure(),
            ),
        )
        .await
        {
            Either::First(()) => {}
            Either::Second(event) => match event {
                Either4::First(e) => monitor.apply_pin(e),
                Either4::Second(e) => monitor.apply_motor(e),
                Either4::Third(e) => monitor.apply_encoder(e),
                Either4::Fourth(e) => monitor.apply_voltage(e),
            },
        }

        monitor.send().await;
    }
}
