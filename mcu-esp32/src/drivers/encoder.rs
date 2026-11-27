use crate::config::{ENCODER_PCNT_FILTER, ENCODER_PPR, ENCODER_TICKER_MS, GEARBOX_RATIO};
use crate::events::{EncoderEvent, EncoderPubSub};
use embassy_sync::pubsub::PubSubBehavior;
use embassy_time::{Duration, Instant, Ticker};
use esp_hal::gpio::Input;
use esp_hal::pcnt::channel::{CtrlMode, EdgeMode};
use esp_hal::pcnt::unit::Unit;

pub struct HallEncoder<'d> {
    unit: Unit<'d, 0>,
    _pin: Input<'d>,
    last_count: i16,
    last_at: Instant,
}

impl<'d> HallEncoder<'d> {
    pub fn new(unit: Unit<'d, 0>, pin: Input<'d>) -> Self {
        let ch = &unit.channel0;
        ch.set_edge_signal(pin.peripheral_input());
        ch.set_ctrl_mode(CtrlMode::Keep, CtrlMode::Keep);
        ch.set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        let _ = unit.set_filter(Some(ENCODER_PCNT_FILTER));
        unit.clear();
        unit.resume();
        Self {
            unit,
            _pin: pin,
            last_count: 0,
            last_at: Instant::now(),
        }
    }

    pub fn sample(&mut self) -> i16 {
        let now = Instant::now();
        let count = self.unit.value();
        let delta = count.wrapping_sub(self.last_count) as i32;
        let elapsed_ms = now.duration_since(self.last_at).as_millis() as i32;
        self.last_count = count;
        self.last_at = now;
        if elapsed_ms <= 0 {
            return 0;
        }
        let motor_rpm = (delta * 60_000) as f32 / (ENCODER_PPR as i32 * elapsed_ms) as f32;
        // Account for the planetary gearbox: the output shaft turns slower than the motor.
        (motor_rpm / GEARBOX_RATIO) as i16
    }
}

#[embassy_executor::task]
pub async fn runner(mut encoder: HallEncoder<'static>, pubsub: &'static EncoderPubSub) {
    let mut ticker = Ticker::every(Duration::from_millis(ENCODER_TICKER_MS));
    let mut last: i16 = i16::MIN;
    loop {
        ticker.next().await;
        let rpm = encoder.sample();
        if rpm != last {
            last = rpm;
            pubsub.publish_immediate(EncoderEvent { rpm });
        }
    }
}
