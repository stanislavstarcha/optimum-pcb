use defmt::{info, warn};

use crate::config::{ENCODER_PPR, ENCODER_STOP_MS, ENCODER_TICKER_MS, GEARBOX_RATIO, MOTOR_MAX_RPM};
use crate::events::{EncoderEvent, EncoderPubSub};
use embassy_futures::select::{Either, select};
use embassy_stm32::Peri;
use embassy_stm32::gpio::Pull;
use embassy_stm32::interrupt::typelevel::Binding;
use embassy_stm32::pac;
use embassy_stm32::peripherals::{PA15, TIM2};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::input_capture::{CapturePin, InputCapture};
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::{CaptureCompareInterruptHandler, Channel, GeneralInstance1Channel};
use embassy_sync::pubsub::PubSubBehavior;
use embassy_time::{Duration, Ticker};

/// TIM2 tick rate: capture timestamps are in microseconds.
const TICK_HZ: u32 = 1_000_000;
const US_PER_MINUTE: f32 = 60_000_000.0;
/// One interval per pulse over a full encoder-shaft revolution: averaging the
/// whole turn cancels out unevenly spaced magnets.
const WINDOW: usize = ENCODER_PPR as usize;

/// Single-channel hall encoder on PA15 (TIM2_CH1). TIM2 timestamps every
/// falling edge in hardware and the speed comes from the time between pulses,
/// so the reading stays precise even with only a few pulses per revolution.
pub struct HallEncoder<'d> {
    capture: InputCapture<'d, TIM2>,
    /// Last `WINDOW` pulse intervals in µs (ring buffer).
    intervals: [u32; WINDOW],
    /// Valid entries in `intervals` and the next slot to write.
    len: usize,
    next: usize,
    /// Timestamp of the last accepted pulse; `None` after a stop.
    last_edge: Option<u32>,
    /// Intervals shorter than this are glitches (> 2x MOTOR_MAX_RPM).
    min_interval_us: u32,
}

impl<'d> HallEncoder<'d> {
    pub fn new(
        tim: Peri<'d, TIM2>,
        pin: Peri<'d, PA15>,
        irq: impl Binding<<TIM2 as GeneralInstance1Channel>::CaptureCompareInterrupt, CaptureCompareInterruptHandler<TIM2>>
            + 'd,
    ) -> Self {
        // The hall output has an external 4.7k pull-up and a 1nF filter cap.
        let capture = InputCapture::new(
            tim,
            Some(CapturePin::new(pin, Pull::None)),
            None,
            None,
            None,
            irq,
            Hertz(TICK_HZ),
            CountingMode::EdgeAlignedUp,
        );
        // Free-running 32-bit counter: timestamps wrap cleanly.
        pac::TIM2.arr().write_value(u32::MAX);
        let max_encoder_rpm = MOTOR_MAX_RPM as f32 * GEARBOX_RATIO * 2.0;
        let min_interval_us = (US_PER_MINUTE / (max_encoder_rpm * ENCODER_PPR as f32)) as u32;
        info!(
            "encoder: init, ppr={} gear={} min_interval={}us",
            ENCODER_PPR, GEARBOX_RATIO, min_interval_us
        );
        Self {
            capture,
            intervals: [0; WINDOW],
            len: 0,
            next: 0,
            last_edge: None,
            min_interval_us,
        }
    }

    fn now() -> u32 {
        pac::TIM2.cnt().read()
    }

    /// Wait for the next falling edge and return its 32-bit timestamp.
    async fn wait_edge(&mut self) -> u32 {
        // embassy reads CCR through the 16-bit register layout, so only the
        // low half arrives; rebuild the full value from the running counter.
        let low = self.capture.wait_for_falling_edge(Channel::Ch1).await as u16;
        let now = Self::now();
        now.wrapping_sub((now as u16).wrapping_sub(low) as u32)
    }

    fn reset(&mut self) {
        self.len = 0;
        self.next = 0;
        self.last_edge = None;
    }

    fn on_edge(&mut self, at: u32) {
        let sr = pac::TIM2.sr().read();
        if sr.ccof(0) {
            // A pulse was overwritten before it was read: this interval spans
            // more than one pulse, so restart the measurement from here.
            pac::TIM2.sr().modify(|w| w.set_ccof(0, false));
            warn!("encoder: missed pulse");
            self.last_edge = Some(at);
            return;
        }
        let Some(last) = self.last_edge else {
            self.last_edge = Some(at);
            return;
        };
        let interval = at.wrapping_sub(last);
        if interval < self.min_interval_us {
            return;
        }
        self.last_edge = Some(at);
        self.intervals[self.next] = interval;
        self.next = (self.next + 1) % WINDOW;
        self.len = (self.len + 1).min(WINDOW);
    }

    /// Output shaft RPM right now. Between pulses the speed can only be lower
    /// than one pulse per elapsed time, so a slowing or stopped motor shows up
    /// without waiting for the next pulse.
    fn rpm(&mut self) -> i16 {
        let Some(last) = self.last_edge else {
            return 0;
        };
        let since = Self::now().wrapping_sub(last);
        if since > ENCODER_STOP_MS as u32 * 1000 {
            self.reset();
            return 0;
        }
        if self.len == 0 {
            return 0;
        }
        let sum: u32 = self.intervals[..self.len].iter().sum();
        let period = (sum as f32 / self.len as f32).max(since as f32);
        let encoder_rpm = US_PER_MINUTE / (ENCODER_PPR as f32 * period);
        // Encoder shaft -> output shaft (1.0 when the encoder sits on the output).
        (encoder_rpm / GEARBOX_RATIO) as i16
    }
}

#[embassy_executor::task]
pub async fn runner(mut encoder: HallEncoder<'static>, pubsub: &'static EncoderPubSub) {
    let mut ticker = Ticker::every(Duration::from_millis(ENCODER_TICKER_MS));
    let mut last: i16 = i16::MIN;
    loop {
        // An edge that lands while the ticker branch runs stays latched in the
        // capture register and is picked up by the next wait.
        match select(encoder.wait_edge(), ticker.next()).await {
            Either::First(at) => encoder.on_edge(at),
            Either::Second(()) => {
                let rpm = encoder.rpm();
                if rpm != last {
                    last = rpm;
                    pubsub.publish_immediate(EncoderEvent { rpm });
                }
            }
        }
    }
}
