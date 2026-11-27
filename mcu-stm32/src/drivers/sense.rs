use defmt::info;
use embassy_stm32::adc::{Adc, AnyAdcChannel, SampleTime};
use embassy_stm32::pac;
use embassy_stm32::peripherals::ADC1;
use embassy_sync::pubsub::PubSubBehavior;
use embassy_time::{Duration, Instant, Timer};

use crate::config::{
    SENSE_ADC_MAX_COUNTS, SENSE_ADC_VREF_UV, SENSE_LOOP_MS, SENSE_OVERSAMPLE, SENSE_STATS_ENABLED,
    SENSE_STATS_MS,
};
use crate::events::{VoltageEvent, VoltagePubSub};

/// Both inputs sit behind 100nF caps, so a long sample time costs nothing and
/// keeps the source impedance out of the reading.
const SAMPLE_TIME: SampleTime = SampleTime::CYCLES181_5;

/// Diagnostics: spread of the raw conversions on one channel over a window.
/// Enabled by SENSE_STATS_ENABLED; with it off nothing is recorded or logged.
struct AdcStats {
    min: u16,
    max: u16,
    sum: u32,
    n: u32,
    since: Instant,
}

impl AdcStats {
    fn new() -> Self {
        Self {
            min: u16::MAX,
            max: 0,
            sum: 0,
            n: 0,
            since: Instant::now(),
        }
    }

    fn record(&mut self, sample: u16) {
        self.min = self.min.min(sample);
        self.max = self.max.max(sample);
        self.sum += sample as u32;
        self.n += 1;
    }

    /// Log and restart the window once SENSE_STATS_MS has passed.
    fn log_if_due(&mut self, name: &str) {
        if self.n == 0 || self.since.elapsed() < Duration::from_millis(SENSE_STATS_MS) {
            return;
        }
        let to_mv = |counts: f32| counts * (SENSE_ADC_VREF_UV as f32 / 1000.0) / SENSE_ADC_MAX_COUNTS as f32;
        let avg = self.sum as f32 / self.n as f32;
        info!(
            "sense: {=str} n={} counts min={} max={} avg={=f32} spread={} | adc mV min={=f32} max={=f32} avg={=f32}",
            name,
            self.n,
            self.min,
            self.max,
            avg,
            self.max - self.min,
            to_mv(self.min as f32),
            to_mv(self.max as f32),
            to_mv(avg),
        );
        *self = Self::new();
    }
}

/// Internal ADC1: motor current (PA0, ACS723 via divider) and the RPM pot (PA1).
pub struct Sense<'d> {
    adc: Adc<'d, ADC1>,
    motor: AnyAdcChannel<'d, ADC1>,
    pot: AnyAdcChannel<'d, ADC1>,
    motor_stats: AdcStats,
}

impl<'d> Sense<'d> {
    pub fn new(
        adc: Adc<'d, ADC1>,
        motor: AnyAdcChannel<'d, ADC1>,
        pot: AnyAdcChannel<'d, ADC1>,
    ) -> Self {
        // embassy writes SMPR1 one slot off (channel n lands in SMPn+1), so
        // channel 1 (motor) would stay at the 1.5-cycle reset value. Set it here;
        // embassy never touches this slot.
        pac::ADC1.smpr1().modify(|w| w.set_smp(0, SAMPLE_TIME));
        info!("sense: adc ready");
        Self {
            adc,
            motor,
            pot,
            motor_stats: AdcStats::new(),
        }
    }

    /// Average of SENSE_OVERSAMPLE conversions, in raw 12-bit counts. Every
    /// individual conversion is also handed to `on_sample`.
    async fn read(
        adc: &mut Adc<'d, ADC1>,
        channel: &mut AnyAdcChannel<'d, ADC1>,
        mut on_sample: impl FnMut(u16),
    ) -> i16 {
        let mut sum: u32 = 0;
        for _ in 0..SENSE_OVERSAMPLE {
            let sample = adc.read(channel, SAMPLE_TIME).await;
            on_sample(sample);
            sum += sample as u32;
        }
        (sum / SENSE_OVERSAMPLE) as i16
    }

    pub async fn read_motor(&mut self) -> i16 {
        let stats = &mut self.motor_stats;
        let counts = Self::read(&mut self.adc, &mut self.motor, |s| {
            if SENSE_STATS_ENABLED {
                stats.record(s)
            }
        })
        .await;
        if SENSE_STATS_ENABLED {
            stats.log_if_due("motor");
        }
        counts
    }

    pub async fn read_pot(&mut self) -> i16 {
        Self::read(&mut self.adc, &mut self.pot, |_| {}).await
    }
}

#[embassy_executor::task]
pub async fn runner(mut sense: Sense<'static>, pubsub: &'static VoltagePubSub) {
    let motor = sense.read_motor().await;
    let pot = sense.read_pot().await;
    info!("sense: init, motor={} pot={} counts", motor, pot);
    loop {
        pubsub.publish_immediate(VoltageEvent::Motor(sense.read_motor().await));
        pubsub.publish_immediate(VoltageEvent::Pot(sense.read_pot().await));
        Timer::after(Duration::from_millis(SENSE_LOOP_MS)).await;
    }
}
