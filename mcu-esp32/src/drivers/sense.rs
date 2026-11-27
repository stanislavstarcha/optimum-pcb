use defmt::info;
use embassy_sync::pubsub::PubSubBehavior;
use embassy_time::{Duration, Timer};
use embedded_hal_async::i2c::I2c;

use crate::config::{
    SENSE_CONVERSION_DELAY_MS, SENSE_LOOP_MS, SENSE_REG_CONFIG, SENSE_REG_CONVERSION,
};
use crate::events::{VoltageEvent, VoltagePubSub};

#[derive(Clone, Copy)]
pub enum Channel {
    AIN0,
    AIN1,
    AIN2,
    AIN3,
}

impl Channel {
    fn mux_bits(self) -> u16 {
        match self {
            Channel::AIN0 => 0b100,
            Channel::AIN1 => 0b101,
            Channel::AIN2 => 0b110,
            Channel::AIN3 => 0b111,
        }
    }
}

pub struct Sense<I2C> {
    addr: u8,
    i2c: I2C,
}

impl<I> Sense<I>
where
    I: I2c,
{
    pub fn new(addr: u8, i2c: I) -> Self {
        Self { addr, i2c }
    }

    pub async fn init(&mut self) -> Result<(), &'static str> {
        let mut buf = [0u8; 2];
        self.i2c
            .write_read(self.addr, &[SENSE_REG_CONFIG], &mut buf)
            .await
            .map_err(|_| "Sense probe failed")
    }

    pub async fn read_channel(&mut self, channel: Channel) -> Result<i16, I::Error> {
        let config: u16 = (1 << 15)       // OS: start single-shot conversion
            | (channel.mux_bits() << 12)  // MUX: single-ended channel
            | (0b001 << 9)               // PGA: ±4.096V (covers full 0-3.3V range)
            | (1 << 8)                   // MODE: single-shot
            | (0b100 << 5)              // DR: 128 SPS
            | 0b11; // COMP_QUE: disabled

        let [hi, lo] = config.to_be_bytes();
        self.i2c
            .write(self.addr, &[SENSE_REG_CONFIG, hi, lo])
            .await?;

        // 128 SPS => ~8ms per sample; wait to ensure conversion is ready
        Timer::after(Duration::from_millis(SENSE_CONVERSION_DELAY_MS)).await;

        let mut buf = [0u8; 2];
        self.i2c
            .write_read(self.addr, &[SENSE_REG_CONVERSION], &mut buf)
            .await?;

        Ok(i16::from_be_bytes(buf))
    }
}

#[embassy_executor::task]
pub async fn runner(mut sense: Sense<super::I2cBus>, pubsub: &'static VoltagePubSub) {
    if let Err(e) = sense.init().await {
        info!("Sense initialization failed: {}", e);
        return;
    }
    info!("Sense initialized successfully");

    loop {
        match sense.read_channel(Channel::AIN0).await {
            Ok(v) => pubsub.publish_immediate(VoltageEvent::Motor(v)),
            Err(_) => info!("AIN0 read error"),
        }

        match sense.read_channel(Channel::AIN1).await {
            Ok(v) => pubsub.publish_immediate(VoltageEvent::Pot(v)),
            Err(_) => info!("AIN1 read error"),
        }

        Timer::after(Duration::from_millis(SENSE_LOOP_MS)).await;
    }
}
