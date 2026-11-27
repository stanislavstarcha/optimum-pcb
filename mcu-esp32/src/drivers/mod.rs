use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

pub type I2cBus =
    I2cDevice<'static, CriticalSectionRawMutex, esp_hal::i2c::master::I2c<'static, esp_hal::Async>>;

pub mod control;
pub mod encoder;
pub mod motor;
pub mod oled;
pub mod pin;
pub mod sense;
