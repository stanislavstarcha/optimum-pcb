//! IR2127 overcurrent fault (NFAULT-MCU, PA3).
//!
//! The IR2127 pulls !FAULT low when its CS input trips and releases it on the
//! next rising edge of IN, so the pulse can be as short as one PWM period. The
//! TLP2361 opto passes it through to PA3 as an active-low signal. The pin is
//! edge-triggered so even a single short pulse is never missed.

use defmt::{info, warn};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_sync::pubsub::PubSubBehavior;

use crate::events::{PinEvent, PinPubSub, PinState};

#[embassy_executor::task]
pub async fn runner(mut pin: ExtiInput<'static, Async>, pubsub: &'static PinPubSub) {
    if pin.is_high() {
        info!("fault: init, ok");
    } else {
        warn!("fault: init, !FAULT asserted");
    }
    loop {
        pin.wait_for_falling_edge().await;
        warn!("fault: !FAULT asserted");
        pubsub.publish_immediate(PinEvent::Fault(PinState::Falling));
        pin.wait_for_high().await;
        info!("fault: cleared");
        pubsub.publish_immediate(PinEvent::Fault(PinState::Raising));
    }
}
