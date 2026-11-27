use embassy_sync::pubsub::PubSubBehavior;
use esp_hal::gpio::Input;

use crate::events::{PinEvent, PinPubSub, PinState};

#[embassy_executor::task(pool_size = 2)]
pub async fn runner(
    mut pin: Input<'static>,
    pubsub: &'static PinPubSub,
    event: fn(PinState) -> PinEvent,
) {
    loop {
        pin.wait_for_any_edge().await;
        pubsub.publish_immediate(event(match pin.is_high() {
            true => PinState::Raising,
            false => PinState::Falling,
        }));
    }
}
