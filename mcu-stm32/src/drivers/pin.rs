use defmt::info;
use embassy_stm32::gpio::Input;
use embassy_sync::pubsub::PubSubBehavior;
use embassy_time::{Duration, Ticker};

use crate::config::PIN_POLL_MS;
use crate::events::{PinEvent, PinPubSub, PinState};

fn level(high: bool) -> &'static str {
    if high { "high" } else { "low" }
}

/// Polls the pin and publishes every level change. The poll period doubles as
/// a debounce for the mechanical contacts.
#[embassy_executor::task(pool_size = 4)]
pub async fn runner(
    pin: Input<'static>,
    name: &'static str,
    pubsub: &'static PinPubSub,
    event: fn(PinState) -> PinEvent,
) {
    let mut ticker = Ticker::every(Duration::from_millis(PIN_POLL_MS));
    let mut last = pin.is_high();
    info!("{=str}: init, {=str}", name, level(last));
    loop {
        ticker.next().await;
        let high = pin.is_high();
        if high != last {
            info!("{=str}: {=str} -> {=str}", name, level(last), level(high));
            last = high;
            pubsub.publish_immediate(event(match high {
                true => PinState::Raising,
                false => PinState::Falling,
            }));
        }
    }
}
