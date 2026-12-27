//! Fork patch (`mode_keys` feature): one user key per mode, as usual on tri-mode keyboards, in place
//! of RMK's stock user keys. With N Bluetooth profiles:
//!
//! - `User0` to `User(N-1)`: Bluetooth with that profile. Held for 5 s, it forgets the profile's host
//!   and waits for a new one.
//! - `UserN`: the 2.4 GHz dongle. Held for 5 s, it forgets the dongle and looks for a new one.
//! - `User(N+1)`: USB. Switches the radio off until one of the keys above is pressed. Without a cable
//!   that makes it the off switch.
//! - `User(N+2)`, split keyboards only: held for 5 s, it forgets the other half (stock `User(N+4)`).
//!
//! The mode is RMK's preferred connection, so it is stored. A wireless mode that isn't connected
//! leaves the output to a USB host, if there is one. While the keyboard works through the dongle, it is
//! not on USB, see `usb/cable.rs`.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_sync::channel::Channel;
use rmk_types::connection::ConnectionType;

use crate::ble::profile::{BleProfileAction, DONGLE_PROFILE};
use crate::ble::toggle::set_ble_enabled;
use crate::channel::BLE_PROFILE_CHANNEL;
use crate::event::KeyboardEvent;
use crate::keyboard::Keyboard;
use crate::state::prefer;

/// User key ids. The dongle's bond slot comes right after the profiles, and so does its key.
const DONGLE_KEY: u8 = DONGLE_PROFILE;
const USB_KEY: u8 = DONGLE_KEY + 1;
#[cfg(feature = "split")]
const CLEAR_PEER_KEY: u8 = DONGLE_KEY + 2;

/// What an indicator can't tell from RMK's connection status
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModeEvent {
    /// A mode key was pressed, maybe the one of the mode in use
    Chosen(ConnectionType),
    /// A mode key was held for 5 s: its host or dongle is forgotten
    Forgotten,
}

static EVENTS: Channel<crate::RawMutex, ModeEvent, 4> = Channel::new();
static PAIRING: AtomicBool = AtomicBool::new(false);

/// The next event for the indicator, its only reader
pub async fn next_event() -> ModeEvent {
    EVENTS.receive().await
}

/// Whether the current search is for a new host or dongle, as opposed to the known one
pub fn pairing() -> bool {
    PAIRING.load(Ordering::Acquire)
}

pub(crate) fn set_pairing(pairing: bool) {
    PAIRING.store(pairing, Ordering::Release);
}

/// Dropped if there is no indicator to read it
fn tell(event: ModeEvent) {
    let _ = EVENTS.try_send(event);
}

/// Make `mode` the one in use and store it.
async fn choose(mode: ConnectionType) {
    set_ble_enabled(mode == ConnectionType::Ble);
    prefer(mode).await;
}

impl Keyboard<'_> {
    pub(crate) async fn process_user(&mut self, id: u8, event: KeyboardEvent) {
        match (id, event.pressed) {
            (0..=DONGLE_KEY, true) => {
                if self.held_for_5s().await {
                    info!("[mode] forgetting the bond of slot {}", id);
                    // First the radio: while it is off, switching it on cancels a profile change
                    choose(ConnectionType::Ble).await;
                    BLE_PROFILE_CHANNEL.send(BleProfileAction::ClearSlot(id)).await;
                    BLE_PROFILE_CHANNEL.send(BleProfileAction::Switch(id)).await;
                    tell(ModeEvent::Forgotten);
                }
            }
            (0..=DONGLE_KEY, false) => {
                info!("[mode] wireless, slot {}", id);
                choose(ConnectionType::Ble).await;
                BLE_PROFILE_CHANNEL.send(BleProfileAction::Switch(id)).await;
                tell(ModeEvent::Chosen(ConnectionType::Ble));
            }
            (USB_KEY, false) => {
                info!("[mode] USB");
                choose(ConnectionType::Usb).await;
                tell(ModeEvent::Chosen(ConnectionType::Usb));
            }
            #[cfg(feature = "split")]
            (CLEAR_PEER_KEY, true) => {
                if self.held_for_5s().await {
                    info!("[mode] forgetting the other half");
                    crate::event::publish_event(crate::event::ClearPeerEvent);
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use embassy_futures::join::join;
    use rmk_types::ble::BleState;
    use rmk_types::connection::UsbState;

    use super::*;
    use crate::ble::toggle::ble_enabled;
    use crate::channel::FLASH_CHANNEL;
    use crate::keyboard::test::create_test_keyboard;
    use crate::state::{active_transport, set_ble_state, set_usb_state};
    use crate::test_support::test_block_on as block_on;

    fn key(pressed: bool) -> KeyboardEvent {
        KeyboardEvent::key(0, 0, pressed)
    }

    fn drain() {
        FLASH_CHANNEL.clear();
        BLE_PROFILE_CHANNEL.clear();
        EVENTS.clear();
    }

    #[test]
    fn every_mode_has_its_key() {
        block_on(async {
            let mut keyboard = create_test_keyboard();
            drain();
            set_usb_state(UsbState::Configured);
            set_ble_state(BleState::Connected);

            for slot in 0..=DONGLE_PROFILE {
                keyboard.process_user(USB_KEY, key(true)).await;
                keyboard.process_user(USB_KEY, key(false)).await;
                assert_eq!(active_transport(), Some(ConnectionType::Usb));
                assert!(!ble_enabled(), "USB switches the radio off");
                assert_eq!(EVENTS.try_receive(), Ok(ModeEvent::Chosen(ConnectionType::Usb)));
                assert!(BLE_PROFILE_CHANNEL.try_receive().is_err(), "USB keeps the profile");

                keyboard.process_user(slot, key(false)).await;
                assert_eq!(active_transport(), Some(ConnectionType::Ble), "slot {slot}");
                assert!(ble_enabled(), "slot {slot}");
                assert!(matches!(BLE_PROFILE_CHANNEL.try_receive(), Ok(BleProfileAction::Switch(s)) if s == slot));
                assert_eq!(EVENTS.try_receive(), Ok(ModeEvent::Chosen(ConnectionType::Ble)));
                FLASH_CHANNEL.clear();
            }
        });
    }

    #[test]
    fn holding_a_wireless_key_forgets_its_bond() {
        block_on(async {
            let mut keyboard = create_test_keyboard();
            drain();
            // From USB, with the radio off
            keyboard.process_user(USB_KEY, key(false)).await;
            drain();
            let hold = keyboard.process_user(DONGLE_KEY, key(true));
            let (_, actions) = join(hold, async {
                (BLE_PROFILE_CHANNEL.receive().await, BLE_PROFILE_CHANNEL.receive().await)
            })
            .await;
            assert!(matches!(actions.0, BleProfileAction::ClearSlot(DONGLE_PROFILE)));
            assert!(matches!(actions.1, BleProfileAction::Switch(DONGLE_PROFILE)));
            assert!(ble_enabled());
            assert_eq!(EVENTS.try_receive(), Ok(ModeEvent::Forgotten));
            drain();
        });
    }

    #[test]
    fn stock_user_keys_do_nothing() {
        block_on(async {
            let mut keyboard = create_test_keyboard();
            drain();
            for id in USB_KEY + 1..32 {
                keyboard.process_user(id, key(false)).await;
            }
            assert!(BLE_PROFILE_CHANNEL.try_receive().is_err());
            assert!(EVENTS.try_receive().is_err());
        });
    }
}
