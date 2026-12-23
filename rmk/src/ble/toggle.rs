//! Fork patch: Bluetooth on/off, toggled by a user key (`BLE_TOGGLE_USER_KEY`, see
//! `Keyboard::process_user`). Off disconnects the current host and stops advertising until the
//! key is pressed again; USB keeps working. Not stored: a reset turns Bluetooth back on.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_sync::signal::Signal;

/// User key id of the toggle: the first free id after the profile keys and Next / Previous /
/// Clear bond / Switch output. Split builds use NUM_BLE_PROFILE + 4 for clear-peer and + 5 for the
/// dongle key, so there it comes after those.
#[cfg(not(feature = "split"))]
pub const BLE_TOGGLE_USER_KEY: u8 = crate::NUM_BLE_PROFILE as u8 + 4;
#[cfg(feature = "split")]
pub const BLE_TOGGLE_USER_KEY: u8 = crate::NUM_BLE_PROFILE as u8 + 6;

/// User key id that makes USB the output, the next one free. Only in `dongle` builds: there the
/// profile and dongle keys take the output off USB, see `Keyboard::process_user`.
#[cfg(all(feature = "dongle", not(feature = "split")))]
pub const USB_OUTPUT_USER_KEY: u8 = crate::NUM_BLE_PROFILE as u8 + 6;
#[cfg(all(feature = "dongle", feature = "split"))]
pub const USB_OUTPUT_USER_KEY: u8 = crate::NUM_BLE_PROFILE as u8 + 7;

static BLE_ENABLED: AtomicBool = AtomicBool::new(true);
/// Wakes the BLE connection loop (its only waiter) when the setting changes
static BLE_ENABLED_CHANGED: Signal<crate::RawMutex, ()> = Signal::new();

/// Whether Bluetooth is switched on
pub fn ble_enabled() -> bool {
    BLE_ENABLED.load(Ordering::Acquire)
}

pub(crate) fn toggle_ble_enabled() {
    let on = !BLE_ENABLED.fetch_xor(true, Ordering::AcqRel);
    info!("Bluetooth switched {}", if on { "on" } else { "off" });
    BLE_ENABLED_CHANGED.signal(());
}

/// Returns once Bluetooth is switched on
pub(crate) async fn wait_ble_enabled() {
    while !ble_enabled() {
        BLE_ENABLED_CHANGED.wait().await;
    }
}

/// Returns once Bluetooth is switched off
pub(crate) async fn wait_ble_disabled() {
    while ble_enabled() {
        BLE_ENABLED_CHANGED.wait().await;
    }
}
