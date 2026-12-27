//! Fork patch (`mode_keys` feature): the cable of a keyboard that works through a 2.4 GHz dongle.
//!
//! With the cable and the dongle in the same computer, it would find the keyboard twice, and Vial would
//! list it twice. So the keyboard leaves USB while it works through the dongle, and the cable only
//! charges. It is back at once when another mode is chosen, and after a while when the dongle is gone.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_futures::select::select;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use rmk_types::ble::BleState;
use rmk_types::connection::{ConnectionStatus, ConnectionType};

use crate::RawMutex;
use crate::ble::profile::DONGLE_PROFILE;
use crate::state::current_connection_status;

/// From connecting to the dongle until the keyboard leaves USB. By then a dongle that has no computer
/// has said so, see `host_state_to_keyboard` in `dongle/mod.rs`, and nobody ends up without a keyboard.
const DONGLE_SETTLED: Duration = Duration::from_secs(6);
/// From losing the dongle until the keyboard is back on USB. Usually the dongle is back before that.
const DONGLE_LOST: Duration = Duration::from_secs(10);

static CHANGED: Signal<RawMutex, ()> = Signal::new();
/// Whether the dongle has a computer that is awake. It has, unless the dongle says otherwise.
static COMPUTER_AWAKE: AtomicBool = AtomicBool::new(true);

pub(crate) fn status_changed(status: &ConnectionStatus) {
    if status.ble.state != BleState::Connected {
        COMPUTER_AWAKE.store(true, Ordering::Release);
    }
    CHANGED.signal(());
}

pub(crate) fn computer_awake(awake: bool) {
    COMPUTER_AWAKE.store(awake, Ordering::Release);
    CHANGED.signal(());
}

/// Decides when the keyboard leaves USB and comes back
struct CableSwitch {
    on_usb: bool,
    /// Since when it should be the other way round
    since: Option<Instant>,
}

impl CableSwitch {
    const fn new() -> Self {
        Self {
            on_usb: true,
            since: None,
        }
    }

    /// Returns when to look again, if a change is coming up.
    fn update(&mut self, status: &ConnectionStatus, computer_awake: bool, now: Instant) -> Option<Instant> {
        let dongle_mode = status.preferred == ConnectionType::Ble && status.ble.profile == DONGLE_PROFILE;
        let (on_usb, delay) = if !dongle_mode {
            (true, Duration::from_ticks(0))
        } else if status.ble.state != BleState::Connected {
            (true, DONGLE_LOST)
        } else if computer_awake {
            (false, DONGLE_SETTLED)
        } else {
            // There is no computer, or it sleeps, and a change on USB could wake it.
            (self.on_usb, Duration::from_ticks(0))
        };
        if on_usb == self.on_usb {
            self.since = None;
            return None;
        }
        let due = *self.since.get_or_insert(now) + delay;
        if now < due {
            return Some(due);
        }
        self.on_usb = on_usb;
        self.since = None;
        None
    }
}

/// Tells `set_on_usb` whenever the keyboard has to leave USB or to come back. It starts on USB.
async fn run(mut set_on_usb: impl FnMut(bool)) -> ! {
    let mut switch = CableSwitch::new();
    loop {
        let before = switch.on_usb;
        let due = switch.update(
            &current_connection_status(),
            COMPUTER_AWAKE.load(Ordering::Acquire),
            Instant::now(),
        );
        if switch.on_usb != before {
            info!("[usb] on the cable: {}", switch.on_usb);
            set_on_usb(switch.on_usb);
        }
        match due {
            Some(due) => {
                select(Timer::at(due), CHANGED.wait()).await;
            }
            None => CHANGED.wait().await,
        }
    }
}

#[cfg(feature = "_nrf_ble")]
mod nrf {
    use embassy_futures::select::{Either, select};
    use embassy_nrf::usb::vbus_detect::{SoftwareVbusDetect, VbusDetect};
    use embassy_time::Timer;
    use static_cell::StaticCell;

    use crate::core_traits::Runnable;

    /// What the USB driver sees: a cable, as long as the keyboard is to be on it
    pub struct CableDetect<V> {
        cable: V,
        on_usb: &'static SoftwareVbusDetect,
    }

    impl<V: VbusDetect> VbusDetect for CableDetect<V> {
        fn is_usb_detected(&self) -> bool {
            self.on_usb.is_usb_detected() && self.cable.is_usb_detected()
        }

        async fn wait_power_ready(&mut self) -> Result<(), ()> {
            // The event `cable` waits for belongs to plugging in, which may be long ago. So have it look
            // at the supply again and again.
            loop {
                if let Either::First(ready) = select(self.cable.wait_power_ready(), Timer::after_millis(5)).await {
                    return ready;
                }
            }
        }
    }

    /// Run it with the other parts of the keyboard.
    pub struct CableRunner {
        on_usb: &'static SoftwareVbusDetect,
    }

    impl Runnable for CableRunner {
        async fn run(&mut self) -> ! {
            super::run(|on_usb| self.on_usb.detected(on_usb)).await
        }
    }

    /// Makes a keyboard leave USB while it works through a dongle. `cable` is what the USB driver would
    /// get otherwise. To be called once.
    pub fn leave_for_dongle<V: VbusDetect>(cable: V) -> (CableDetect<V>, CableRunner) {
        static ON_USB: StaticCell<SoftwareVbusDetect> = StaticCell::new();
        let on_usb = &*ON_USB.init(SoftwareVbusDetect::new(true, true));
        (CableDetect { cable, on_usb }, CableRunner { on_usb })
    }
}
#[cfg(feature = "_nrf_ble")]
pub use nrf::{CableDetect, CableRunner, leave_for_dongle};

#[cfg(test)]
mod tests {
    use core::cell::RefCell;

    use embassy_futures::select::select;
    use rmk_types::ble::BleStatus;
    use rmk_types::connection::UsbState;

    use super::*;
    use crate::state::{set_ble_profile, set_ble_state, set_preferred_connection};
    use crate::test_support::test_block_on as block_on;

    fn wireless(profile: u8, state: BleState) -> ConnectionStatus {
        ConnectionStatus {
            usb: UsbState::Configured,
            ble: BleStatus { profile, state },
            preferred: ConnectionType::Ble,
        }
    }

    fn at(ms: u64) -> Instant {
        Instant::from_millis(ms)
    }

    /// One that has left USB at 0 s
    fn left() -> CableSwitch {
        CableSwitch {
            on_usb: false,
            since: None,
        }
    }

    #[test]
    fn leaves_once_the_dongle_has_settled() {
        let mut switch = CableSwitch::new();
        let connected = wireless(DONGLE_PROFILE, BleState::Connected);
        assert_eq!(switch.update(&connected, true, at(1_000)), Some(at(7_000)));
        assert_eq!(switch.update(&connected, true, at(6_999)), Some(at(7_000)));
        assert!(switch.on_usb);
        assert_eq!(switch.update(&connected, true, at(7_000)), None);
        assert!(!switch.on_usb);
    }

    #[test]
    fn a_link_that_breaks_early_changes_nothing() {
        let mut switch = CableSwitch::new();
        switch.update(&wireless(DONGLE_PROFILE, BleState::Connected), true, at(0));
        switch.update(&wireless(DONGLE_PROFILE, BleState::Advertising), true, at(5_000));
        let connected = wireless(DONGLE_PROFILE, BleState::Connected);
        assert_eq!(switch.update(&connected, true, at(6_000)), Some(at(12_000)));
        assert!(switch.on_usb);
    }

    #[test]
    fn a_dongle_without_a_computer_leaves_the_keyboard_on_usb() {
        let mut switch = CableSwitch::new();
        let connected = wireless(DONGLE_PROFILE, BleState::Connected);
        switch.update(&connected, true, at(0));
        assert_eq!(switch.update(&connected, false, at(4_000)), None);
        assert_eq!(switch.update(&connected, false, at(60_000)), None);
        assert!(switch.on_usb);
        // Now the computer is there
        assert_eq!(switch.update(&connected, true, at(61_000)), Some(at(67_000)));
    }

    #[test]
    fn a_sleeping_computer_is_left_alone() {
        let mut switch = left();
        assert_eq!(
            switch.update(&wireless(DONGLE_PROFILE, BleState::Connected), false, at(60_000)),
            None
        );
        assert!(!switch.on_usb);
    }

    #[test]
    fn another_mode_brings_it_back_at_once() {
        for status in [
            wireless(0, BleState::Inactive),
            wireless(DONGLE_PROFILE - 1, BleState::Connected),
            ConnectionStatus {
                preferred: ConnectionType::Usb,
                ..wireless(DONGLE_PROFILE, BleState::Connected)
            },
        ] {
            let mut switch = left();
            assert_eq!(switch.update(&status, true, at(1_000)), None);
            assert!(switch.on_usb, "{status:?}");
            assert_eq!(switch.update(&status, true, at(100_000)), None);
            assert!(switch.on_usb, "{status:?}");
        }
    }

    #[test]
    fn a_lost_dongle_brings_it_back_after_a_while() {
        let mut switch = left();
        // The search goes through several states, that doesn't start the time again
        for (ms, state) in [
            (0, BleState::Inactive),
            (100, BleState::Advertising),
            (5_000, BleState::Inactive),
            (9_999, BleState::Advertising),
        ] {
            assert_eq!(
                switch.update(&wireless(DONGLE_PROFILE, state), true, at(ms)),
                Some(at(10_000))
            );
            assert!(!switch.on_usb);
        }
        switch.update(&wireless(DONGLE_PROFILE, BleState::Advertising), true, at(10_000));
        assert!(switch.on_usb);
    }

    #[test]
    fn a_short_break_changes_nothing() {
        let mut switch = left();
        switch.update(&wireless(DONGLE_PROFILE, BleState::Advertising), true, at(0));
        assert_eq!(
            switch.update(&wireless(DONGLE_PROFILE, BleState::Connected), true, at(9_000)),
            None
        );
        // The next break gets its full time
        switch.update(&wireless(DONGLE_PROFILE, BleState::Advertising), true, at(20_000));
        assert_eq!(
            switch.update(&wireless(DONGLE_PROFILE, BleState::Advertising), true, at(21_000)),
            Some(at(30_000))
        );
    }

    /// The runner follows RMK's status and what the dongle says.
    #[test]
    fn runs_with_the_keyboard() {
        let calls = RefCell::new(std::vec::Vec::new());
        let start = RefCell::new(Instant::from_ticks(0));
        let sleep = |ms| Timer::after_millis(ms);
        block_on(select(
            async {
                *start.borrow_mut() = Instant::now();
                run(|on_usb| calls.borrow_mut().push((start.borrow().elapsed().as_secs(), on_usb))).await
            },
            async {
                sleep(500).await;
                set_preferred_connection(ConnectionType::Ble);
                set_ble_profile(DONGLE_PROFILE);
                set_ble_state(BleState::Advertising);
                set_ble_state(BleState::Connected);
                sleep(3_000).await;
                computer_awake(false);
                sleep(10_000).await;
                assert!(calls.borrow().is_empty(), "no computer behind the dongle");
                computer_awake(true); // at 13.5 s
                sleep(9_000).await;
                computer_awake(false);
                set_ble_state(BleState::Advertising); // at 22.5 s, and what the dongle said is void
                sleep(13_000).await;
                set_ble_state(BleState::Connected); // at 35.5 s
                sleep(10_000).await;
                set_preferred_connection(ConnectionType::Usb); // at 45.5 s
                sleep(1_000).await;
            },
        ));
        assert_eq!(*calls.borrow(), [(19, false), (32, true), (41, false), (45, true)]);
    }
}
