//! Dongle firmware (`dongle` feature): a BLE central that relays one of its
//! bonded RMK keyboards at a time to a USB host.
//!
//! Toward the keyboard it is a HID-over-GATT client; for everything else it is
//! a relay. The keyboard's host protocol (Rynk frames, or Vial reports with the
//! `vial` feature) passes through unparsed in both directions, so the dongle
//! answers no command of its own and never tracks the protocol. Keymaps and
//! storage stay on the keyboard; the dongle stores only the bonds.
//!
//! Two tasks, joined by [`Dongle::run`]:
//! - `ble_task`: the trouble runner, with the scan handler below;
//! - [`DongleCentral::run`]: find a keyboard, connect, secure, relay, repeat.

pub(crate) mod event;
pub mod link;
#[cfg(not(feature = "vial"))]
mod router;
#[cfg(feature = "vial")]
mod vial_router;
use core::cell::Cell;

use bt_hci::cmd::le::{LeReadLocalSupportedFeatures, LeSetPhy, LeSetScanParams};
use bt_hci::controller::{ControllerCmdAsync, ControllerCmdSync};
use bt_hci::param::{AddrKind, BdAddr, LeAdvEventKind, Status};
use embassy_futures::join::join;
use embassy_futures::select::{Either, Either4, select, select4};
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_deadline, with_timeout};
use rmk_types::connection::UsbState;
#[cfg(not(feature = "vial"))]
use rmk_types::protocol::rynk::{RYNK_BLE_CHUNK_SIZE, RYNK_INPUT_CHAR_UUID, RYNK_OUTPUT_CHAR_UUID, RYNK_SERVICE_UUID};
pub use router::DongleRouter;
#[cfg(feature = "vial")]
use router::VialReport;
use trouble_host::prelude::*;
use usbd_hid::descriptor::{MediaKeyboardReport, MouseReport, SystemControlReport};
#[cfg(feature = "vial")]
use vial_router as router;

#[cfg(not(feature = "llpm"))]
use crate::ble::LlpmCmds;
use crate::ble::adv::Adv;
#[cfg(feature = "llpm")]
use crate::ble::llpm::{self, LlpmCmds};
use crate::ble::profile::{ProfileInfo, ProfileManager};
use crate::ble::scan::{DONGLE_CONNECT_WINDOW, DONGLE_SCAN_WINDOW, scan_config, start_scan};
use crate::ble::wait_for_stack_started;
use crate::channel::send_hid_report;
use crate::core_traits::Runnable;
use crate::dongle::event::{DONGLE_EVENT_CHAR_UUID, DONGLE_EVENT_SERVICE_UUID, DongleEvent};
use crate::event::{ConnectionStatusChangeEvent, EventSubscriber, LedIndicatorEvent, SubscribableEvent, publish_event};
use crate::hid::{KeyboardReport, Report};
use crate::keyboard::current_led_indicator;
use crate::state::{current_profile, current_usb_state};
use crate::{DONGLE_PAIRING_WINDOW_SECS, RawMutex};

/// The dongle relays exactly one keyboard at a time.
const DONGLE_CONNECTIONS_MAX: usize = 1;

/// Fork patch: how many keyboards the dongle remembers, one bond slot each. Their addresses have to
/// fit into the controller's filter accept list, which holds 8 on Nordic chips.
const DONGLE_KEYBOARDS: usize = 8;

/// Fork patch: how often the dongle tries to pair with a keyboard that seeks one. Once the dongle knows
/// a keyboard, a single failed try would leave the new one waiting until the dongle is plugged in again.
/// Tries do fail: a computer that is paired with the new keyboard answers its advertisements as well.
const PAIRING_TRIES: u8 = 10;

/// trouble's `CHANNELS` counts only dynamic L2CAP channels (fixed
/// signalling/ATT/SMP are free); the dongle only talks GATT, so zero.
const DONGLE_L2CAP_CHANNELS_MAX: usize = 0;

/// The trailing `1, 2` are `ADV_SETS` (its default) and `BONDS`: the stack holds
/// the bond of the active slot only, and one that is replaced is pruned only
/// after the new pairing succeeds — one slot would lose the new bond on reboot.
type DongleBleResources = HostResources<DefaultPacketPool, DONGLE_CONNECTIONS_MAX, DONGLE_L2CAP_CHANNELS_MAX, 1, 2>;

/// What the 6 covers:
/// - the keyboard report service
/// - the host-protocol(rynk or vial) HID service
/// - rynk's custom service
/// - the dongle event service
/// - fork patch: Generic Access and Device Information, for the keyboard's name
type Client<'a, C> = GattClient<'a, C, DefaultPacketPool, 6>;

/// Which keyboard a connection is to. Decides whether the link pairs or
/// encrypts, and whether a rejected key means the stored bond is dead.
#[derive(Clone, Copy, PartialEq)]
enum Peer {
    /// A keyboard this dongle already holds a bond for.
    Bonded,
    /// A keyboard from a pairing window.
    New,
}

/// What the scan handler tells [`DongleCentral`]. Inside the BLE runner it has
/// no access to bonds or profiles, so it only reports; the dongle task decides.
struct ScanHandler {
    /// The addresses of the bonded keyboards to watch, by slot;
    /// [`DongleCentral::run`] updates them whenever it re-reads the bonds.
    bonded_addrs: BlockingMutex<RawMutex, Cell<[Option<BdAddr>; DONGLE_KEYBOARDS]>>,
    /// The most recent keyboard seen seeking a dongle, and its RSSI.
    seeking_keyboard: Signal<RawMutex, ((AddrKind, BdAddr), i8)>,
    /// The slot of a bonded keyboard that asked for the dongle: a directed
    /// advertisement, or seeking again after clearing its bond. Only this
    /// triggers a connect to it.
    bonded_asked: Signal<RawMutex, u8>,
}

impl ScanHandler {
    fn new() -> Self {
        Self {
            bonded_addrs: BlockingMutex::new(Cell::new([None; DONGLE_KEYBOARDS])),
            seeking_keyboard: Signal::new(),
            bonded_asked: Signal::new(),
        }
    }

    /// The keyboard to adopt in a pairing window that ends at `deadline`: the
    /// strongest seen seeking within 2s of the first one. The user has set it
    /// seeking on purpose, so it beats a bonded keyboard that asks to reconnect.
    /// That one ends the window after a moment if no seeker shows up.
    async fn pick_seeker(&self, mut deadline: Instant) -> Option<(AddrKind, BdAddr)> {
        let mut best: Option<((AddrKind, BdAddr), i8)> = None;
        while let Ok(seen) =
            with_deadline(deadline, select(self.seeking_keyboard.wait(), self.bonded_asked.wait())).await
        {
            match seen {
                Either::First((addr, rssi)) => {
                    if best.is_none() {
                        deadline = Instant::now() + Duration::from_secs(2);
                    }
                    if best.is_none_or(|(_, best_rssi)| rssi > best_rssi) {
                        best = Some((addr, rssi));
                    }
                }
                Either::Second(_) if best.is_none() => {
                    deadline = deadline.min(Instant::now() + Duration::from_millis(300));
                }
                Either::Second(_) => {}
            }
        }
        best.map(|(addr, _)| addr)
    }
}

/// The slot for a newly paired keyboard: its old one if it pairs again, else a
/// free one, else the one after the last used, which spares that keyboard.
fn slot_for_new(bonded: &[Option<Address>; DONGLE_KEYBOARDS], addr: BdAddr, last_used: u8) -> u8 {
    bonded
        .iter()
        .position(|bond| bond.is_some_and(|bond| bond.addr == addr))
        .or_else(|| bonded.iter().position(Option::is_none))
        .unwrap_or((last_used as usize + 1) % DONGLE_KEYBOARDS) as u8
}

impl EventHandler for ScanHandler {
    fn on_adv_reports(&self, mut it: LeAdvReportsIter<'_>) {
        while let Some(Ok(report)) = it.next() {
            let slot = self
                .bonded_addrs
                .lock(|addrs| addrs.get())
                .iter()
                .position(|addr| *addr == Some(report.addr));
            if Adv::decode(report.data) == Some(Adv::DongleSeeking) {
                debug!("[dongle] seeking keyboard {:?} rssi {}", report.addr, report.rssi);
                self.seeking_keyboard
                    .signal(((report.addr_kind, report.addr), report.rssi));
                // Seeking again means it cleared its bond; the reconnect will re-pair.
                if let Some(slot) = slot {
                    self.bonded_asked.signal(slot as u8);
                }
            // Directed advertisements are only reported to their target: us.
            } else if let Some(slot) = slot
                && report.event_kind == LeAdvEventKind::AdvDirectInd
            {
                self.bonded_asked.signal(slot as u8);
            }
        }
    }
}

/// The dongle runnable. It owns and sizes its own BLE stack — the keyboard
/// side's [`crate::ble::BleTransport`] is not involved, so one build can carry
/// both kinds of binaries. The USB side is a normal [`crate::usb::UsbTransport`]
/// serving the same [`DongleRouter`].
pub struct Dongle<'a, C> {
    /// Taken by `run`, which owns the stack and its resources.
    controller: Option<C>,
    address: [u8; 6],
    router: &'a DongleRouter,
}

impl<'a, C> Dongle<'a, C> {
    /// `router` must be the one this binary's [`crate::usb::UsbTransport`] serves.
    pub fn new(controller: C, address: [u8; 6], router: &'a DongleRouter) -> Self {
        Self {
            controller: Some(controller),
            address,
            router,
        }
    }
}

impl<C> Runnable for Dongle<'_, C>
where
    C: Controller
        + ControllerCmdAsync<LeSetPhy>
        + ControllerCmdSync<LeReadLocalSupportedFeatures>
        + ControllerCmdSync<LeSetScanParams>
        + LlpmCmds,
{
    async fn run(&mut self) -> ! {
        let controller = self.controller.take().expect("Dongle::run called twice");
        let mut resources = DongleBleResources::new();
        let stack = trouble_host::new(controller, &mut resources)
            .set_random_address(Address::random(self.address))
            .build();
        let stack = &stack;
        let scan = ScanHandler::new();
        let mut central = DongleCentral {
            stack,
            scan: &scan,
            router: self.router,
            profiles: ProfileManager::new(stack),
            pairing_due: PAIRING_TRIES,
        };

        join(crate::ble::ble_task(stack.runner(), &scan), central.run()).await;
        unreachable!("Dongle sub-tasks must run forever")
    }
}

/// The dongle's BLE central: the state that outlives one connection.
/// Per-connection state — the link, its GATT client — is passed as arguments.
struct DongleCentral<'b, 's: 'b, C: Controller + ControllerCmdAsync<LeSetPhy>> {
    stack: &'b Stack<'s, C, DefaultPacketPool>,
    scan: &'b ScanHandler,
    router: &'b DongleRouter,
    /// One slot per remembered keyboard; the active one belongs to the keyboard
    /// that is connected or was connected last.
    profiles: ProfileManager<'b, 's, C, DefaultPacketPool, DONGLE_KEYBOARDS>,
    /// Open a pairing window before looking for the bonded keyboards, up to this
    /// many times if pairing fails: at boot, and for a keyboard that has cleared
    /// its side of a bond.
    pairing_due: u8,
}

impl<'b, 's: 'b, C> DongleCentral<'b, 's, C>
where
    C: Controller
        + ControllerCmdAsync<LeSetPhy>
        + ControllerCmdSync<LeReadLocalSupportedFeatures>
        + ControllerCmdSync<LeSetScanParams>
        + LlpmCmds,
{
    async fn run(&mut self) -> ! {
        wait_for_stack_started().await;
        self.profiles.load_bonded_devices().await;
        self.profiles.update_stack_bonds();

        loop {
            let mut bonded = [None; DONGLE_KEYBOARDS];
            for bond in self.profiles.bonds() {
                if let Some(slot) = bonded.get_mut(bond.slot_num as usize) {
                    *slot = Some(bond.info.identity.addr);
                }
            }
            self.scan
                .bonded_addrs
                .lock(|addrs| addrs.set(bonded.map(|bond| bond.map(|addr: Address| addr.addr))));
            let known: heapless::Vec<Address, DONGLE_KEYBOARDS> = bonded.iter().flatten().copied().collect();

            let (slot, address, peer) = if self.pairing_due > 0 || known.is_empty() {
                self.pairing_due = self.pairing_due.saturating_sub(1);
                let Some((kind, addr)) = self.run_pairing_window().await else {
                    self.pairing_due = 0;
                    continue;
                };
                (
                    slot_for_new(&bonded, addr, current_profile()),
                    Address { kind, addr },
                    Peer::New,
                )
            } else {
                // Connect only once a keyboard asks for the dongle; its bare address
                // would match its host advertising too. The accept list drops other traffic.
                self.scan.bonded_asked.reset();
                let session = start_scan(self.stack, DONGLE_SCAN_WINDOW, &known).await;
                let slot = self.scan.bonded_asked.wait().await;
                session.stop().await;
                let Some(address) = bonded[slot as usize] else {
                    continue;
                };
                (slot, address, Peer::Bonded)
            };

            // The stack gets the bond of the active slot, so switch before connecting.
            self.profiles.switch_profile(slot).await;
            if let Some(conn) = self.connect(address).await {
                self.run_connection(conn, peer).await;
            }
            Timer::after_millis(500).await;
        }
    }

    async fn connect(&self, address: Address) -> Option<Connection<'b, DefaultPacketPool>> {
        #[cfg(feature = "llpm")]
        llpm::enable(self.stack).await;

        let mut central = self.stack.central();

        let config = ConnectConfig {
            connect_params: RequestedConnParams {
                min_connection_interval: Duration::from_micros(7500),
                max_connection_interval: Duration::from_micros(7500),
                max_latency: 0,
                supervision_timeout: Duration::from_secs(30),
                ..Default::default()
            },
            // Fork patch: listen all the time, a new keyboard's computer may compete for it
            scan_config: ScanConfig {
                filter_accept_list: &[address],
                ..scan_config(DONGLE_CONNECT_WINDOW)
            },
        };
        // If the keyboard is absent the attempt times out; the caller's loop retries.
        match with_timeout(Duration::from_secs(15), central.connect(&config)).await {
            Ok(Ok(conn)) => Some(conn),
            Ok(Err(e)) => {
                #[cfg(feature = "defmt")]
                let e = defmt::Debug2Format(&e);
                debug!("[dongle] connect error: {:?}", e);
                None
            }
            Err(_) => None,
        }
    }

    /// Scan for keyboards seeking a dongle and return the one to adopt, see
    /// [`ScanHandler::pick_seeker`].
    async fn run_pairing_window(&self) -> Option<(AddrKind, BdAddr)> {
        info!("[dongle] pairing window open for {}s", DONGLE_PAIRING_WINDOW_SECS);
        self.scan.seeking_keyboard.reset();
        self.scan.bonded_asked.reset();
        let deadline = Instant::now() + Duration::from_secs(DONGLE_PAIRING_WINDOW_SECS as u64);

        let Ok(session) = with_deadline(deadline, start_scan(self.stack, DONGLE_SCAN_WINDOW, &[])).await else {
            info!("[dongle] pairing window closed, the scanner never started");
            return None;
        };
        let found = self.scan.pick_seeker(deadline).await;
        match found {
            Some((_, addr)) => info!("[dongle] pairing candidate {:?}", addr),
            None => info!("[dongle] pairing window closed, no new keyboard"),
        }
        // The connect that follows fails unless the controller has fully stopped scanning.
        session.stop().await;
        found
    }

    /// One connection from start to end: secure it, relay over it, and release
    /// everything still held on the host when it drops.
    async fn run_connection(&mut self, conn: Connection<'b, DefaultPacketPool>, peer: Peer) {
        if !self.secure_connection(&conn, peer).await {
            info!("[dongle] securing failed");
        } else if let Ok(client) = Client::new(self.stack, &conn).await {
            // The client task receives notifications and the watcher drains connection
            // events; the relay runs beside them and ends when either one ends.
            let ended = select4(
                client.task(),
                self.watch_connection(&conn),
                self.discover_and_relay(
                    #[cfg(any(not(feature = "vial"), feature = "llpm"))]
                    &conn,
                    &client,
                ),
                link::restart_requested(),
            )
            .await;

            self.router.link_down();
            release_held_keys().await;
            info!("[dongle] disconnected");
            // Fork patch: tell the binary how it ended.
            if let Either4::Fourth(()) = ended {
                conn.disconnect();
                let _ = with_timeout(Duration::from_millis(500), self.watch_connection(&conn)).await;
                crate::boot::reboot_keyboard();
            }
            let reason = match ended {
                Either4::Second(reason) => Some(reason),
                // The client task notices a lost link too, and may be first.
                _ => with_timeout(Duration::from_millis(100), self.watch_connection(&conn))
                    .await
                    .ok(),
            };
            link::lost(reason == Some(Status::REMOTE_USER_TERMINATED_CONN));
        }
        conn.disconnect();
    }

    /// Keep draining connection events for the connection's whole life: a full
    /// queue drops new events, including the disconnect this returns on.
    async fn watch_connection(&self, conn: &Connection<'_, DefaultPacketPool>) -> Status {
        loop {
            match conn.next().await {
                ConnectionEvent::Disconnected { reason } => return reason,
                // Regular parameters would end the 1 ms interval.
                #[cfg(feature = "llpm")]
                ConnectionEvent::RequestConnectionParams(req) if llpm::is_llpm(conn) => {
                    let _ = req.reject(self.stack).await;
                }
                ConnectionEvent::RequestConnectionParams(req) => self.accept_conn_params(req).await,
                _ => {}
            }
        }
    }

    async fn accept_conn_params(&self, req: ConnectionParamsRequest) {
        if let Err(e) = req.accept(None, self.stack).await {
            debug!("[dongle] conn param accept error: {:?}", e);
        }
    }

    /// Pair (a new keyboard) or encrypt (the bonded one), then wait for the link
    /// to report it is secure.
    async fn secure_connection(&mut self, conn: &Connection<'_, DefaultPacketPool>, peer: Peer) -> bool {
        // Both sides must be bondable, or neither side gets the bond data and the
        // keyboard would re-pair on every reconnect. Must come before `request_security`.
        if let Err(e) = conn.set_bondable(true) {
            warn!("[dongle] set_bondable error: {:?}", e);
            return false;
        }
        if let Err(e) = conn.request_security() {
            warn!("[dongle] request_security error: {:?}", e);
            return false;
        }
        loop {
            match with_timeout(Duration::from_secs(30), conn.next()).await {
                // Save the new bond — also when the bonded keyboard cleared its side
                // and re-paired, otherwise we keep an old key nothing accepts anymore.
                Ok(ConnectionEvent::PairingComplete { bond: Some(bond), .. }) => {
                    self.profiles
                        .add_profile_info(ProfileInfo {
                            slot_num: current_profile(),
                            removed: false,
                            info: bond,
                            cccd_table: heapless::Vec::new(),
                        })
                        .await;
                    self.pairing_due = 0;
                    return true;
                }
                Ok(ConnectionEvent::Encrypted { .. } | ConnectionEvent::PairingComplete { .. }) => {
                    self.pairing_due = 0;
                    return true;
                }
                Ok(ConnectionEvent::PairingFailed(e)) => {
                    warn!("[dongle] pairing failed: {:?}", e);
                    if peer == Peer::Bonded {
                        self.profiles.clear_bond(current_profile()).await;
                        self.pairing_due = PAIRING_TRIES;
                    }
                    return false;
                }
                // A keyboard that cleared its side rejects our key at the link layer,
                // so the rejection arrives here, not as `PairingFailed`. The stored
                // key is dead either way: drop it, and the next loop opens a pairing window.
                Ok(ConnectionEvent::Disconnected { reason }) => {
                    if peer == Peer::Bonded && reason == Status::AUTHENTICATION_FAILURE {
                        warn!("[dongle] bonded keyboard refused our key, dropping the bond");
                        self.profiles.clear_bond(current_profile()).await;
                        self.pairing_due = PAIRING_TRIES;
                    }
                    return false;
                }
                Err(_) => return false,
                // Securing is the only event reader until it returns, so answer these here.
                Ok(ConnectionEvent::RequestConnectionParams(req)) => self.accept_conn_params(req).await,
                Ok(_) => {}
            }
        }
    }

    /// Discover and subscribe, then relay. `None` means setup failed, which
    /// ends the connection.
    async fn discover_and_relay(
        &self,
        #[cfg(any(not(feature = "vial"), feature = "llpm"))] conn: &Connection<'_, DefaultPacketPool>,
        client: &Client<'_, C>,
    ) -> Option<()> {
        let chars = KeyboardCharacteristics::discover(client).await?;
        chars.subscribe(client).await?;
        // One catch-all listener for every subscription — one queue, routed by handle.
        let mut listener = client.listen_all().ok()?;

        self.router.link_up();
        info!("[dongle] relaying");
        let relay = self.relay(
            #[cfg(not(feature = "vial"))]
            conn,
            client,
            &mut listener,
            &chars,
        );
        #[cfg(feature = "llpm")]
        let switch_link = async {
            if chars.llpm {
                llpm::switch_link(self.stack, conn).await;
            }
        };
        #[cfg(not(feature = "llpm"))]
        let switch_link = core::future::ready(());
        let prepare_link = async {
            link::connected(self.read_name(client).await);
            switch_link.await;
        };
        join(relay, prepare_link).await;
        Some(())
    }

    /// Fork patch: what the keyboard calls itself.
    async fn read_name(&self, client: &Client<'_, C>) -> link::KeyboardName {
        let read = async |service: u16, characteristic: u16| {
            let mut value = [0u8; link::MAX_LEN];
            let services = client.services_by_uuid(&Uuid::new_short(service)).await.ok()?;
            let len = client
                .read_characteristic_by_uuid(services.first()?, &Uuid::new_short(characteristic), &mut value)
                .await
                .ok()?;
            Some(link::text(&value[..len.min(value.len())]))
        };
        link::KeyboardName {
            // Generic Access: Device Name, and Device Information: Manufacturer Name
            product: read(0x1800, 0x2A00).await.unwrap_or_default(),
            manufacturer: read(0x180A, 0x2A29).await.unwrap_or_default(),
        }
    }

    /// Relay both directions until this future is dropped. `NOTIF_MTU` is
    /// trouble's notification buffer size, taken from the listener type;
    /// writing the number out here would tie RMK to one trouble build.
    async fn relay<const NOTIF_MTU: usize>(
        &self,
        #[cfg(not(feature = "vial"))] conn: &Connection<'_, DefaultPacketPool>,
        client: &Client<'_, C>,
        listener: &mut NotificationListener<'_, NOTIF_MTU>,
        chars: &KeyboardCharacteristics,
    ) {
        // Largest single write to the Rynk characteristic: ATT MTU minus the
        // 3-byte write header. Vial reports are 32 bytes and are sent whole.
        #[cfg(not(feature = "vial"))]
        let chunk_size = RYNK_BLE_CHUNK_SIZE
            .min((conn.att_mtu() as usize).saturating_sub(3))
            .max(1);

        let keyboard_to_host = async {
            loop {
                let notification = listener.next().await;
                let (handle, data) = (notification.handle(), notification.as_ref());
                // The config stream is the only one not parsed; it goes straight to the host.
                if handle == chars.config_input.handle {
                    // A full pipe usually means the host is a moment behind, so wait 20ms at most.
                    #[cfg(not(feature = "vial"))]
                    if with_timeout(Duration::from_millis(20), self.router.to_host.write_all(data))
                        .await
                        .is_err()
                    {
                        // Send a frame delimiter so the host drops the cut-off frame and resyncs.
                        let _ = self.router.to_host.try_write(&[0]);
                        warn!("[dongle] host config stream overflow, dropping bytes");
                    }
                    // Each report stands alone: dropping one loses that reply, nothing else.
                    #[cfg(feature = "vial")]
                    match VialReport::try_from(data) {
                        Ok(report) => {
                            if self.router.to_host.try_send(report).is_err() {
                                warn!("[dongle] host reply queue full, dropping a reply");
                            }
                        }
                        Err(_) => warn!("[dongle] non-report-size vial notify dropped"),
                    }
                } else if chars.event.as_ref().is_some_and(|ch| ch.handle == handle) {
                    // One notification is one whole event, so there is nothing to reassemble.
                    match postcard::from_bytes::<DongleEvent>(data) {
                        Ok(event) => publish_event(event),
                        Err(_) => warn!("[dongle] undecodable event notify dropped"),
                    }
                } else if let Some(report) = chars.report(handle, data) {
                    send_hid_report(report).await;
                }
            }
        };

        // Fork patch: starts with the current state, as the host reports only changes.
        let led_to_keyboard = async {
            let mut led_events = LedIndicatorEvent::subscriber();
            let mut leds = current_led_indicator();
            loop {
                let _ = client
                    .write_characteristic_without_response(&chars.keyboard_output, &[leds.into_bits()])
                    .await;
                leds = led_events.next_event().await.0;
            }
        };

        // Fork patch: the keyboard only sees the dongle, so tell it when the computer sleeps, the
        // way a Bluetooth host does: HID Control Point, 0 = suspend, 1 = exit suspend.
        let host_state_to_keyboard = async {
            let mut changes = ConnectionStatusChangeEvent::subscriber();
            let mut reported = true;
            loop {
                let usb = current_usb_state();
                let awake = usb == UsbState::Configured;
                // A dongle that appears on USB together with its keyboard isn't ready yet. That is
                // no reason to put the keyboard's lights out for a moment.
                if !awake
                    && reported
                    && usb != UsbState::Suspended
                    && with_timeout(Duration::from_secs(3), changes.next_event()).await.is_ok()
                {
                    continue;
                }
                if awake != reported
                    && client
                        .write_characteristic_without_response(&chars.hid_control_point, &[awake as u8])
                        .await
                        .is_ok()
                {
                    reported = awake;
                }
                changes.next_event().await;
            }
        };

        // One characteristic write per loop turn: Rynk reads one write's worth of
        // bytes (the read does the chunking); Vial takes one unsplittable report.
        #[cfg(not(feature = "vial"))]
        let mut request = [0u8; RYNK_BLE_CHUNK_SIZE];
        let request_to_keyboard = async {
            loop {
                #[cfg(not(feature = "vial"))]
                {
                    let n = self.router.to_keyboard.read(&mut request[..chunk_size]).await;
                    let _ = client
                        .write_characteristic_without_response(&chars.config_output, &request[..n])
                        .await;
                }
                #[cfg(feature = "vial")]
                {
                    let report = self.router.to_keyboard.receive().await;
                    let _ = client
                        .write_characteristic_without_response(&chars.config_output, &report)
                        .await;
                }
            }
        };

        // Independent loops, not one combined one: an LED update must not
        // wait behind a config write, or the other way around.
        select4(
            keyboard_to_host,
            led_to_keyboard,
            host_state_to_keyboard,
            request_to_keyboard,
        )
        .await;
    }
}

/// The characteristics the relay needs on the keyboard.
struct KeyboardCharacteristics {
    hid_control_point: Characteristic<[u8]>,
    keyboard_input: Characteristic<[u8]>,
    keyboard_output: Characteristic<[u8]>,
    mouse: Characteristic<[u8]>,
    media: Characteristic<[u8]>,
    system: Characteristic<[u8]>,
    /// The host-protocol pair: from rynk's custom service, or the two 32-byte
    /// report characteristics of vial's own HID service.
    config_input: Characteristic<[u8]>,
    config_output: Characteristic<[u8]>,
    /// `None` on a keyboard whose firmware has no event service; the relay
    /// works without it, there is just nothing to publish.
    event: Option<Characteristic<[u8]>>,
    /// The keyboard accepts a 1 ms interval.
    #[cfg(feature = "llpm")]
    llpm: bool,
}

impl KeyboardCharacteristics {
    /// Discover the HID and host-protocol services. Report characteristics all
    /// share UUID 0x2A4D, but both ends are RMK, so the declaration order below
    /// is fixed and identifies them.
    async fn discover<C: Controller>(client: &Client<'_, C>) -> Option<Self> {
        let mut hid_services = client
            .services_by_uuid(&Uuid::new_short(0x1812))
            .await
            .ok()?
            .into_iter();
        let hid = hid_services.next()?;
        let report_uuid = Uuid::new_short(0x2A4D);
        // The 9 must fit every characteristic `HidService` declares, or discovery fails.
        let mut characteristics = client.characteristics::<9>(&hid).await.ok()?.into_iter();
        let hid_control_point = characteristics.find(|c| c.uuid == Uuid::new_short(0x2A4C))?;
        let mut reports = characteristics.filter(|c| c.uuid == report_uuid);
        let keyboard_input = reports.next()?;
        let keyboard_output = reports.next()?;
        let mouse = reports.next()?;
        let media = reports.next()?;
        let system = reports.next()?;

        #[cfg(not(feature = "vial"))]
        let (config_input, config_output) = {
            let rynk = client
                .services_by_uuid(&RYNK_SERVICE_UUID.into())
                .await
                .ok()?
                .into_iter()
                .next()?;
            (
                client
                    .characteristic_by_uuid::<[u8]>(&rynk, &RYNK_INPUT_CHAR_UUID.into())
                    .await
                    .ok()?,
                client
                    .characteristic_by_uuid::<[u8]>(&rynk, &RYNK_OUTPUT_CHAR_UUID.into())
                    .await
                    .ok()?,
            )
        };
        // Vial uses the second HID service: input (notify) first, then output (write).
        #[cfg(feature = "vial")]
        let (config_input, config_output) = {
            let vial = hid_services.next()?;
            let mut reports = client
                .characteristics::<9>(&vial)
                .await
                .ok()?
                .into_iter()
                .filter(|c| c.uuid == report_uuid);
            (reports.next()?, reports.next()?)
        };

        let mut event = None;
        #[cfg(feature = "llpm")]
        let mut llpm = false;
        if let Ok(services) = client.services_by_uuid(&DONGLE_EVENT_SERVICE_UUID.into()).await
            && let Some(service) = services.into_iter().next()
        {
            event = client
                .characteristic_by_uuid::<[u8]>(&service, &DONGLE_EVENT_CHAR_UUID.into())
                .await
                .ok();
            #[cfg(feature = "llpm")]
            {
                let mut value = [0];
                let read = client
                    .read_characteristic_by_uuid(&service, &llpm::LLPM_CHAR_UUID.into(), &mut value)
                    .await;
                llpm = read.is_ok() && value == [1];
            }
        }

        Some(Self {
            hid_control_point,
            keyboard_input,
            keyboard_output,
            mouse,
            media,
            system,
            config_input,
            config_output,
            event,
            #[cfg(feature = "llpm")]
            llpm,
        })
    }

    /// Subscribe to everything the keyboard notifies on by writing each CCCD once.
    async fn subscribe<C: Controller>(&self, client: &Client<'_, C>) -> Option<()> {
        for ch in [
            &self.keyboard_input,
            &self.mouse,
            &self.media,
            &self.system,
            &self.config_input,
        ]
        .into_iter()
        .chain(self.event.as_ref())
        {
            if let Some(cccd) = ch.cccd_handle {
                client.write_handle(cccd, &[0x01, 0x00]).await.ok()?;
            }
        }
        Some(())
    }

    /// The HID report a notification carries, or `None`. BLE report bytes match
    /// the USB layout, so the handle alone tells the report type.
    fn report(&self, handle: u16, data: &[u8]) -> Option<Report> {
        if handle == self.keyboard_input.handle && data.len() >= 8 {
            Some(Report::KeyboardReport(KeyboardReport {
                modifier: data[0],
                reserved: 0,
                leds: 0,
                keycodes: data[2..8].try_into().unwrap(),
            }))
        } else if handle == self.mouse.handle && data.len() >= 5 {
            Some(Report::MouseReport(MouseReport {
                buttons: data[0],
                x: data[1] as i8,
                y: data[2] as i8,
                wheel: data[3] as i8,
                pan: data[4] as i8,
            }))
        } else if handle == self.media.handle && data.len() >= 2 {
            Some(Report::MediaKeyboardReport(MediaKeyboardReport {
                usage_id: u16::from_le_bytes([data[0], data[1]]),
            }))
        } else if handle == self.system.handle && !data.is_empty() {
            Some(Report::SystemControlReport(SystemControlReport { usage_id: data[0] }))
        } else {
            None
        }
    }
}

/// Release whatever the keyboard was holding when the link dropped, so nothing
/// stays stuck down on the host.
async fn release_held_keys() {
    for report in [
        Report::KeyboardReport(KeyboardReport::default()),
        Report::MouseReport(MouseReport {
            buttons: 0,
            x: 0,
            y: 0,
            wheel: 0,
            pan: 0,
        }),
        Report::MediaKeyboardReport(MediaKeyboardReport { usage_id: 0 }),
        Report::SystemControlReport(SystemControlReport { usage_id: 0 }),
    ] {
        send_hid_report(report).await;
    }
}

#[cfg(test)]
mod tests {
    use bt_hci::FromHciBytes;
    use bt_hci::param::LeAdvReports;

    use super::*;
    use crate::test_support::test_block_on as block_on;

    const BONDED: [u8; 6] = [1, 2, 3, 4, 5, 6];
    const BONDED_TOO: [u8; 6] = [6, 5, 4, 3, 2, 1];
    const OTHER: [u8; 6] = [7, 8, 9, 10, 11, 12];

    const ADV_IND: u8 = 0;
    const ADV_DIRECT_IND: u8 = 1;

    /// Flags + manufacturer-specific data naming a dongle-seeking advertisement (see `Adv::build`).
    const SEEKING_DATA: &[u8] = &[0x02, 0x01, 0x04, 0x04, 0xFF, 0x53, 0x52, 0x01];
    /// A host advertisement carries no RMK payload; flags alone stand in for it.
    const HOST_DATA: &[u8] = &[0x02, 0x01, 0x06];

    /// One legacy advertising report as the controller lays it out:
    /// count, kind, address kind, address, data length, data, rssi.
    fn report(handler: &ScanHandler, event_kind: u8, addr: [u8; 6], data: &[u8]) {
        let mut bytes: heapless::Vec<u8, 64> = heapless::Vec::new();
        bytes.extend_from_slice(&[1, event_kind, 1]).unwrap();
        bytes.extend_from_slice(&addr).unwrap();
        bytes.push(data.len() as u8).unwrap();
        bytes.extend_from_slice(data).unwrap();
        bytes.push(0xC0).unwrap(); // rssi
        let (reports, _) = LeAdvReports::from_hci_bytes(&bytes).unwrap();
        handler.on_adv_reports(reports.iter());
    }

    /// Two bonded keyboards, in slots 0 and 5.
    fn bonded_handler() -> ScanHandler {
        let handler = ScanHandler::new();
        let mut addrs = [None; DONGLE_KEYBOARDS];
        addrs[0] = Some(BdAddr::new(BONDED));
        addrs[5] = Some(BdAddr::new(BONDED_TOO));
        handler.bonded_addrs.lock(|a| a.set(addrs));
        handler
    }

    #[test]
    fn a_host_advertisement_never_triggers_a_connect() {
        let handler = bonded_handler();
        report(&handler, ADV_IND, BONDED, HOST_DATA);
        assert!(!handler.bonded_asked.signaled());
    }

    #[test]
    fn a_directed_advertisement_names_the_keyboard_to_connect() {
        let handler = bonded_handler();
        report(&handler, ADV_DIRECT_IND, BONDED, &[]);
        assert_eq!(handler.bonded_asked.try_take(), Some(0));
        report(&handler, ADV_DIRECT_IND, BONDED_TOO, &[]);
        assert_eq!(handler.bonded_asked.try_take(), Some(5));
    }

    #[test]
    fn a_bonded_keyboard_seeking_again_triggers_the_connect() {
        let handler = bonded_handler();
        report(&handler, ADV_IND, BONDED_TOO, SEEKING_DATA);
        assert!(handler.seeking_keyboard.signaled());
        assert_eq!(handler.bonded_asked.try_take(), Some(5));
    }

    #[test]
    fn another_keyboard_is_a_pairing_candidate_and_nothing_more() {
        let handler = bonded_handler();
        report(&handler, ADV_IND, OTHER, SEEKING_DATA);
        report(&handler, ADV_DIRECT_IND, OTHER, &[]);
        assert!(handler.seeking_keyboard.signaled());
        assert!(!handler.bonded_asked.signaled());
    }

    #[test]
    fn a_new_keyboard_gets_a_free_slot_and_never_the_one_used_last() {
        let addr = |n: u8| Address::random([n; 6]);
        let mut bonded = [None; DONGLE_KEYBOARDS];
        assert_eq!(slot_for_new(&bonded, addr(1).addr, 0), 0);
        bonded[0] = Some(addr(1));
        bonded[2] = Some(addr(3));
        assert_eq!(slot_for_new(&bonded, addr(4).addr, 0), 1);
        // Pairing again after clearing its side of the bond
        assert_eq!(slot_for_new(&bonded, addr(3).addr, 0), 2);

        let full = core::array::from_fn(|n| Some(addr(n as u8 + 1)));
        assert_eq!(slot_for_new(&full, addr(5).addr, 0), 4);
        assert_eq!(slot_for_new(&full, addr(99).addr, 3), 4);
        assert_eq!(slot_for_new(&full, addr(99).addr, DONGLE_KEYBOARDS as u8 - 1), 0);
    }

    /// What a pairing window of 30s picks, and when, if these advertisements
    /// arrive in it: milliseconds, kind, address, data.
    fn window(reports: &[(u64, u8, [u8; 6], &[u8])]) -> (Option<[u8; 6]>, u64) {
        let handler = bonded_handler();
        let picked = block_on(select(handler.pick_seeker(Instant::from_secs(30)), async {
            for &(at, kind, addr, data) in reports {
                Timer::at(Instant::from_millis(at)).await;
                report(&handler, kind, addr, data);
            }
            core::future::pending::<()>().await
        }));
        let Either::First(picked) = picked else { unreachable!() };
        (picked.map(|(_, addr)| addr.into_inner()), Instant::now().as_millis())
    }

    #[test]
    fn a_window_without_a_seeker_lets_a_bonded_keyboard_reconnect() {
        assert_eq!(window(&[]), (None, 30_000));
        // Its host advertising is no reason to hurry, asking for the dongle is.
        assert_eq!(window(&[(100, ADV_IND, BONDED, HOST_DATA)]), (None, 30_000));
        let asks = [
            (1_000, ADV_DIRECT_IND, BONDED, &[][..]),
            (1_200, ADV_DIRECT_IND, BONDED_TOO, &[]),
        ];
        assert_eq!(window(&asks), (None, 1_300));
    }

    #[test]
    fn a_seeker_beats_a_bonded_keyboard_that_reconnects() {
        let asks = (1_000, ADV_DIRECT_IND, BONDED, &[][..]);
        assert_eq!(
            window(&[asks, (1_250, ADV_IND, OTHER, SEEKING_DATA)]),
            (Some(OTHER), 3_250)
        );
        assert_eq!(
            window(&[(900, ADV_IND, OTHER, SEEKING_DATA), asks]),
            (Some(OTHER), 2_900)
        );
        // Too late: the bonded one has the dongle by then.
        assert_eq!(window(&[asks, (1_350, ADV_IND, OTHER, SEEKING_DATA)]), (None, 1_300));
    }
}
