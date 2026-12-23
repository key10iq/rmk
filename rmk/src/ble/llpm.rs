//! Fork patch: a 1 ms dongle link (`llpm` feature), using Nordic's Low Latency Packet Mode instead
//! of the 7.5 ms that Bluetooth LE stops at.
//!
//! The controllers don't negotiate the mode, so RMK does:
//! 1. Both sides enable it before every connection, see [`enable`].
//! 2. The keyboard says so in [`LLPM_CHAR_UUID`].
//! 3. The dongle finishes discovery, then switches the link, see [`switch_link`].
//!
//! If a step fails, the link stays at 7.5 ms.

use core::sync::atomic::{AtomicBool, Ordering};

use bt_hci::cmd::le::LeReadLocalSupportedFeatures;
use bt_hci::controller::ControllerCmdSync;
use embassy_futures::select::select;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer, with_timeout};
use nrf_sdc::raw::{
    SDC_HCI_VS_PERIPHERAL_LATENCY_MODE_DISABLE as LATENCY_OFF, SDC_HCI_VS_PERIPHERAL_LATENCY_MODE_ENABLE as LATENCY_ON,
};
use nrf_sdc::vendor::{
    NordicConnUpdate, NordicConnUpdateParams, NordicLlpmModeSet, NordicPeripheralLatencyModeSet,
    NordicPeripheralLatencyModeSetParams,
};
use trouble_host::prelude::*;

/// Reads 1 while the keyboard accepts a 1 ms interval. One that doesn't would take the new
/// interval for 4.16 s and lose the link.
pub(crate) const LLPM_CHAR_UUID: u128 = 0x11ab8c66_c9a0_443d_990b_ed8dabf72a23;

const INTERVAL_US: u32 = 1_000;

/// Connection events an idle keyboard sleeps through: it listens every 30 ms. It wakes up early to
/// send, so only what the dongle sends has to wait. A Vial request needs three of these turns, and
/// one more for every lost packet. The desktop Vial gives up on an answer after 500 ms and then
/// takes the late one for the answer to its next request, so this can't be much longer.
const PERIPHERAL_LATENCY: u16 = 29;

/// How long the keyboard listens on every event after the dongle has sent something. Vial goes
/// back and forth, so it would crawl at [`PERIPHERAL_LATENCY`].
const LISTEN_FOR: Duration = Duration::from_secs(2);

/// Raised for every write from the peer, drained by [`keep_link`].
pub(crate) static PEER_WROTE: Signal<crate::RawMutex, ()> = Signal::new();

static ACTIVE: AtomicBool = AtomicBool::new(false);

/// Whether the dongle link runs at 1 ms. Stays set after a disconnect until the next connection
/// attempt.
pub fn is_active() -> bool {
    ACTIVE.load(Ordering::Relaxed)
}

/// The vendor commands used here, as one bound.
pub trait LlpmCmds:
    ControllerCmdSync<NordicLlpmModeSet>
    + ControllerCmdSync<NordicConnUpdate>
    + ControllerCmdSync<NordicPeripheralLatencyModeSet>
{
}

impl<C> LlpmCmds for C where
    C: ControllerCmdSync<NordicLlpmModeSet>
        + ControllerCmdSync<NordicConnUpdate>
        + ControllerCmdSync<NordicPeripheralLatencyModeSet>
{
}

/// Enable the mode in the controller and return whether that worked. A controller reset disables
/// it, hence before every connection.
pub(crate) async fn enable<C: Controller + LlpmCmds, P: PacketPool>(stack: &Stack<'_, C, P>) -> bool {
    ACTIVE.store(false, Ordering::Relaxed);
    let result = stack.command(NordicLlpmModeSet::new(true)).await;
    if let Err(e) = &result {
        #[cfg(feature = "defmt")]
        let e = defmt::Debug2Format(e);
        error!("[llpm] the controller refused the mode: {:?}", e);
    }
    result.is_ok()
}

/// Whether the link runs at 1 ms. The controller reports that as 0x0D01 * 1.25 ms, and regular
/// intervals end at 4 s.
pub(crate) fn is_llpm<P: PacketPool>(conn: &Connection<'_, P>) -> bool {
    conn.params().conn_interval > Duration::from_secs(4)
}

async fn wait_llpm<P: PacketPool>(conn: &Connection<'_, P>) {
    while !is_llpm(conn) {
        Timer::after_millis(50).await;
    }
    ACTIVE.store(true, Ordering::Relaxed);
}

/// Dongle side: move the link to 1 ms.
pub(crate) async fn switch_link<C: Controller + LlpmCmds, P: PacketPool>(
    stack: &Stack<'_, C, P>,
    conn: &Connection<'_, P>,
) {
    // The controller refuses until the link runs on 2M PHY, which the keyboard asks for right
    // after connecting, and while another procedure is in progress.
    for _ in 0..20 {
        let update = NordicConnUpdate::new(NordicConnUpdateParams {
            handle: conn.handle(),
            interval_us: INTERVAL_US,
            latency: PERIPHERAL_LATENCY,
            supervision_timeout: bt_hci::param::Duration::from_secs(4),
        });
        match stack.command(update).await {
            Ok(()) => {
                if with_timeout(Duration::from_secs(1), wait_llpm(conn)).await.is_ok() {
                    info!("[llpm] switched to 1 ms");
                    return;
                }
            }
            Err(e) => {
                #[cfg(feature = "defmt")]
                let e = defmt::Debug2Format(&e);
                debug!("[llpm] switch refused, retrying: {:?}", e);
            }
        }
        Timer::after_millis(100).await;
    }
    warn!("[llpm] could not switch to 1 ms, staying at the regular interval");
}

/// Keyboard side: look after the dongle link for as long as it lasts. Takes the place of
/// [`super::set_conn_params`], whose requests would end the 1 ms interval.
pub(crate) async fn keep_link<
    C: Controller + LlpmCmds + ControllerCmdSync<LeReadLocalSupportedFeatures>,
    P: PacketPool,
>(
    stack: &Stack<'_, C, P>,
    conn: &GattConnection<'_, '_, P>,
) {
    // The switch comes within a second or two. A dongle without `llpm` never makes it and gets
    // the regular requests.
    let regular = async {
        Timer::after_secs(10).await;
        super::set_conn_params(stack, conn).await;
    };
    select(wait_llpm(conn.raw()), regular).await;
    info!("[llpm] the link runs at 1 ms");

    loop {
        PEER_WROTE.wait().await;
        set_latency_mode(stack, conn.raw(), LATENCY_OFF).await;
        while with_timeout(LISTEN_FOR, PEER_WROTE.wait()).await.is_ok() {}
        set_latency_mode(stack, conn.raw(), LATENCY_ON).await;
    }
}

async fn set_latency_mode<C: Controller + LlpmCmds, P: PacketPool>(
    stack: &Stack<'_, C, P>,
    conn: &Connection<'_, P>,
    mode: u32,
) {
    let params = NordicPeripheralLatencyModeSetParams {
        handle: conn.handle(),
        mode: mode as u8,
    };
    if let Err(e) = stack.command(NordicPeripheralLatencyModeSet::new(params)).await {
        #[cfg(feature = "defmt")]
        let e = defmt::Debug2Format(&e);
        warn!("[llpm] setting latency mode {} failed: {:?}", mode, e);
    }
}
