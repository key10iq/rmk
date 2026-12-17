//! Fork patch: hook for the VIA `CustomSetValue` / `CustomGetValue` /
//! `CustomSave` commands (0x07..0x09, the "lighting" commands Vial uses for
//! `qmk_rgblight`). Upstream RMK 0.9 ignores them; the firmware registers a
//! handler with [`set_via_custom_handler`] instead.

use core::sync::atomic::{AtomicPtr, Ordering};

/// Called with the raw request (`output_data`, command id at `[0]`) and the
/// response buffer (`input_data`), which is pre-filled with the request.
/// Runs inside the VIA report handler, so it must not block.
pub type ViaCustomHandler = fn(request: &[u8; 32], response: &mut [u8; 32]);

static HANDLER: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());

/// Register the handler for VIA custom/lighting commands.
pub fn set_via_custom_handler(handler: ViaCustomHandler) {
    HANDLER.store(handler as *mut (), Ordering::Release);
}

/// Returns `false` when no handler is registered.
pub(crate) fn dispatch(request: &[u8; 32], response: &mut [u8; 32]) -> bool {
    let ptr = HANDLER.load(Ordering::Acquire);
    if ptr.is_null() {
        return false;
    }
    // SAFETY: the pointer was produced from a `ViaCustomHandler` in `set_via_custom_handler`.
    let handler: ViaCustomHandler = unsafe { core::mem::transmute(ptr) };
    handler(request, response);
    true
}
