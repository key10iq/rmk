//! Fork patch: which keyboard is connected to the dongle, for its binary.
//!
//! With that, a dongle can appear on USB under the keyboard's name, and only while there is one. A
//! computer reads the name when the device appears, so another keyboard takes a [`restart`].

use embassy_sync::signal::Signal;

use crate::RawMutex;

/// Longest name read from a keyboard, in bytes
pub const MAX_LEN: usize = 24;

/// What a keyboard calls itself, as in its `DeviceConfig`. Empty where it doesn't tell.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct KeyboardName {
    pub manufacturer: heapless::String<MAX_LEN>,
    pub product: heapless::String<MAX_LEN>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkEvent {
    Connected(KeyboardName),
    /// `left`: the keyboard hung up, for example because it was switched to USB. Otherwise it went
    /// silent and may well be back in a moment.
    Lost {
        left: bool,
    },
}

/// Only the latest one counts.
static EVENT: Signal<RawMutex, LinkEvent> = Signal::new();
static RESTART: Signal<RawMutex, ()> = Signal::new();

/// Waits for a keyboard to connect or to go. Has a single reader, which may miss events that a later
/// one has overtaken.
pub async fn link_event() -> LinkEvent {
    EVENT.wait().await
}

/// Say goodbye to the keyboard and restart. It reconnects at once then, instead of waiting for the
/// link to time out. Does nothing without a keyboard.
pub fn restart() {
    RESTART.signal(());
}

pub(super) fn connected(name: KeyboardName) {
    // One asked for during an earlier connection is out of date.
    RESTART.reset();
    EVENT.signal(LinkEvent::Connected(name));
}

pub(super) fn lost(left: bool) {
    EVENT.signal(LinkEvent::Lost { left });
}

pub(super) async fn restart_requested() {
    RESTART.wait().await
}

/// The text a characteristic holds, up to the first character that doesn't fit or isn't UTF-8.
pub(super) fn text(bytes: &[u8]) -> heapless::String<MAX_LEN> {
    let valid = match core::str::from_utf8(bytes) {
        Ok(text) => text,
        Err(e) => core::str::from_utf8(&bytes[..e.valid_up_to()]).unwrap_or_default(),
    };
    let mut text = heapless::String::new();
    for c in valid.chars().take_while(|&c| c != '\0') {
        if text.push(c).is_err() {
            break;
        }
    }
    text
}

#[cfg(test)]
mod tests {
    use super::text;

    #[test]
    fn names_are_cut_between_characters() {
        assert_eq!(text(b"Ergonaut One").as_str(), "Ergonaut One");
        assert_eq!(text(b"Felice\0\0").as_str(), "Felice");
        assert_eq!(text(b"Zan40\xff\xff").as_str(), "Zan40");
        assert_eq!(text(&[b'a'; 40]).as_str(), "aaaaaaaaaaaaaaaaaaaaaaaa");
        // The two bytes of the last letter don't fit any more
        assert_eq!(
            text("aaaaaaaaaaaaaaaaaaaaaaa\u{444}".as_bytes()).as_str(),
            "aaaaaaaaaaaaaaaaaaaaaaa"
        );
    }
}
