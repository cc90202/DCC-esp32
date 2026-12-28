//! Single-flight request to check a decoder's icon-block write support.
use embassy_time::Instant;

use super::DecoderUid;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Request {
    pub id: u32,
    pub uid: DecoderUid,
    pub deadline: Instant,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Result {
    Ready,
    Busy,
    Unavailable,
    Unreadable,
    Rejected,
    Unconfirmed,
}

pub(crate) fn parse_uid(bytes: [u8; 12]) -> Option<DecoderUid> {
    if !bytes.iter().all(u8::is_ascii_hexdigit) {
        return None;
    }
    let text = core::str::from_utf8(&bytes).ok()?;
    let (manufacturer, decoder) = text.split_at(4);
    let manufacturer_id = u16::from_str_radix(manufacturer, 16).ok()?;
    let decoder_id = u32::from_str_radix(decoder, 16).ok()?;
    if manufacturer_id > 0xfff || (manufacturer_id == 0xfff && decoder_id == u32::MAX) {
        return None;
    }
    Some(DecoderUid {
        manufacturer_id,
        decoder_id,
    })
}

#[cfg(target_arch = "riscv32")]
mod transport {
    use core::sync::atomic::{AtomicU32, Ordering};
    use embassy_sync::{
        blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex, signal::Signal,
    };
    use embassy_time::{Duration, Instant, with_timeout};

    use super::{Request, Result};
    use crate::dcc::DecoderUid;

    static LOCK: Mutex<CriticalSectionRawMutex, ()> = Mutex::new(());
    static NEXT_ID: AtomicU32 = AtomicU32::new(0);
    static REQUEST: Signal<CriticalSectionRawMutex, Request> = Signal::new();
    static RESPONSE: Signal<CriticalSectionRawMutex, (u32, Result)> = Signal::new();

    pub(crate) fn take_request() -> Option<Request> {
        REQUEST.try_take()
    }

    pub(crate) fn complete(id: u32, result: Result) {
        if NEXT_ID.load(Ordering::Relaxed).wrapping_sub(1) == id {
            RESPONSE.signal((id, result));
        }
    }

    pub(crate) async fn check(uid: DecoderUid) -> Result {
        let Ok(_lock) = LOCK.try_lock() else {
            return Result::Busy;
        };
        let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        REQUEST.signal(Request {
            id,
            uid,
            deadline: Instant::now() + Duration::from_secs(8),
        });
        with_timeout(Duration::from_secs(9), async {
            loop {
                let (response_id, result) = RESPONSE.wait().await;
                if response_id == id {
                    return result;
                }
            }
        })
        .await
        .unwrap_or(Result::Unconfirmed)
    }
}

#[cfg(target_arch = "riscv32")]
pub(crate) use transport::{check, complete, take_request};

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_a_specific_uid_is_accepted() {
        assert_eq!(
            parse_uid(*b"009100000007"),
            Some(DecoderUid {
                manufacturer_id: 145,
                decoder_id: 7
            })
        );
        for invalid in [
            *b"0fffffffffff",
            *b"ffff00000000",
            *b"00000000000g",
            *b"0000000000 1",
        ] {
            assert!(parse_uid(invalid).is_none());
        }
    }
}
