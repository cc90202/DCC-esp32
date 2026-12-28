//! Snapshot for the icon editor. The HTTP task never waits on the scheduler.
use core::{cell::RefCell, fmt::Write};
use critical_section::Mutex;
use heapless::{String, Vec};

use crate::{dcc::DecoderUid, system_status::LocoInfo};

#[derive(Clone)]
struct Registered {
    uid: DecoderUid,
    info: LocoInfo,
    icons_read: bool,
}

type Roster = Vec<Registered, 16>;
static LOCOS: Mutex<RefCell<Roster>> = Mutex::new(RefCell::new(Vec::new()));

pub(crate) fn clear() {
    critical_section::with(|cs| LOCOS.borrow_ref_mut(cs).clear());
}

/// A new announcement revokes the old registration before selection.
pub(crate) fn forget(uid: DecoderUid) {
    critical_section::with(|cs| LOCOS.borrow_ref_mut(cs).retain(|entry| entry.uid != uid));
}

pub(crate) fn register(uid: DecoderUid, address: u16) -> bool {
    critical_section::with(|cs| {
        let mut locos = LOCOS.borrow_ref_mut(cs);
        locos.retain(|entry| entry.uid != uid && entry.info.address != address);
        locos
            .push(Registered {
                uid,
                info: LocoInfo {
                    address,
                    ..Default::default()
                },
                icons_read: false,
            })
            .is_ok()
    })
}

pub(crate) fn observed(uid: DecoderUid, info: LocoInfo, icons_read: bool) {
    critical_section::with(|cs| {
        let mut locos = LOCOS.borrow_ref_mut(cs);
        if let Some(stored) = locos
            .iter_mut()
            .find(|entry| entry.uid == uid && entry.info.address == info.address)
        {
            stored.info = info;
            stored.icons_read = icons_read;
        }
    });
}

/// Compact JSON rows: UID, address, name bytes, function/code pairs, valid icon read.
/// All decoder-provided bytes are hex encoded. Format outside the critical section.
pub(crate) fn snapshot() -> Result<String<1536>, core::fmt::Error> {
    let locos = critical_section::with(|cs| LOCOS.borrow_ref(cs).clone());
    let mut json = String::new();
    json.write_char('[')?;
    for (
        i,
        Registered {
            uid,
            info,
            icons_read,
        },
    ) in locos.iter().enumerate()
    {
        if i != 0 {
            json.write_char(',')?;
        }
        write!(
            json,
            "[\"{:04x}{:08x}\",{},\"",
            uid.manufacturer_id, uid.decoder_id, info.address
        )?;
        for byte in info.name {
            write!(json, "{byte:02x}")?;
        }
        json.write_str("\",\"")?;
        for (function, code) in info.icons.iter().flatten() {
            write!(json, "{function:02x}{code:02x}")?;
        }
        write!(json, "\",{icons_read}]")?;
    }
    json.write_char(']')?;
    Ok(json)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_roster_fits_and_only_current_registrations_receive_metadata() {
        clear();
        for address in 1..=16 {
            register(
                DecoderUid {
                    manufacturer_id: 0xfff,
                    decoder_id: u32::from(address),
                },
                address,
            );
            observed(
                DecoderUid {
                    manufacturer_id: 0xfff,
                    decoder_id: u32::from(address),
                },
                LocoInfo {
                    address,
                    name: [0xff; 8],
                    icons: [Some((68, 206)); 8],
                },
                true,
            );
        }
        let full = snapshot().unwrap();
        assert_eq!(full.matches("ffffffffffffffff").count(), 16);
        assert_eq!(full.matches(",true]").count(), 16);
        let uid = DecoderUid {
            manufacturer_id: 0xfff,
            decoder_id: 1,
        };
        // Reconfirmation invalidates the previous icon read.
        assert!(register(uid, 1));
        assert_eq!(snapshot().unwrap().matches(",false]").count(), 1);
        assert!(register(uid, 200));
        assert!(snapshot().unwrap().contains("\"0fff00000001\",200"));
        forget(uid);
        assert!(!snapshot().unwrap().contains("0fff00000001"));
        clear();
        observed(
            uid,
            LocoInfo {
                address: 200,
                ..Default::default()
            },
            true,
        );
        assert_eq!(snapshot().unwrap().as_str(), "[]");
    }
}
