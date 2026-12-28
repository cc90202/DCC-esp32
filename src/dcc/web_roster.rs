//! Snapshot for the icon editor. The HTTP task never waits on the scheduler.
use core::{cell::RefCell, fmt::Write};
use critical_section::Mutex;
use heapless::{String, Vec};

use crate::{dcc::DecoderUid, system_status::LocoInfo};

type Roster = Vec<(DecoderUid, LocoInfo), 16>;
static LOCOS: Mutex<RefCell<Roster>> = Mutex::new(RefCell::new(Vec::new()));

pub(crate) fn clear() {
    critical_section::with(|cs| LOCOS.borrow_ref_mut(cs).clear());
}

pub(crate) fn register(uid: DecoderUid, address: u16) -> bool {
    critical_section::with(|cs| {
        let mut locos = LOCOS.borrow_ref_mut(cs);
        if locos
            .iter()
            .any(|(old, item)| *old == uid && item.address == address)
        {
            return true;
        }
        locos.retain(|(old, info)| *old != uid && info.address != address);
        locos
            .push((
                uid,
                LocoInfo {
                    address,
                    ..Default::default()
                },
            ))
            .is_ok()
    })
}

pub(crate) fn observed(uid: DecoderUid, info: LocoInfo) {
    critical_section::with(|cs| {
        let mut locos = LOCOS.borrow_ref_mut(cs);
        if let Some((_, stored)) = locos
            .iter_mut()
            .find(|(old, item)| *old == uid && item.address == info.address)
        {
            *stored = info;
        }
    });
}

/// Compact JSON rows: stable UID, address, raw name bytes, function/code pairs.
/// All decoder-provided bytes are hex encoded. Format outside the critical section.
pub(crate) fn snapshot() -> Result<String<1536>, core::fmt::Error> {
    let locos = critical_section::with(|cs| LOCOS.borrow_ref(cs).clone());
    let mut json = String::new();
    json.write_char('[')?;
    for (i, (uid, info)) in locos.iter().enumerate() {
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
        json.write_str("\"]")?;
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
            );
        }
        let full = snapshot().unwrap();
        assert_eq!(full.matches("ffffffffffffffff").count(), 16);
        let uid = DecoderUid {
            manufacturer_id: 0xfff,
            decoder_id: 1,
        };
        register(uid, 200);
        assert!(snapshot().unwrap().contains("\"0fff00000001\",200"));
        clear();
        observed(
            uid,
            LocoInfo {
                address: 200,
                ..Default::default()
            },
        );
        assert_eq!(snapshot().unwrap().as_str(), "[]");
    }
}
