//! One outstanding SELECT at a time. A cutout may straddle two CRC blocks.
use super::{DccPacket, DecoderUid, LogonCommand};
use crate::system_status::LocoInfo;
use dcc_protocol::logon::crc8_seeded;
use heapless::Vec;

pub(super) const SPACES: u8 = (1 << 2) | (1 << 4);

#[derive(Default)]
struct Stream {
    payload: Vec<u8, 256>,
    remaining: Option<u8>,
    last: bool,
    crc: u8,
}

impl Stream {
    // A block with 31 payload bytes always has a successor, even if empty.
    fn push(&mut self, space: u8, cutout: [u8; 6]) -> Result<bool, ()> {
        for (i, &byte) in cutout.iter().enumerate() {
            if self.byte(space, byte)? {
                return if cutout[i + 1..].iter().all(|&b| b == 0) {
                    Ok(true)
                } else {
                    Err(())
                };
            }
        }
        Ok(false)
    }

    fn byte(&mut self, space: u8, byte: u8) -> Result<bool, ()> {
        match self.remaining {
            None => {
                let continuation = if self.payload.is_empty() { 0 } else { 0x20 };
                if byte & 0xe0 != continuation {
                    return Err(());
                }
                self.remaining = Some(byte & 31);
                self.last = byte & 31 != 31;
                self.crc = crc8_seeded(space, &[byte]);
            }
            Some(0) => {
                if self.crc != byte {
                    return Err(());
                }
                self.remaining = None;
                return Ok(self.last);
            }
            Some(left) => {
                self.payload.push(byte).map_err(|_| ())?;
                self.crc = crc8_seeded(self.crc, &[byte]);
                self.remaining = Some(left - 1);
            }
        }
        Ok(false)
    }
}

fn decode_icons(mut data: &[u8]) -> Option<[Option<(u8, u8)>; 8]> {
    let mut result = [None; 8];
    let mut count = 0;
    while let [function, low, rest @ ..] = data {
        data = rest;
        let mut code = u16::from(low & 127);
        if low & 128 != 0 {
            let (&high, rest) = data.split_first()?;
            if high == 0 || high >= 128 {
                return None;
            }
            code |= u16::from(high) << 7;
            data = rest;
        }
        if count < result.len()
            && matches!(code,1..=127|192..=206)
            && !result.iter().flatten().any(|&(f, _)| f == *function)
        {
            result[count] = Some((*function, u8::try_from(code).ok()?));
            count += 1;
        }
    }
    data.is_empty().then_some(result)
}

#[derive(Clone, Copy)]
enum Phase {
    Select,
    Start,
    Continue,
}

/// Result of a completed metadata read. A valid empty icon block is different
/// from a missing, unsupported or corrupt block.
pub(super) struct ReadResult {
    pub(super) info: LocoInfo,
    pub(super) icons_read: bool,
    pub(super) icon_size: u16,
}

pub(super) struct Reader {
    pub(super) index: usize,
    space: u8,
    icons_pending: bool,
    phase: Phase,
    retried: bool,
    stream: Stream,
    info: LocoInfo,
}

impl Reader {
    pub(super) fn new(index: usize, address: u16, spaces: u8) -> Self {
        Self {
            index,
            space: if spaces & 4 != 0 { 2 } else { 4 },
            icons_pending: spaces & SPACES == SPACES,
            phase: Phase::Select,
            retried: false,
            stream: Stream::default(),
            info: LocoInfo {
                address,
                ..LocoInfo::default()
            },
        }
    }
    pub(super) fn packet(&self, uid: DecoderUid) -> DccPacket {
        match self.phase {
            Phase::Select => DccPacket::ReadBlock {
                manufacturer_id: uid.manufacturer_id,
                decoder_id: uid.decoder_id,
                space: self.space,
            },
            Phase::Start | Phase::Continue => DccPacket::GetData {
                start: matches!(self.phase, Phase::Start),
            },
        }
    }
    pub(super) fn ack(&mut self) {
        self.phase = Phase::Start;
    }

    pub(super) fn data(&mut self, command: LogonCommand, bytes: [u8; 6]) -> Option<ReadResult> {
        // Legacy decoders begin sending on SELECT (§3.3). START then continues.
        self.phase = if command == LogonCommand::ReadBlock {
            Phase::Start
        } else {
            Phase::Continue
        };
        match self.stream.push(self.space, bytes) {
            Ok(false) => return None,
            Err(()) => return self.failed(),
            Ok(true) => {}
        }
        let payload = &self.stream.payload;
        if self.space == 2 {
            if !payload.is_empty() {
                if payload.len() < 11 || core::str::from_utf8(&payload[..8]).is_err() {
                    return self.failed();
                }
                self.info.name.copy_from_slice(&payload[..8]);
            }
        } else if let Some(icons) = decode_icons(payload) {
            self.info.icons = icons;
        } else {
            return self.failed();
        }
        self.advance(self.space == 4)
    }
    // A lost CONT cannot be replayed. Reselect the decoder from offset zero.
    pub(super) fn failed(&mut self) -> Option<ReadResult> {
        if self.retried {
            return self.advance(false);
        }
        self.retried = true;
        self.phase = Phase::Select;
        self.stream = Stream::default();
        None
    }
    fn advance(&mut self, icons_read: bool) -> Option<ReadResult> {
        if !self.icons_pending {
            return Some(ReadResult {
                info: self.info,
                icons_read,
                icon_size: u16::try_from(self.stream.payload.len()).unwrap_or_default(),
            });
        }
        self.icons_pending = false;
        self.retried = false;
        self.space = 4;
        self.phase = Phase::Select;
        self.stream = Stream::default();
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn frames(data: &[u8]) -> std::vec::Vec<[u8; 6]> {
        let mut bytes = std::vec::Vec::new();
        for i in 0..=data.len() / 31 {
            let chunk = &data[i * 31..data.len().min(i * 31 + 31)];
            let start = bytes.len();
            bytes.push(u8::try_from(chunk.len()).unwrap() | if i == 0 { 0 } else { 32 });
            bytes.extend(chunk);
            bytes.push(crc8_seeded(4, &bytes[start..]));
        }
        bytes.resize(bytes.len().next_multiple_of(6), 0);
        bytes.as_chunks::<6>().0.to_vec()
    }
    #[test]
    fn crc_blocks_cross_cutouts_and_exact_multiples_need_empty_tail() {
        for n in 0..=256 {
            let payload = std::vec![0xab;n];
            let cuts = frames(&payload);
            let mut s = Stream::default();
            for (i, &cut) in cuts.iter().enumerate() {
                assert_eq!(s.push(4, cut), Ok(i + 1 == cuts.len()));
            }
            assert_eq!(s.payload.as_slice(), payload);
        }
        let mut s = Stream::default();
        assert!(frames(&[1; 257]).iter().any(|&cut| s.push(4, cut).is_err()));
    }
    #[test]
    fn bad_crc_header_padding_and_wrong_space_fail() {
        let valid = frames(&[1, 2])[0];
        for i in 0..6 {
            let mut bad = valid;
            bad[i] ^= 128;
            assert!(Stream::default().push(4, bad).is_err());
        }
        assert!(Stream::default().push(2, valid).is_err());
    }
    #[test]
    fn only_a_valid_icon_block_allows_editing_even_when_empty() {
        let mut reader = Reader::new(0, 3, 1 << 4);
        let empty = frames(&[])[0];
        let result = reader.data(LogonCommand::ReadBlock, empty).unwrap();
        assert!(result.icons_read);
        assert!(result.info.icons.iter().all(Option::is_none));

        let mut reader = Reader::new(0, 3, 1 << 4);
        let mut corrupt = empty;
        corrupt[1] ^= 1;
        assert!(reader.data(LogonCommand::ReadBlock, corrupt).is_none());
        assert!(
            !reader
                .data(LogonCommand::ReadBlock, corrupt)
                .unwrap()
                .icons_read
        );

        let mut reader = Reader::new(0, 3, 1 << 2);
        let name_only = [0, crc8_seeded(2, &[0]), 0, 0, 0, 0];
        assert!(
            !reader
                .data(LogonCommand::ReadBlock, name_only)
                .unwrap()
                .icons_read
        );
    }

    #[test]
    fn icons_use_seven_bit_groups_and_skip_unknown_codes() {
        let icons = decode_icons(&[0, 0, 1, 1, 2, 0xce, 1, 3, 0xe0, 1, 4, 0x80, 1, 5, 7]).unwrap();
        assert_eq!(
            &icons[..4],
            &[Some((1, 1)), Some((2, 206)), Some((5, 7)), None]
        );
        for bad in [&[1][..], &[1, 128], &[1, 128, 128], &[1, 128, 0]] {
            assert!(decode_icons(bad).is_none());
        }
    }
}
