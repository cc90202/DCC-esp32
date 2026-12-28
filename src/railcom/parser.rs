use core::fmt;

use heapless::Vec;

use crate::cutout::{LogonCommand, PacketSequence, RailcomChannel};
use crate::dcc::DccAddress;
use dcc_protocol::railcom_data::{ExtPayload, RailcomDatagram, RailcomItem};

// Reverse-table sentinels. Every one must stay above 0x3f, the largest value
// a six-bit data symbol can decode to, or it would be read back as data.
const SYMBOL_BUSY: u8 = 0xfb;
const SYMBOL_NACK: u8 = 0xfc;
const SYMBOL_ACK: u8 = 0xfd;
const SYMBOL_RESERVED: u8 = 0xfe;
const SYMBOL_INVALID: u8 = 0xff;
const _: () = assert!(
    SYMBOL_BUSY > 0x3f
        && SYMBOL_NACK > 0x3f
        && SYMBOL_ACK > 0x3f
        && SYMBOL_RESERVED > 0x3f
        && SYMBOL_INVALID > 0x3f
);

const SIX_TO_4_8: [u8; 64] = [
    0b1010_1100,
    0b1010_1010,
    0b1010_1001,
    0b1010_0101,
    0b1010_0011,
    0b1010_0110,
    0b1001_1100,
    0b1001_1010,
    0b1001_1001,
    0b1001_0101,
    0b1001_0011,
    0b1001_0110,
    0b1000_1110,
    0b1000_1101,
    0b1000_1011,
    0b1011_0001,
    0b1011_0010,
    0b1011_0100,
    0b1011_1000,
    0b0111_0100,
    0b0111_0010,
    0b0110_1100,
    0b0110_1010,
    0b0110_1001,
    0b0110_0101,
    0b0110_0011,
    0b0110_0110,
    0b0101_1100,
    0b0101_1010,
    0b0101_1001,
    0b0101_0101,
    0b0101_0011,
    0b0101_0110,
    0b0100_1110,
    0b0100_1101,
    0b0100_1011,
    0b0100_0111,
    0b0111_0001,
    0b1110_1000,
    0b1110_0100,
    0b1110_0010,
    0b1101_0001,
    0b1100_1001,
    0b1100_0101,
    0b1101_1000,
    0b1101_0100,
    0b1101_0010,
    0b1100_1010,
    0b1100_0110,
    0b1100_1100,
    0b0111_1000,
    0b0001_0111,
    0b0001_1011,
    0b0001_1101,
    0b0001_1110,
    0b0010_1110,
    0b0011_0110,
    0b0011_1010,
    0b0010_0111,
    0b0010_1011,
    0b0010_1101,
    0b0011_0101,
    0b0011_1001,
    0b0011_0011,
];

/// RCN-217 §2.5: the decoder accepted the command. Two codes carry it.
pub(crate) const ACK_1_CODE: u8 = 0b0000_1111;
pub(crate) const ACK_2_CODE: u8 = 0b1111_0000;
/// RCN-217 §2.5: the decoder refuses the command.
pub(crate) const NACK_CODE: u8 = 0b0011_1100;
/// NMRA S-9.3.2: the decoder is busy and cannot answer this request.
pub(crate) const BUSY_CODE: u8 = 0b1110_0001;
/// One of the two codes of weight four no standard has given a meaning yet.
const RESERVED_1_CODE: u8 = 0b1100_0011;
/// The other code of weight four no standard has given a meaning yet.
const RESERVED_2_CODE: u8 = 0b1000_0111;

#[expect(
    clippy::cast_possible_truncation,
    reason = "the code table contains exactly 64 six-bit symbols"
)]
const fn build_reverse_4_of_8() -> [u8; 256] {
    let mut table = [SYMBOL_INVALID; 256];
    let mut index = 0;
    while index < SIX_TO_4_8.len() {
        table[SIX_TO_4_8[index] as usize] = index as u8;
        index += 1;
    }

    // There are 70 codes of weight four and the data table holds 64 of them, so
    // the six special codes must be exactly the six left over. Each must
    // therefore weigh four, and must find its slot still unassigned: together
    // those two checks prove that none of the six shadows a data symbol and
    // that no two of them are the same code.
    let special = [
        (ACK_1_CODE, SYMBOL_ACK),
        (ACK_2_CODE, SYMBOL_ACK),
        (NACK_CODE, SYMBOL_NACK),
        (BUSY_CODE, SYMBOL_BUSY),
        (RESERVED_1_CODE, SYMBOL_RESERVED),
        (RESERVED_2_CODE, SYMBOL_RESERVED),
    ];
    let mut index = 0;
    while index < special.len() {
        let (code, symbol) = special[index];
        assert!(code.count_ones() == 4);
        assert!(table[code as usize] == SYMBOL_INVALID);
        table[code as usize] = symbol;
        index += 1;
    }
    table
}

const REVERSE_4_OF_8: [u8; 256] = build_reverse_4_of_8();

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodedSymbol {
    Data6(u8),
    Ack,
    Nack,
    Busy,
    Reserved(u8),
    Invalid(u8),
}

impl DecodedSymbol {
    /// Whether this is a control symbol: a reply in its own right, not payload.
    ///
    /// Written as an exhaustive match so that giving a meaning to one of the
    /// codes still reserved — which is exactly what happened to `0xE1` — makes
    /// the compiler point at this one place instead of leaving the rules that
    /// depend on it silently unchanged.
    const fn is_control(self) -> bool {
        match self {
            Self::Ack | Self::Nack | Self::Busy => true,
            Self::Data6(_) | Self::Reserved(_) | Self::Invalid(_) => false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub enum ParseError {
    Invalid4Of8Code(u8),
    Reserved4Of8Code(u8),
    ControlSymbolNotAllowed(u8),
    DatagramAfterControl,
    TruncatedDatagram {
        id: u8,
        needed_symbols: usize,
        available_symbols: usize,
    },
    /// `offset` counts symbols from the start of the datagram, not of the window.
    ControlSymbolInsideDatagram {
        id: u8,
        offset: usize,
    },
    InvalidLogonCrc {
        expected: u8,
        actual: u8,
    },
    /// The short info names no locomotive address; the raw address bytes.
    InvalidLogonAddress([u8; 2]),
    /// A logon answer is two symbols in channel 1 and six in channel 2;
    /// the symbols each channel held.
    LogonAnswerLength {
        channel1_symbols: usize,
        channel2_symbols: usize,
    },
    /// A well-formed block that is not the answer to the logon command sent;
    /// its 4-bit identifier.
    UnexpectedLogonAnswer(u8),
    UnsupportedDatagramId(u8),
    TooManyItems,
}

impl fmt::Display for ParseError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid4Of8Code(value) => {
                write!(formatter, "invalid RailCom 4-of-8 code {value:#04x}")
            }
            Self::Reserved4Of8Code(value) => {
                write!(formatter, "reserved RailCom 4-of-8 code {value:#04x}")
            }
            Self::ControlSymbolNotAllowed(value) => write!(
                formatter,
                "RailCom control symbol {value:#04x} is not allowed here"
            ),
            Self::DatagramAfterControl => {
                formatter.write_str("RailCom datagram follows a terminal control symbol")
            }
            Self::TruncatedDatagram {
                id,
                needed_symbols,
                available_symbols,
            } => write!(
                formatter,
                "truncated RailCom datagram {id}: needs {needed_symbols} symbols, has {available_symbols}"
            ),
            Self::ControlSymbolInsideDatagram { id, offset } => write!(
                formatter,
                "RailCom control symbol at position {offset} inside datagram {id}"
            ),
            Self::InvalidLogonCrc { expected, actual } => write!(
                formatter,
                "invalid RailCom logon CRC: expected {expected:#04x}, received {actual:#04x}"
            ),
            Self::InvalidLogonAddress([high, low]) => write!(
                formatter,
                "invalid RailCom logon address bytes {high:#04x} {low:#04x}"
            ),
            Self::LogonAnswerLength {
                channel1_symbols,
                channel2_symbols,
            } => write!(
                formatter,
                "RailCom logon answer of {channel1_symbols}+{channel2_symbols} symbols instead of 2+6"
            ),
            Self::UnexpectedLogonAnswer(id) => write!(
                formatter,
                "RailCom block with identifier {id} does not answer the logon command"
            ),
            Self::UnsupportedDatagramId(id) => {
                write!(formatter, "unsupported RailCom datagram identifier {id}")
            }
            Self::TooManyItems => formatter.write_str("RailCom decoded-item capacity exceeded"),
        }
    }
}

impl core::error::Error for ParseError {}

impl ParseError {
    /// Whether this is what two decoders answering a logon enable together
    /// look like: a whole block with symbols that are no valid code.
    ///
    /// A block of the wrong length is a single answer cut short, or noise.
    #[must_use]
    pub fn is_logon_collision(self) -> bool {
        matches!(
            self,
            Self::Invalid4Of8Code(_)
                | Self::Reserved4Of8Code(_)
                | Self::ControlSymbolNotAllowed(_)
                | Self::ControlSymbolInsideDatagram { .. }
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub struct RailcomLogonId {
    pub manufacturer_id: u16,
    pub decoder_id: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub struct RailcomLogonSelect {
    /// Data spaces advertised for SELECT + GET_DATA in ShortInfo.
    pub spaces: u8,
    pub address: DccAddress,
}

/// RCN-218 §4.2 decoder state, the answer that confirms a logon assign.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub struct RailcomDecoderState {
    /// Which groups of decoder settings changed since the flags were cleared.
    pub change_flags: u8,
    /// 12-bit count of configuration changes.
    pub change_count: u16,
    /// Protocol capabilities, bytes 2 and 3 of data space 0.
    pub capabilities: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub enum RailcomLogonResponse {
    BlockAck,
    WriteAck,
    WriteNack,
    Data(LogonCommand, [u8; 6]),
    DecoderId(RailcomLogonId),
    Select(RailcomLogonSelect),
    DecoderState(RailcomDecoderState),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub enum RailcomParseStatus {
    Complete,
    PartialUnsupportedDatagram(u8),
}

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
/// Parsed items plus completion status for one RailCom receive window.
pub struct RailcomParseResult {
    pub items: Vec<RailcomItem, 6>,
    pub status: RailcomParseStatus,
}

#[must_use]
/// Decode one NMRA 4-of-8 symbol into data, control, or error classification.
pub fn decode_4_of_8(code: u8) -> DecodedSymbol {
    match REVERSE_4_OF_8[code as usize] {
        SYMBOL_ACK => DecodedSymbol::Ack,
        SYMBOL_NACK => DecodedSymbol::Nack,
        SYMBOL_BUSY => DecodedSymbol::Busy,
        SYMBOL_RESERVED => DecodedSymbol::Reserved(code),
        SYMBOL_INVALID => DecodedSymbol::Invalid(code),
        value => DecodedSymbol::Data6(value),
    }
}

/// Decodes a raw 4/8-coded byte window into symbols, capped at `N` symbols.
///
/// Channel-specific packet rules are checked by the callers. RCN-217 §2.5
/// requires strict 4-of-8 validation, including for single-byte responses.
fn decode_symbols<const N: usize>(raw_bytes: &[u8]) -> Result<Vec<DecodedSymbol, N>, ParseError> {
    let mut symbols = Vec::<DecodedSymbol, N>::new();
    for &byte in raw_bytes {
        let decoded = decode_4_of_8(byte);
        match decoded {
            DecodedSymbol::Invalid(code) => return Err(ParseError::Invalid4Of8Code(code)),
            DecodedSymbol::Reserved(code) => return Err(ParseError::Reserved4Of8Code(code)),
            DecodedSymbol::Data6(_)
            | DecodedSymbol::Ack
            | DecodedSymbol::Nack
            | DecodedSymbol::Busy => symbols
                .push(decoded)
                .map_err(|_| ParseError::TooManyItems)?,
        }
    }
    Ok(symbols)
}

enum ParsedSymbolItem {
    Item {
        item: RailcomItem,
        consumed_symbols: usize,
    },
    UnsupportedDatagram(u8),
}

fn parse_symbol_item(
    symbols: &[DecodedSymbol],
    index: usize,
    channel: RailcomChannel,
) -> Result<ParsedSymbolItem, ParseError> {
    match symbols[index] {
        DecodedSymbol::Ack => Ok(ParsedSymbolItem::Item {
            item: RailcomItem::Ack,
            consumed_symbols: 1,
        }),
        DecodedSymbol::Nack => Ok(ParsedSymbolItem::Item {
            item: RailcomItem::Nack,
            consumed_symbols: 1,
        }),
        DecodedSymbol::Busy => Ok(ParsedSymbolItem::Item {
            item: RailcomItem::Busy,
            consumed_symbols: 1,
        }),
        DecodedSymbol::Data6(first) => parse_symbol_datagram(symbols, index, first, channel),
        DecodedSymbol::Reserved(code) => Err(ParseError::Reserved4Of8Code(code)),
        DecodedSymbol::Invalid(code) => Err(ParseError::Invalid4Of8Code(code)),
    }
}

fn parse_symbol_datagram(
    symbols: &[DecodedSymbol],
    index: usize,
    first: u8,
    channel: RailcomChannel,
) -> Result<ParsedSymbolItem, ParseError> {
    let id = first >> 2;
    let symbol_count = match resolve_symbol_count(symbols, index, id, channel) {
        Ok(symbol_count) => symbol_count,
        Err(ParseError::UnsupportedDatagramId(id)) => {
            return Ok(ParsedSymbolItem::UnsupportedDatagram(id));
        }
        Err(error) => return Err(error),
    };
    let needed_symbols = usize::from(symbol_count);
    let available_symbols = symbols.len() - index;
    if available_symbols < needed_symbols {
        return Err(ParseError::TruncatedDatagram {
            id,
            needed_symbols,
            available_symbols,
        });
    }

    let mut useful_bits = 0u64;
    for (offset, symbol) in symbols[index..index + needed_symbols].iter().enumerate() {
        let DecodedSymbol::Data6(value) = *symbol else {
            return Err(ParseError::ControlSymbolInsideDatagram { id, offset });
        };
        useful_bits = (useful_bits << 6) | u64::from(value);
    }

    let payload_bits = symbol_count * 6 - 4;
    let payload = useful_bits & ((1u64 << payload_bits) - 1);
    Ok(ParsedSymbolItem::Item {
        item: RailcomItem::Datagram(parse_datagram(id, payload, payload_bits, channel)?),
        consumed_symbols: needed_symbols,
    })
}

/// Turns already-decoded symbols into RailCom items: control symbols and
/// datagrams.
fn items_from_symbols(
    symbols: &[DecodedSymbol],
    channel: RailcomChannel,
) -> Result<RailcomParseResult, ParseError> {
    let mut items = Vec::<RailcomItem, 6>::new();
    let mut index = 0usize;
    while index < symbols.len() {
        match parse_symbol_item(symbols, index, channel)? {
            ParsedSymbolItem::Item {
                item,
                consumed_symbols,
            } => {
                items.push(item).map_err(|_| ParseError::TooManyItems)?;
                index += consumed_symbols;
            }
            ParsedSymbolItem::UnsupportedDatagram(id) => {
                return Ok(RailcomParseResult {
                    items,
                    status: RailcomParseStatus::PartialUnsupportedDatagram(id),
                });
            }
        }
    }

    Ok(RailcomParseResult {
        items,
        status: RailcomParseStatus::Complete,
    })
}

/// Decodes one channel-2 receive window into RailCom items.
///
/// Rejects the window whole on the first byte that is not a 4-of-8 code, and on
/// a window that opens with a control symbol and then carries a datagram: a
/// control symbol between two datagrams is padding and is kept. Accepts the
/// short `app:ext` some decoders emit in place of the conforming three-symbol
/// one, whenever nothing that could be its third symbol follows.
pub fn parse_channel2(raw_bytes: &[u8]) -> Result<RailcomParseResult, ParseError> {
    let symbols = decode_symbols::<6>(raw_bytes)?;
    // RCN-217 §3: a response starting with a control symbol may contain
    // further control symbols, but no datagrams. Datagrams followed by ACK
    // padding are valid.
    if symbols.first().is_some_and(|symbol| symbol.is_control())
        && symbols
            .iter()
            .any(|symbol| matches!(symbol, DecodedSymbol::Data6(_)))
    {
        return Err(ParseError::DatagramAfterControl);
    }
    items_from_symbols(&symbols, RailcomChannel::Channel2)
}

/// Number of bytes a channel-1 window can legitimately hold (one 12-bit
/// datagram). A third byte is only ever the UART's break-frame tail.
const CHANNEL1_MAX_BYTES: usize = 2;

/// Strips the break-frame tail the UART deposits ahead of channel 1.
///
/// Outside the cutout the detector line sits LOW while the traction current
/// crosses the sense resistor, and it stays LOW until ~49 µs after the
/// reference edge (bench, 2026-09-07). The UART keeps assembling break
/// frames on it; the one in flight when the capture opens completes just
/// before the decoder's first byte and shows up as a leading `0xff`, `0xfe`,
/// `0xfc` (or, with comparator chatter, `0xfd`, `0xec`, ...). None of those
/// is a 4-of-8 code, so dropping a non-code first byte from a three-byte
/// window can never discard decoder data: a three-byte window was invalid
/// for channel 1 anyway.
fn strip_channel1_break_tail(raw_bytes: &[u8]) -> &[u8] {
    match raw_bytes {
        [first, rest @ ..] if rest.len() == CHANNEL1_MAX_BYTES && first.count_ones() != 4 => rest,
        _ => raw_bytes,
    }
}

/// Decodes one channel-1 receive window into RailCom items.
///
/// Strips the UART break-frame tail, rejects the window whole on the first byte
/// that is not a 4-of-8 code, and rejects the control symbols RCN-217 §3
/// prohibits here. Reads identifier 3 as the two-symbol `app:info1`, which is
/// the only form that fits a channel-1 window.
pub fn parse_channel1(raw_bytes: &[u8]) -> Result<RailcomParseResult, ParseError> {
    let raw_bytes = strip_channel1_break_tail(raw_bytes);
    let symbols = decode_symbols::<2>(raw_bytes)?;
    // RCN-217 §3 prohibits control symbols in CH1. Preserve the raw code.
    for (symbol, &raw) in symbols.iter().zip(raw_bytes) {
        if symbol.is_control() {
            return Err(ParseError::ControlSymbolNotAllowed(raw));
        }
    }
    items_from_symbols(&symbols, RailcomChannel::Channel1)
}

/// RCN-218 §4.1 identifier of the decoder id.
const ID_DECODER_UNIQUE: u8 = 15;
/// RCN-218 §4.2 identifier of the decoder state.
const ID_DECODER_STATE: u8 = 13;

/// Top two bits of the first short-info byte.
const SHORT_INFO_MARKER_MASK: u8 = 0xc0;
/// Their value in a short info: bit 7 set, bit 6 reserved as 0.
const SHORT_INFO_MARKER: u8 = 0x80;

/// A block-control response must occupy both channels in full.
fn block_control_response(
    command: LogonCommand,
    channel1: &[u8],
    channel2: &[u8],
) -> Option<RailcomLogonResponse> {
    let all_ack = || {
        channel1
            .iter()
            .chain(channel2)
            .all(|&b| matches!(decode_4_of_8(b), DecodedSymbol::Ack))
    };
    match command {
        LogonCommand::ReadBlock if all_ack() => Some(RailcomLogonResponse::BlockAck),
        LogonCommand::WriteBlock if all_ack() => Some(RailcomLogonResponse::WriteAck),
        LogonCommand::WriteBlock
            if channel1
                .iter()
                .chain(channel2)
                .all(|&b| matches!(decode_4_of_8(b), DecodedSymbol::Nack)) =>
        {
            Some(RailcomLogonResponse::WriteNack)
        }
        LogonCommand::None
        | LogonCommand::Enable
        | LogonCommand::Select
        | LogonCommand::Assign
        | LogonCommand::ReadBlock
        | LogonCommand::GetData
        | LogonCommand::WriteBlock
        | LogonCommand::SetDataEnd => None,
    }
}

/// Reads the 48-bit answer to the logon `command` sent before the cutout.
///
/// RCN-218 gives each command its own answer: a decoder id to an enable
/// (§4.1, no CRC), a short info to a select (§5.1) and a decoder state to an
/// assign (§4.2), the last two under a CRC. Anything else is an error, a
/// well-formed answer of another kind included.
pub fn parse_logon_answer(
    command: LogonCommand,
    channel1_raw: &[u8],
    channel2_raw: &[u8],
) -> Result<RailcomLogonResponse, ParseError> {
    if channel1_raw.len() != 2 || channel2_raw.len() != 6 {
        return Err(ParseError::LogonAnswerLength {
            channel1_symbols: channel1_raw.len(),
            channel2_symbols: channel2_raw.len(),
        });
    }

    if let Some(response) = block_control_response(command, channel1_raw, channel2_raw) {
        return Ok(response);
    }
    let mut useful_bits = 0u64;
    for &byte in channel1_raw.iter().chain(channel2_raw.iter()) {
        match decode_4_of_8(byte) {
            DecodedSymbol::Data6(value) => {
                useful_bits = (useful_bits << 6) | u64::from(value);
            }
            DecodedSymbol::Invalid(code) => return Err(ParseError::Invalid4Of8Code(code)),
            DecodedSymbol::Reserved(code) => return Err(ParseError::Reserved4Of8Code(code)),
            DecodedSymbol::Ack | DecodedSymbol::Nack | DecodedSymbol::Busy => {
                return Err(ParseError::ControlSymbolNotAllowed(byte));
            }
        }
    }

    #[expect(
        clippy::cast_possible_truncation,
        reason = "eight six-bit symbols form a 48-bit word, so the identifier is four bits"
    )]
    let id = (useful_bits >> 44) as u8;
    match command {
        LogonCommand::GetData | LogonCommand::ReadBlock | LogonCommand::SetDataEnd => {
            let [_, _, a, b, c, d, e, f] = useful_bits.to_be_bytes();
            Ok(RailcomLogonResponse::Data(command, [a, b, c, d, e, f]))
        }
        LogonCommand::None | LogonCommand::WriteBlock => Err(ParseError::UnexpectedLogonAnswer(id)),
        LogonCommand::Enable if id == ID_DECODER_UNIQUE => {
            Ok(RailcomLogonResponse::DecoderId(RailcomLogonId {
                manufacturer_id: ((useful_bits >> 32) & 0x0fff) as u16,
                decoder_id: (useful_bits & 0xffff_ffff) as u32,
            }))
        }
        LogonCommand::Enable => Err(ParseError::UnexpectedLogonAnswer(id)),
        LogonCommand::Select => {
            let bytes = crc_checked_logon_bytes(useful_bits)?;
            if bytes[0] & SHORT_INFO_MARKER_MASK != SHORT_INFO_MARKER {
                return Err(ParseError::UnexpectedLogonAnswer(id));
            }
            // Not the two-byte address form [`DccAddress::from_address_fragments`]
            // reads: below the marker sit the RCN-218 annex D prefix and A7..A0.
            let address_bytes = [bytes[0], bytes[1]];
            let address = dcc_protocol::logon::decode_address(address_bytes)
                .ok_or(ParseError::InvalidLogonAddress(address_bytes))?;
            Ok(RailcomLogonResponse::Select(RailcomLogonSelect {
                address,
                spaces: if bytes[3] & 0x20 != 0 { bytes[4] } else { 0 },
            }))
        }
        LogonCommand::Assign => {
            let bytes = crc_checked_logon_bytes(useful_bits)?;
            if id != ID_DECODER_STATE {
                return Err(ParseError::UnexpectedLogonAnswer(id));
            }
            Ok(RailcomLogonResponse::DecoderState(RailcomDecoderState {
                change_flags: (bytes[0] << 4) | (bytes[1] >> 4),
                change_count: u16::from_be_bytes([bytes[1] & 0x0f, bytes[2]]),
                capabilities: u16::from_be_bytes([bytes[3], bytes[4]]),
            }))
        }
    }
}

/// The five data bytes of a CRC-protected logon answer.
///
/// The CRC comes first, so a corrupted answer reads as corrupted whatever its
/// damaged bits then look like.
fn crc_checked_logon_bytes(useful_bits: u64) -> Result<[u8; 5], ParseError> {
    let [_, _, bytes @ .., actual] = useful_bits.to_be_bytes();
    let expected = dcc_protocol::logon::crc8_dallas_maxim(&bytes);
    if expected == actual {
        Ok(bytes)
    } else {
        Err(ParseError::InvalidLogonCrc { expected, actual })
    }
}

/// Joins the two halves of an RCN-218 logon answer across one cutout.
///
/// The 48-bit answer puts two symbols in channel 1 and six in channel 2 of the
/// same cutout. The channel-1 half is held until channel 2 of that cutout
/// arrives, then the pair goes to [`parse_logon_answer`].
#[derive(Debug, Default)]
pub struct LogonPairing {
    pending_channel1: Option<(PacketSequence, Channel1Half)>,
}

/// Channel-1 bytes kept for the pairing. One more than the two an answer
/// uses, so a window that holds too many still reads as too many.
type Channel1Half = Vec<u8, { CHANNEL1_MAX_BYTES + 1 }>;

impl LogonPairing {
    /// Feeds one receive window of the cutout that follows `command`.
    ///
    /// Returns nothing when there is no answer to read: no logon command,
    /// channel 1, or an empty channel 2. A logon answer always fills channel
    /// 2, while a decoder without DCC-A may send its address in channel 1
    /// alone. Otherwise the answer, or why what was received is not one:
    /// several decoders answering at once show up here as an error.
    pub fn observe(
        &mut self,
        command: LogonCommand,
        packet_sequence: PacketSequence,
        channel: RailcomChannel,
        raw_bytes: &[u8],
    ) -> Option<Result<RailcomLogonResponse, ParseError>> {
        if command == LogonCommand::None {
            return None;
        }
        match channel {
            RailcomChannel::Channel1 => {
                // The capture window keeps the UART's break-frame tail.
                let half = strip_channel1_break_tail(raw_bytes)
                    .iter()
                    .copied()
                    .take(CHANNEL1_MAX_BYTES + 1)
                    .collect();
                self.pending_channel1 = Some((packet_sequence, half));
                None
            }
            RailcomChannel::Channel2 => {
                let channel1_raw = self
                    .pending_channel1
                    .take()
                    .filter(|&(pending_sequence, _)| pending_sequence == packet_sequence)
                    .map(|(_, half)| half)
                    .unwrap_or_default();
                if raw_bytes.is_empty() {
                    return None;
                }
                Some(parse_logon_answer(command, &channel1_raw, raw_bytes))
            }
        }
    }
}

/// The extended datagram: the one identifier whose size is not fixed.
const ID_APP_EXT: u8 = 3;

/// Symbols one datagram occupies, by the book, in the given receive window.
///
/// [`ID_APP_EXT`] is the only identifier whose size depends on the channel, and
/// the only one whose arms name the channel rather than matching any window.
/// RCN-217 gives it three symbols in channel 2, where it is `app:ext`. In
/// channel 1 it is `app:info1`, a different two-symbol datagram that happens to
/// share the identifier: the standard reserves that channel for the address
/// fragments, but decoders do send `app:info1` there and ZIMO's dissector reads
/// it as two symbols.
///
/// What a decoder really sends can still be shorter than the book says: see
/// [`resolve_symbol_count`].
fn datagram_symbol_count(id: u8, channel: RailcomChannel) -> Result<u8, ParseError> {
    match (id, channel) {
        (0..=2 | 14, _) => Ok(2),
        (ID_APP_EXT, RailcomChannel::Channel1) => Ok(2),
        (ID_APP_EXT, RailcomChannel::Channel2) => Ok(3),
        (7, _) => Ok(3),
        (8..=11, _) => Ok(6),
        _ => Err(ParseError::UnsupportedDatagramId(id)),
    }
}

/// Symbols this datagram actually occupies, allowing for the short `app:ext`.
///
/// An ESU LokPilot 3 is documented emitting `app:ext` in two symbols where
/// RCN-217 asks for three. OpenMRN fixes its length at two for that reason,
/// which in exchange misreads every conforming decoder. Shortening it only when
/// the third symbol carries no data — the window ends there, or that position
/// holds a control symbol — costs a conforming decoder nothing, because a
/// conforming `app:ext` always carries a data symbol in third position.
///
/// Only that one position is examined. A control symbol there does not prove
/// the rest of the window is padding; it proves only that the datagram cannot
/// be the conforming three-symbol form.
///
/// Two cases stay out of reach, both deliberately. A short `app:ext` with
/// another datagram behind it is indistinguishable from a conforming one: the
/// encoding carries no length, so nothing can tell them apart. That window is
/// lost whole, exactly as before — the three symbols read as one datagram and
/// what follows lands mid-datagram — so the rule below neither helps nor hurts
/// there. And a conforming `app:ext` whose third symbol was lost now reads as a
/// short one carrying a wrong value, where it used to fail: the corruption is
/// confined to the trailing datagram, and keeping the window preserves the CV
/// answer in front of it. Which width was read stays visible in the
/// [`ExtPayload`] variant, so a reader can weigh the value accordingly.
fn resolve_symbol_count(
    symbols: &[DecodedSymbol],
    index: usize,
    id: u8,
    channel: RailcomChannel,
) -> Result<u8, ParseError> {
    // `decode_symbols` has already rejected the reserved and invalid codes, so
    // these cases are the whole of what can stand in third position without
    // carrying data.
    let third_carries_no_data = symbols
        .get(index + 2)
        .is_none_or(|symbol| symbol.is_control());
    if id == ID_APP_EXT && channel == RailcomChannel::Channel2 && third_carries_no_data {
        return Ok(2);
    }
    datagram_symbol_count(id, channel)
}

/// Turns an identifier and its payload into the datagram it stands for.
///
/// The channel separates the two datagrams that share identifier 3: `app:ext`
/// in channel 2, `app:info1` in channel 1.
#[expect(
    clippy::cast_possible_truncation,
    reason = "parse_symbol_datagram masks the payload to payload_bits; match arms narrow only 8-bit and 14-bit fields"
)]
fn parse_datagram(
    id: u8,
    payload: u64,
    payload_bits: u8,
    channel: RailcomChannel,
) -> Result<RailcomDatagram, ParseError> {
    match (id, payload_bits, channel) {
        (0, 8, _) => Ok(RailcomDatagram::CvData(payload as u8)),
        (1, 8, _) => Ok(RailcomDatagram::AdrHigh(payload as u8)),
        (2, 8, _) => Ok(RailcomDatagram::AdrLow(payload as u8)),
        (ID_APP_EXT, 8, RailcomChannel::Channel1) => Ok(RailcomDatagram::Info1(payload as u8)),
        (ID_APP_EXT, 8, RailcomChannel::Channel2) => {
            Ok(RailcomDatagram::Ext(ExtPayload::Short(payload as u8)))
        }
        (ID_APP_EXT, 14, RailcomChannel::Channel2) => {
            Ok(RailcomDatagram::Ext(ExtPayload::Long(payload as u16)))
        }
        (7, 14, _) => Ok(RailcomDatagram::Dyn {
            value: (payload >> 6) as u8,
            sub_index: (payload & 0x3f) as u8,
        }),
        (8..=11, 32, _) => Ok(RailcomDatagram::Xpom {
            sequence: id - 8,
            values: [
                ((payload >> 24) & 0xff) as u8,
                ((payload >> 16) & 0xff) as u8,
                ((payload >> 8) & 0xff) as u8,
                (payload & 0xff) as u8,
            ],
        }),
        (14, 8, _) => Ok(RailcomDatagram::Search(payload as u8)),
        _ => Err(ParseError::UnsupportedDatagramId(id)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encode_data6_for_test(value: u8) -> u8 {
        SIX_TO_4_8[value as usize]
    }

    fn encode_12_bit_for_test(id: u8, payload: u8) -> [u8; 2] {
        let first = (id << 2) | (payload >> 6);
        let second = payload & 0x3f;
        [encode_data6_for_test(first), encode_data6_for_test(second)]
    }

    fn encode_18_bit_for_test(id: u8, payload: u16) -> [u8; 3] {
        let raw = (u32::from(id) << 14) | u32::from(payload);
        [
            encode_data6_for_test(((raw >> 12) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 6) & 0x3f) as u8),
            encode_data6_for_test((raw & 0x3f) as u8),
        ]
    }

    fn encode_36_bit_for_test(id: u8, payload: u32) -> [u8; 6] {
        let raw = (u64::from(id) << 32) | u64::from(payload);
        [
            encode_data6_for_test(((raw >> 30) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 24) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 18) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 12) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 6) & 0x3f) as u8),
            encode_data6_for_test((raw & 0x3f) as u8),
        ]
    }

    fn encode_48_bit_for_test(id: u8, payload: u64) -> [u8; 8] {
        let raw = (u64::from(id) << 44) | payload;
        [
            encode_data6_for_test(((raw >> 42) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 36) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 30) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 24) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 18) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 12) & 0x3f) as u8),
            encode_data6_for_test(((raw >> 6) & 0x3f) as u8),
            encode_data6_for_test((raw & 0x3f) as u8),
        ]
    }

    fn encode_48_data_for_test(payload: u64) -> [u8; 8] {
        [
            encode_data6_for_test(((payload >> 42) & 0x3f) as u8),
            encode_data6_for_test(((payload >> 36) & 0x3f) as u8),
            encode_data6_for_test(((payload >> 30) & 0x3f) as u8),
            encode_data6_for_test(((payload >> 24) & 0x3f) as u8),
            encode_data6_for_test(((payload >> 18) & 0x3f) as u8),
            encode_data6_for_test(((payload >> 12) & 0x3f) as u8),
            encode_data6_for_test(((payload >> 6) & 0x3f) as u8),
            encode_data6_for_test((payload & 0x3f) as u8),
        ]
    }

    #[test]
    fn test_decode_4_of_8_data_ack_and_nack() {
        assert_eq!(decode_4_of_8(0b1010_1100), DecodedSymbol::Data6(0x00));
        assert_eq!(decode_4_of_8(0b0011_0011), DecodedSymbol::Data6(0x3f));
        assert_eq!(decode_4_of_8(ACK_1_CODE), DecodedSymbol::Ack);
        assert_eq!(decode_4_of_8(ACK_2_CODE), DecodedSymbol::Ack);
        assert_eq!(decode_4_of_8(NACK_CODE), DecodedSymbol::Nack);
        assert_eq!(decode_4_of_8(BUSY_CODE), DecodedSymbol::Busy);
        // The other two codes of that family stay reserved.
        for code in [RESERVED_1_CODE, RESERVED_2_CODE] {
            assert_eq!(decode_4_of_8(code), DecodedSymbol::Reserved(code));
        }
    }

    #[test]
    fn test_parse_channel2_ack_only() {
        let parsed = parse_channel2(&[ACK_1_CODE, ACK_2_CODE]).expect("ack parse must succeed");
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Ack, RailcomItem::Ack]
        );
    }

    #[test]
    fn test_channels_reject_every_non_4_of_8_byte() {
        for code in 0u8..=255 {
            if code.count_ones() != 4 {
                assert_eq!(
                    parse_channel1(&[code]),
                    Err(ParseError::Invalid4Of8Code(code))
                );
                assert_eq!(
                    parse_channel2(&[code]),
                    Err(ParseError::Invalid4Of8Code(code))
                );
            }
        }
    }

    #[test]
    fn test_parse_channel2_rejects_jittered_ack_inside_longer_window() {
        let err =
            parse_channel2(&[ACK_1_CODE, 0xf8]).expect_err("invalid symbol must not become an ACK");
        assert_eq!(err, ParseError::Invalid4Of8Code(0xf8));
    }

    #[test]
    fn test_parse_channel2_cv_data_datagram() {
        let raw = encode_12_bit_for_test(0, 0xab);
        let parsed = parse_channel2(&raw).expect("id0 parse must succeed");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Datagram(RailcomDatagram::CvData(0xab))]
        );
    }

    fn short_ext(value: u8) -> RailcomItem {
        RailcomItem::Datagram(RailcomDatagram::Ext(ExtPayload::Short(value)))
    }

    fn conforming_ext(value: u16) -> RailcomItem {
        RailcomItem::Datagram(RailcomDatagram::Ext(ExtPayload::Long(value)))
    }

    fn info1(value: u8) -> RailcomItem {
        RailcomItem::Datagram(RailcomDatagram::Info1(value))
    }

    #[test]
    fn test_symbol_sizes_match_the_flat_table_except_identifier_3_in_channel1() {
        for id in 0u8..16 {
            let by_the_book = match id {
                0..=2 | 14 => Ok(2),
                3 | 7 => Ok(3),
                8..=11 => Ok(6),
                _ => Err(ParseError::UnsupportedDatagramId(id)),
            };
            assert_eq!(
                datagram_symbol_count(id, RailcomChannel::Channel2),
                by_the_book,
                "identifier {id} in channel 2"
            );
            let in_channel1 = if id == 3 { Ok(2) } else { by_the_book };
            assert_eq!(
                datagram_symbol_count(id, RailcomChannel::Channel1),
                in_channel1,
                "identifier {id} in channel 1"
            );
        }
    }

    #[test]
    fn test_parse_channel2_reads_busy_as_a_reply() {
        let parsed = parse_channel2(&[BUSY_CODE]).expect("busy is a reply, not corruption");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(parsed.items.as_slice(), &[RailcomItem::Busy]);
    }

    #[test]
    fn test_parse_channel2_keeps_the_cv_answer_before_busy() {
        // Busy used to be a reserved code, so a decoder saying it was busy read
        // as corruption and took the CV answer in front of it down with it.
        let cv = encode_12_bit_for_test(0, 0xab);
        let parsed =
            parse_channel2(&[cv[0], cv[1], BUSY_CODE]).expect("cv answer must survive busy");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[
                RailcomItem::Datagram(RailcomDatagram::CvData(0xab)),
                RailcomItem::Busy,
            ]
        );
    }

    #[test]
    fn test_parse_channel2_rejects_a_datagram_after_busy() {
        // RCN-217 §3 treats busy like the other control symbols: a response
        // that opens with one carries no datagrams.
        let cv = encode_12_bit_for_test(0, 0xab);

        assert_eq!(
            parse_channel2(&[BUSY_CODE, cv[0], cv[1]]),
            Err(ParseError::DatagramAfterControl)
        );
    }

    #[test]
    fn test_parse_channel1_accepts_the_two_symbol_identifier_3() {
        // Channel 1 holds two symbols, so the three-symbol channel-2 size
        // leaves no window in which the datagram can ever be read.
        let raw = encode_12_bit_for_test(3, 0x5a);
        let parsed = parse_channel1(&raw).expect("channel1 id3 parse must succeed");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(parsed.items.as_slice(), &[info1(0x5a)]);
    }

    #[test]
    fn test_parse_channel1_drops_the_break_tail_before_an_identifier_3() {
        // The break-frame strip and the channel-1 size must compose: a glitch
        // byte ahead of the datagram still leaves a readable window.
        let data = encode_12_bit_for_test(3, 0x5a);
        let parsed = parse_channel1(&[0xff, data[0], data[1]]).expect("break tail must be dropped");

        assert_eq!(parsed.items.as_slice(), &[info1(0x5a)]);
    }

    #[test]
    fn test_parse_channel2_keeps_the_conforming_identifier_3() {
        let raw = encode_18_bit_for_test(3, 0x3fff);
        let parsed = parse_channel2(&raw).expect("channel2 id3 parse must succeed");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(parsed.items.as_slice(), &[conforming_ext(0x3fff)]);
    }

    #[test]
    fn test_parse_channel2_accepts_a_short_identifier_3_closing_the_window() {
        let raw = encode_12_bit_for_test(3, 0xff);
        let parsed = parse_channel2(&raw).expect("short id3 must parse");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(parsed.items.as_slice(), &[short_ext(0xff)]);
    }

    #[test]
    fn test_parse_channel2_keeps_the_cv_answer_before_a_short_identifier_3() {
        // The case that costs data. RCN-217 lets the rest of the window carry
        // ACK padding, and a decoder may close with NACK, so these are the forms
        // really seen: all of them used to make the trailing datagram truncated,
        // and the truncation discarded the CV answer standing in front of it.
        let cv = encode_12_bit_for_test(0, 0xab);
        let ext = encode_12_bit_for_test(3, 0x5a);
        let padded: [(&[u8], &[RailcomItem]); 5] = [
            (&[], &[]),
            (&[ACK_1_CODE], &[RailcomItem::Ack]),
            (
                &[ACK_1_CODE, ACK_2_CODE],
                &[RailcomItem::Ack, RailcomItem::Ack],
            ),
            (&[NACK_CODE], &[RailcomItem::Nack]),
            (&[BUSY_CODE], &[RailcomItem::Busy]),
        ];
        for (padding, padding_items) in padded {
            let mut raw = Vec::<u8, 8>::new();
            raw.extend_from_slice(&cv).unwrap();
            raw.extend_from_slice(&ext).unwrap();
            raw.extend_from_slice(padding).unwrap();
            let parsed =
                parse_channel2(&raw).expect("cv answer must survive the short id3 and its padding");

            let mut expected = Vec::<RailcomItem, 6>::new();
            expected
                .push(RailcomItem::Datagram(RailcomDatagram::CvData(0xab)))
                .unwrap();
            expected.push(short_ext(0x5a)).unwrap();
            expected.extend_from_slice(padding_items).unwrap();

            assert_eq!(parsed.status, RailcomParseStatus::Complete);
            assert_eq!(parsed.items, expected, "padding {padding:?}");
        }
    }

    #[test]
    fn test_parse_channel2_keeps_the_length_when_the_third_symbol_carries_data() {
        // The shortening turns on the third symbol, not on the symbol count: a
        // data symbol in that position means a conforming datagram, whatever
        // stands behind it.
        let ext = encode_18_bit_for_test(3, 0x1234);
        let cv = encode_12_bit_for_test(0, 0xab);
        let raw = [ext[0], ext[1], ext[2], cv[0], cv[1]];
        let parsed = parse_channel2(&raw).expect("conforming id3 must keep its length");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[
                conforming_ext(0x1234),
                RailcomItem::Datagram(RailcomDatagram::CvData(0xab)),
            ]
        );
    }

    #[test]
    fn test_parse_channel2_still_loses_a_short_identifier_3_with_data_behind_it() {
        // The case the shortening cannot reach, pinned so nobody reads the rule
        // as wider than it is: with a datagram behind it, the short form is
        // indistinguishable from the conforming one, the three symbols read as
        // one datagram, and what follows lands mid-datagram. The window is lost
        // whole — exactly as it was before the rule existed.
        let ext = encode_12_bit_for_test(3, 0x5a);
        let cv = encode_12_bit_for_test(0, 0xab);
        let raw = [ext[0], ext[1], cv[0], cv[1]];

        assert!(parse_channel2(&raw).is_err());
    }

    #[test]
    fn test_parse_channel2_reports_a_one_symbol_identifier_3_against_the_short_size() {
        // The truncation is now measured against the size the window can really
        // hold, not against the conforming three.
        let ext = encode_12_bit_for_test(3, 0x5a);
        let error = parse_channel2(&ext[..1]).expect_err("one symbol cannot hold a datagram");

        assert_eq!(
            error,
            ParseError::TruncatedDatagram {
                id: 3,
                needed_symbols: 2,
                available_symbols: 1,
            }
        );
    }

    #[test]
    fn test_parse_channel2_reads_a_truncated_conforming_identifier_3_as_short() {
        // The exchange the shortening buys, pinned down so that changing it is
        // a deliberate act: a conforming datagram that lost its third symbol
        // reads as a short one carrying a wrong value, where it used to fail.
        // Only the trailing datagram is affected, and `payload_bits` says which
        // width was read.
        let conforming = encode_18_bit_for_test(3, 0x1234);
        let parsed =
            parse_channel2(&conforming[..2]).expect("a lost third symbol reads as the short form");

        assert_eq!(parsed.items.as_slice(), &[short_ext(0x48)]);
    }

    #[test]
    fn test_parse_channel2_reports_a_control_symbol_inside_a_datagram_as_such() {
        // The shortening can put a control symbol in second position, where the
        // datagram wanted data. That is not a truncation, and reporting it as
        // one would print a window that needs two symbols and has two.
        let ext = encode_12_bit_for_test(3, 0x5a);
        for code in [ACK_1_CODE, ACK_2_CODE, NACK_CODE, BUSY_CODE] {
            let error = parse_channel2(&[ext[0], code])
                .expect_err("a control symbol inside a datagram must not parse");

            assert_eq!(
                error,
                ParseError::ControlSymbolInsideDatagram { id: 3, offset: 1 },
                "control code {code:#04x}"
            );
        }
    }

    #[test]
    fn test_every_size_the_table_gives_has_a_datagram_to_parse() {
        // The two tables must agree: a size the first hands out with no payload
        // width to match in the second turns a readable window into a hard
        // error instead of a partial result.
        for channel in [RailcomChannel::Channel1, RailcomChannel::Channel2] {
            for id in 0u8..16 {
                let Ok(symbol_count) = datagram_symbol_count(id, channel) else {
                    continue;
                };
                let payload_bits = symbol_count * 6 - 4;
                assert!(
                    parse_datagram(id, 0, payload_bits, channel).is_ok(),
                    "identifier {id} in {channel:?} has no datagram at {payload_bits} bits"
                );
            }
        }
    }

    #[test]
    fn test_parse_channel1_address_low_datagram() {
        let raw = encode_12_bit_for_test(2, 42);
        let parsed = parse_channel1(&raw).expect("channel1 adr low parse must succeed");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Datagram(RailcomDatagram::AdrLow(42))]
        );
    }

    #[test]
    fn test_parse_channel1_address_high_datagram() {
        let raw = encode_12_bit_for_test(1, 0x03);
        let parsed = parse_channel1(&raw).expect("channel1 adr high parse must succeed");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Datagram(RailcomDatagram::AdrHigh(0x03))]
        );
    }

    #[test]
    fn test_parse_channel1_drops_break_tail_byte_before_datagram() {
        // Bench 2026-09-07: the UART chews on the LOW detector line before the
        // cutout and the break frame in flight lands just before the decoder's
        // first byte. Every such byte has more or fewer than four ones.
        let data = encode_12_bit_for_test(1, 0x2a);
        for glitch in [0xffu8, 0xfe, 0xfc, 0xfd, 0xfb, 0xec, 0x6d] {
            let parsed = parse_channel1(&[glitch, data[0], data[1]])
                .expect("leading break-tail byte must be dropped");
            assert_eq!(parsed.status, RailcomParseStatus::Complete);
            assert_eq!(
                parsed.items.as_slice(),
                &[RailcomItem::Datagram(RailcomDatagram::AdrHigh(0x2a))]
            );
        }
    }

    #[test]
    fn test_parse_channel1_keeps_rejecting_three_valid_codes() {
        // A valid 4-of-8 code in first position is not a glitch: the window
        // is still oversized for channel 1 and must fail as before.
        let data = encode_12_bit_for_test(1, 0x2a);
        assert!(parse_channel1(&[SIX_TO_4_8[0], data[0], data[1]]).is_err());
    }

    #[test]
    fn test_parse_channel1_rejects_controls_in_either_position() {
        for code in [ACK_1_CODE, ACK_2_CODE, NACK_CODE, BUSY_CODE] {
            for raw in [
                &[code][..],
                &[code, SIX_TO_4_8[0]][..],
                &[SIX_TO_4_8[0], code][..],
            ] {
                assert_eq!(
                    parse_channel1(raw),
                    Err(ParseError::ControlSymbolNotAllowed(code))
                );
            }
        }
    }

    #[test]
    fn test_channel2_preserves_ack_then_nack() {
        let parsed = parse_channel2(&[ACK_2_CODE, NACK_CODE]).unwrap();
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Ack, RailcomItem::Nack]
        );
    }

    #[test]
    fn test_parse_channel2_dyn_datagram() {
        let payload = (u16::from(0x5a_u8) << 6) | u16::from(0x15_u8);
        let raw = encode_18_bit_for_test(7, payload);
        let parsed = parse_channel2(&raw).expect("dyn parse must succeed");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Datagram(RailcomDatagram::Dyn {
                value: 0x5a,
                sub_index: 0x15,
            })]
        );
    }

    #[test]
    fn test_parse_channel2_xpom_datagram() {
        let raw = encode_36_bit_for_test(10, 0x01_02_03_04);
        let parsed = parse_channel2(&raw).expect("xpom parse must succeed");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Datagram(RailcomDatagram::Xpom {
                sequence: 2,
                values: [1, 2, 3, 4],
            })]
        );
    }

    #[test]
    fn test_parse_channel2_search_datagram() {
        let raw = encode_12_bit_for_test(14, 7);
        let parsed = parse_channel2(&raw).expect("search parse must succeed");

        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Datagram(RailcomDatagram::Search(7))]
        );
    }

    #[test]
    fn test_parse_logon_id15_split_across_channels() {
        let payload = (u64::from(0x0D_u16) << 32) | 0x12_34_56_78;
        let raw = encode_48_bit_for_test(15, payload);
        let parsed = parse_logon_answer(LogonCommand::Enable, &raw[..2], &raw[2..])
            .expect("id15 parse must succeed");

        assert_eq!(
            parsed,
            RailcomLogonResponse::DecoderId(RailcomLogonId {
                manufacturer_id: 0x0D,
                decoder_id: 0x12_34_56_78,
            })
        );
    }

    /// The six bytes of a short-info answer whose first two bytes are
    /// `address`, with the capability bytes zero and its CRC.
    fn short_info_bytes_for_test(address: [u8; 2]) -> [u8; 6] {
        crc_framed_bytes_for_test([address[0], address[1], 0, 0, 0])
    }

    /// Five data bytes followed by their CRC, as the CRC-protected logon
    /// answers travel.
    fn crc_framed_bytes_for_test(data: [u8; 5]) -> [u8; 6] {
        let [a, b, c, d, e] = data;
        [a, b, c, d, e, dcc_protocol::logon::crc8_dallas_maxim(&data)]
    }

    fn encode_bytes_for_test(bytes: [u8; 6]) -> [u8; 8] {
        encode_48_data_for_test(bytes.iter().fold(0, |acc, &b| (acc << 8) | u64::from(b)))
    }

    fn short_info_for_test(address: [u8; 2]) -> [u8; 8] {
        encode_bytes_for_test(short_info_bytes_for_test(address))
    }

    #[test]
    fn write_check_accepts_only_complete_ack_or_nack_and_preserves_end_status() {
        assert_eq!(
            parse_logon_answer(LogonCommand::WriteBlock, &[ACK_1_CODE; 2], &[ACK_2_CODE; 6]),
            Ok(RailcomLogonResponse::WriteAck)
        );
        assert_eq!(
            parse_logon_answer(LogonCommand::WriteBlock, &[NACK_CODE; 2], &[NACK_CODE; 6]),
            Ok(RailcomLogonResponse::WriteNack)
        );
        assert!(
            parse_logon_answer(LogonCommand::WriteBlock, &[ACK_1_CODE; 2], &[NACK_CODE; 6])
                .is_err()
        );
        assert!(
            parse_logon_answer(LogonCommand::WriteBlock, &[ACK_1_CODE; 1], &[ACK_2_CODE; 6])
                .is_err()
        );
        let bytes = [2, 0, 0, 0, 0, 0];
        let raw = encode_bytes_for_test(bytes);
        assert!(parse_logon_answer(LogonCommand::WriteBlock, &raw[..2], &raw[2..]).is_err());
        assert_eq!(
            parse_logon_answer(LogonCommand::SetDataEnd, &raw[..2], &raw[2..]),
            Ok(RailcomLogonResponse::Data(LogonCommand::SetDataEnd, bytes))
        );
    }

    #[test]
    fn read_block_accepts_ack_or_legacy_data_and_keeps_all_six_bytes() {
        assert_eq!(
            parse_logon_answer(LogonCommand::ReadBlock, &[ACK_1_CODE; 2], &[ACK_2_CODE; 6]),
            Ok(RailcomLogonResponse::BlockAck)
        );
        assert!(
            parse_logon_answer(LogonCommand::ReadBlock, &[ACK_1_CODE; 2], &[NACK_CODE; 6]).is_err()
        );
        let data = [31, 0x81, 1, 4, 0xd1, 0xff];
        let raw = encode_bytes_for_test(data);
        for cmd in [LogonCommand::ReadBlock, LogonCommand::GetData] {
            assert_eq!(
                parse_logon_answer(cmd, &raw[..2], &raw[2..]),
                Ok(RailcomLogonResponse::Data(cmd, data))
            );
        }
        let raw = encode_bytes_for_test(crc_framed_bytes_for_test([0xb8, 4, 28, 0x20, 0x14]));
        assert!(matches!(
            parse_logon_answer(LogonCommand::Select, &raw[..2], &raw[2..]),
            Ok(RailcomLogonResponse::Select(RailcomLogonSelect {
                spaces: 0x14,
                ..
            }))
        ));
    }

    #[test]
    fn test_parse_logon_response_select_short_address() {
        // RCN-218 annex D: frame marker 0x80 plus prefix 0x38, then A6..A0.
        let raw = short_info_for_test([0xB8, 4]);
        let parsed = parse_logon_answer(LogonCommand::Select, &raw[..2], &raw[2..])
            .expect("select parse must succeed");

        assert_eq!(
            parsed,
            RailcomLogonResponse::Select(RailcomLogonSelect {
                spaces: 0,
                address: DccAddress::new_short(4).unwrap(),
            })
        );
    }

    #[test]
    fn test_parse_logon_response_select_reads_long_address_below_128_as_short() {
        // The bytes a ZIMO decoder on short address 3 answers with.
        let ch1 = [0x56, 0xac];
        let ch2 = [0x8e, 0xac, 0xac, 0xac, 0xaa, 0xa5];

        assert_eq!(
            parse_logon_answer(LogonCommand::Select, &ch1, &ch2),
            Ok(RailcomLogonResponse::Select(RailcomLogonSelect {
                spaces: 0,
                address: DccAddress::new_short(3).unwrap(),
            }))
        );
    }

    #[test]
    fn test_parse_logon_response_select_requires_the_short_info_marker() {
        // The short info starts with bits 10; a frame starting with 11 is
        // another answer, whatever its CRC: 0xD3 would be a decoder state.
        for (first, id) in [(0xC3, 12), (0xD3, 13)] {
            let raw = short_info_for_test([first, 0xE9]);

            assert_eq!(
                parse_logon_answer(LogonCommand::Select, &raw[..2], &raw[2..]),
                Err(ParseError::UnexpectedLogonAnswer(id)),
                "first byte {first:#04x}"
            );
        }
    }

    #[test]
    fn test_parse_logon_response_select_long_address() {
        let raw = short_info_for_test([0x83, 0xE9]);
        let parsed = parse_logon_answer(LogonCommand::Select, &raw[..2], &raw[2..])
            .expect("select parse must succeed");

        assert_eq!(
            parsed,
            RailcomLogonResponse::Select(RailcomLogonSelect {
                spaces: 0,
                address: DccAddress::new_long(1001).unwrap(),
            })
        );
    }

    #[test]
    fn test_parse_logon_response_rejects_control_symbols_anywhere() {
        // The 48-bit logon answer is all data. Its own decode path never met a
        // test for the control symbols it rejects.
        let valid = encode_48_bit_for_test(15, 0x0abc_1234_5678);
        for code in [ACK_1_CODE, ACK_2_CODE, NACK_CODE, BUSY_CODE] {
            for position in 0..8 {
                let mut raw = valid;
                raw[position] = code;

                assert_eq!(
                    parse_logon_answer(LogonCommand::Enable, &raw[..2], &raw[2..]),
                    Err(ParseError::ControlSymbolNotAllowed(code)),
                    "control code {code:#04x} at position {position}"
                );
            }
        }
    }

    #[test]
    fn test_parse_logon_response_select_rejects_bad_crc() {
        let mut bytes = short_info_bytes_for_test([0xB8, 3]);
        let expected = bytes[5];
        let actual = expected ^ 0x01;
        bytes[5] = actual;
        let raw = encode_bytes_for_test(bytes);
        let err = parse_logon_answer(LogonCommand::Select, &raw[..2], &raw[2..])
            .expect_err("bad crc must be rejected");

        assert_eq!(err, ParseError::InvalidLogonCrc { expected, actual });
    }

    #[test]
    fn logon_pairing_reads_channel1_behind_break_tail() {
        let payload = (u64::from(0x0D_u16) << 32) | 0x12_34_56_78;
        let raw = encode_48_bit_for_test(15, payload);
        let mut pairing = LogonPairing::default();

        assert_eq!(
            pairing.observe(
                LogonCommand::Enable,
                PacketSequence::new(9),
                RailcomChannel::Channel1,
                &[0xff, raw[0], raw[1]]
            ),
            None
        );
        assert_eq!(
            pairing.observe(
                LogonCommand::Enable,
                PacketSequence::new(9),
                RailcomChannel::Channel2,
                &raw[2..]
            ),
            Some(Ok(RailcomLogonResponse::DecoderId(RailcomLogonId {
                manufacturer_id: 0x0D,
                decoder_id: 0x12_34_56_78,
            })))
        );
    }

    #[test]
    fn logon_channel2_half_can_also_read_as_an_address_pair() {
        // A decoder identity whose last six symbols happen to spell
        // app:adr_high 0, app:adr_low 4, app:pom 0. Read on its own, this
        // channel-2 window names locomotive 4; only the pairing tells it is
        // the tail of a logon answer.
        let channel1 = [encode_data6_for_test(0b11_1100), encode_data6_for_test(0)];
        let adr_high = encode_12_bit_for_test(1, 0x00);
        let adr_low = encode_12_bit_for_test(2, 0x04);
        let cv_data = encode_12_bit_for_test(0, 0x00);
        let channel2 = [
            adr_high[0],
            adr_high[1],
            adr_low[0],
            adr_low[1],
            cv_data[0],
            cv_data[1],
        ];

        let alone = parse_channel2(&channel2).expect("tail parses as datagrams");
        assert_eq!(
            alone.items.as_slice(),
            &[
                RailcomItem::Datagram(RailcomDatagram::AdrHigh(0x00)),
                RailcomItem::Datagram(RailcomDatagram::AdrLow(0x04)),
                RailcomItem::Datagram(RailcomDatagram::CvData(0x00)),
            ]
        );

        let mut pairing = LogonPairing::default();
        assert_eq!(
            pairing.observe(
                LogonCommand::Enable,
                PacketSequence::new(3),
                RailcomChannel::Channel1,
                &channel1
            ),
            None
        );
        assert_eq!(
            pairing.observe(
                LogonCommand::Enable,
                PacketSequence::new(3),
                RailcomChannel::Channel2,
                &channel2
            ),
            Some(Ok(RailcomLogonResponse::DecoderId(RailcomLogonId {
                manufacturer_id: 0x001,
                decoder_id: 0x0020_4000,
            })))
        );
    }

    #[test]
    fn logon_pairing_reads_no_answer_into_an_empty_channel2() {
        // A decoder without DCC-A may send its address in channel 1 after a
        // logon enable; a logon answer always fills channel 2.
        let adr_high = encode_12_bit_for_test(1, 0x00);
        let mut pairing = LogonPairing::default();

        for channel1 in [&[][..], &adr_high[..]] {
            let sequence = PacketSequence::new(5);
            assert_eq!(
                pairing.observe(
                    LogonCommand::Enable,
                    sequence,
                    RailcomChannel::Channel1,
                    channel1
                ),
                None
            );
            assert_eq!(
                pairing.observe(
                    LogonCommand::Enable,
                    sequence,
                    RailcomChannel::Channel2,
                    &[]
                ),
                None
            );
        }
    }

    #[test]
    fn logon_pairing_reads_nothing_without_a_logon_command() {
        let raw = encode_48_bit_for_test(15, 0x12_34_56_78);
        let mut pairing = LogonPairing::default();
        let sequence = PacketSequence::new(5);

        pairing.observe(
            LogonCommand::None,
            sequence,
            RailcomChannel::Channel1,
            &raw[..2],
        );

        assert_eq!(
            pairing.observe(
                LogonCommand::None,
                sequence,
                RailcomChannel::Channel2,
                &raw[2..]
            ),
            None
        );
    }

    #[test]
    fn a_well_formed_answer_to_another_command_is_rejected() {
        let decoder_id = encode_48_bit_for_test(15, 0x12_34_56_78);
        let short_info = short_info_for_test([0xB8, 4]);

        // A decoder id carries no CRC, so after a select or an assign it
        // fails the CRC those answers are read under.
        for command in [LogonCommand::Select, LogonCommand::Assign] {
            assert!(matches!(
                parse_logon_answer(command, &decoder_id[..2], &decoder_id[2..]),
                Err(ParseError::InvalidLogonCrc { .. })
            ));
        }
        assert_eq!(
            parse_logon_answer(LogonCommand::Enable, &short_info[..2], &short_info[2..]),
            Err(ParseError::UnexpectedLogonAnswer(11))
        );
        assert_eq!(
            parse_logon_answer(LogonCommand::Assign, &short_info[..2], &short_info[2..]),
            Err(ParseError::UnexpectedLogonAnswer(11))
        );
    }

    #[test]
    fn logon_pairing_reports_what_is_not_an_answer() {
        let raw = encode_48_bit_for_test(15, 0x12_34_56_78);
        let mut pairing = LogonPairing::default();

        // Channel 2 alone: the channel-1 half of this cutout never came, and
        // the half of an earlier cutout is not joined to it.
        pairing.observe(
            LogonCommand::Enable,
            PacketSequence::new(6),
            RailcomChannel::Channel1,
            &raw[..2],
        );
        assert_eq!(
            pairing.observe(
                LogonCommand::Enable,
                PacketSequence::new(7),
                RailcomChannel::Channel2,
                &raw[2..]
            ),
            Some(Err(ParseError::LogonAnswerLength {
                channel1_symbols: 0,
                channel2_symbols: 6,
            }))
        );

        // A byte that is no 4-of-8 code, as two decoders answering at once
        // produce.
        let mut collided = raw;
        collided[5] = 0xff;
        pairing.observe(
            LogonCommand::Enable,
            PacketSequence::new(8),
            RailcomChannel::Channel1,
            &collided[..2],
        );
        assert_eq!(
            pairing.observe(
                LogonCommand::Enable,
                PacketSequence::new(8),
                RailcomChannel::Channel2,
                &collided[2..]
            ),
            Some(Err(ParseError::Invalid4Of8Code(0xff)))
        );
    }

    #[test]
    fn test_parse_logon_response_decoder_state() {
        // ID 13, change flags 0xA5, change count 0x123, capabilities 0xBEEF.
        let raw = encode_bytes_for_test(crc_framed_bytes_for_test([0xDA, 0x51, 0x23, 0xBE, 0xEF]));

        assert_eq!(
            parse_logon_answer(LogonCommand::Assign, &raw[..2], &raw[2..]),
            Ok(RailcomLogonResponse::DecoderState(RailcomDecoderState {
                change_flags: 0xA5,
                change_count: 0x123,
                capabilities: 0xBEEF,
            }))
        );
    }

    #[test]
    fn test_parse_channel2_datagram_with_ack_padding() {
        let mut raw = Vec::<u8, 3>::new();
        for byte in encode_12_bit_for_test(0, 0x42) {
            raw.push(byte).unwrap();
        }
        raw.push(ACK_1_CODE).unwrap();

        let parsed = parse_channel2(raw.as_slice()).expect("mixed parse must succeed");
        assert_eq!(parsed.status, RailcomParseStatus::Complete);
        assert_eq!(
            parsed.items.as_slice(),
            &[
                RailcomItem::Datagram(RailcomDatagram::CvData(0x42)),
                RailcomItem::Ack,
            ]
        );
    }

    #[test]
    fn test_channel2_rejects_datagrams_after_initial_control() {
        for control in [ACK_1_CODE, ACK_2_CODE, NACK_CODE] {
            for id in [0, 4] {
                let data = encode_12_bit_for_test(id, 0x42);
                assert_eq!(
                    parse_channel2(&[control, data[0], data[1]]),
                    Err(ParseError::DatagramAfterControl)
                );
            }
        }
    }

    #[test]
    fn test_parse_channel2_rejects_invalid_4_of_8_code() {
        let err = parse_channel2(&[0xff]).expect_err("invalid code must fail");
        assert_eq!(err, ParseError::Invalid4Of8Code(0xff));
    }

    #[test]
    fn test_parse_channel2_rejects_unsupported_id() {
        let raw = encode_12_bit_for_test(4, 0x00);
        let parsed = parse_channel2(&raw).expect("unsupported id should produce partial result");
        assert_eq!(
            parsed.status,
            RailcomParseStatus::PartialUnsupportedDatagram(4)
        );
        assert!(parsed.items.is_empty());
    }

    #[test]
    fn test_parse_channel2_keeps_prefix_before_unsupported_id() {
        let mut raw = Vec::<u8, 4>::new();
        for byte in encode_12_bit_for_test(0, 0x42) {
            raw.push(byte).unwrap();
        }
        for byte in encode_12_bit_for_test(4, 0x00) {
            raw.push(byte).unwrap();
        }

        let parsed =
            parse_channel2(raw.as_slice()).expect("unsupported trailing id should keep prefix");
        assert_eq!(
            parsed.status,
            RailcomParseStatus::PartialUnsupportedDatagram(4)
        );
        assert_eq!(
            parsed.items.as_slice(),
            &[RailcomItem::Datagram(RailcomDatagram::CvData(0x42))]
        );
    }

    #[test]
    fn only_a_whole_block_of_broken_symbols_reads_as_a_logon_collision() {
        // 0xff is no 4-of-8 code: two decoders driving the line together.
        let collided = parse_logon_answer(LogonCommand::Enable, &[0xff, 0xff], &[0xff; 6]);
        assert!(collided.is_err_and(ParseError::is_logon_collision));

        // A lone channel-2 half is one answer cut short, or noise.
        let cut_short = parse_logon_answer(LogonCommand::Enable, &[], &[0xff; 6]);
        assert!(cut_short.is_err_and(|error| !error.is_logon_collision()));
    }
}
