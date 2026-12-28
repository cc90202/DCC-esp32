//! DCC packet types and byte encoding.
//!
//! Implements NMRA S-9.2 compliant DCC packet structures and binary encoding.
//!
//! Address, speed, service-mode CV, POM CV, and binary-state address fields use
//! validated newtypes so invalid ranges are rejected before packet construction.
//!
//! ```
//! use dcc_protocol::packet::{DccAddress, DccPacket, Direction};
//!
//! let addr = DccAddress::new_short(42).expect("42 is a valid short address");
//! let packet = DccPacket::speed_128step(addr, 75, Direction::Forward).unwrap();
//! let bytes = packet.to_bytes();
//! assert!(!bytes.is_empty());
//! ```
//!
//! # NMRA compliance
//!
//! - Short addresses: 1-127 (0 is broadcast only)
//! - Long addresses: 128-10239 (11-bit field)
//! - Speed28: 0=stop, 1=e-stop, then the logical steps
//!   `1..=`[`SpeedFormat::max_step`](crate::SpeedFormat::max_step) each one
//!   above its number (see
//!   [`NmraSpeed28`])
//! - Speed128: 0=stop, then the logical steps; the encoder skips wire value 1,
//!   which is the e-stop (see [`NmraSpeed128`])
//! - Service Mode CV range: 1-256 (Direct Mode addressing)
//! - POM CV range: 1-1024 (Long Form CV access)

mod address;
mod values;

use heapless::Vec;

use crate::function_groups::FunctionGroupKind;
pub use crate::speed28::NmraSpeed28;
use crate::speed28::encode_nmra_instruction_speed_bits;

pub use address::HighFragment;
pub use address::{DccAddress, DccAddressKind};
pub use values::{
    BinaryStateAddress, LogonCommand, LogonGroup, LogonSessionId, NmraSpeed128, PomCv,
    ServiceModeCv,
};

/// Locomotive direction
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Direction {
    /// Forward: the direction bit set.
    Forward,
    /// Reverse: the direction bit clear.
    Reverse,
}

/// DCC packet types
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DccPacket {
    /// Idle packet - keeps DCC signal active
    Idle,
    /// Reset packet - resets all decoders
    Reset,
    /// 28-speed step format with direction
    /// Per NMRA S-9.2, bit C is speed LSB (interleaved), NOT headlight.
    /// FL (headlight) travels in function group G1.
    Speed28 {
        /// Decoder addressed.
        address: DccAddress,
        /// Direction of travel.
        direction: Direction,
        /// Packet speed value, emergency stop included.
        speed: NmraSpeed28,
    },
    /// 128-speed step format (advanced operations)
    Speed128 {
        /// Decoder addressed.
        address: DccAddress,
        /// Direction of travel.
        direction: Direction,
        /// Speed step, 0 for stop.
        speed: NmraSpeed128,
    },
    /// Function group packet: the decoder's functions of one NMRA group.
    ///
    /// `bits` holds the group's data bits as laid out on the wire (see
    /// [`FunctionGroupKind`]); bits outside the group's data mask are
    /// ignored when encoding. Build it with [`DccPacket::function_group`].
    FunctionGroup {
        /// Decoder addressed.
        address: DccAddress,
        /// Function group carried.
        kind: FunctionGroupKind,
        /// The group's data bits.
        bits: u8,
    },
    /// Emergency stop for a specific decoder
    /// Encoding: address + 01DC0001 where C=0 (NMRA S-9.2 e-stop) + checksum
    EmergencyStop {
        /// Decoder addressed.
        address: DccAddress,
        /// Direction bit sent with the stop.
        direction: Direction,
    },
    /// Broadcast stop: stops all decoders' motors but preserves state
    /// Different from Reset: BroadcastStop only stops motors, Reset resets all decoder state
    /// Encoding: 0x00 (broadcast) + 01100001 (fwd e-stop, C=0) + checksum
    BroadcastStop,
    /// Broadcast feature expansion - binary state short packet.
    ///
    /// RailCom/DCC-A track search uses binary state address 2 with state=false
    /// to invite app:search feedback during the following cutout.
    BroadcastBinaryStateShort {
        /// Binary state addressed.
        bin_addr: BinaryStateAddress,
        /// State to set.
        state: bool,
    },
    /// RCN-218 automatic logon enable packet addressed to 254.
    ///
    /// `group` uses the RCN-218 two-bit value: 0=all, 1=loco, 2=accessory, 3=now.
    LogonEnable {
        /// Decoders invited to log on.
        group: LogonGroup,
        /// Identifier of this command station.
        command_station_id: u16,
        /// Current logon session.
        session_id: LogonSessionId,
    },
    /// RCN-218 §6.3 compatibility probe, ReadBlock of data space zero at the all-ones UID.
    ProbeReadBlock(u32),
    /// RCN-218 §3.4 first data transfer following ReadBlock.
    GetDataStart(u32),
    /// Address a specific decoder for a data-space read (§3.3.2).
    ReadBlock {
        /// Twelve-bit manufacturer identifier.
        manufacturer_id: u16,
        /// Manufacturer-assigned identifier.
        decoder_id: u32,
        /// Requested data space.
        space: u8,
    },
    /// SELECT + WriteBlock (§3.3.3). This announces a block but sends no data.
    WriteBlock {
        /// Twelve-bit manufacturer identifier.
        manufacturer_id: u16,
        /// Manufacturer-assigned identifier.
        decoder_id: u32,
        /// Requested data space.
        space: u8,
        /// Announced size of the data block, excluding CRC.
        size: u16,
    },
    /// Close or abort an incomplete block write (§3.5).
    SetDataEnd,
    /// Read six more bytes from the selected decoder (§3.4).
    GetData {
        /// True for START, false for CONT.
        start: bool,
    },
    /// RCN-218 automatic logon select packet addressed to 254.
    LogonSelect {
        /// Manufacturer of the decoder; the low 12 bits travel.
        manufacturer_id: u16,
        /// Unique identifier of the decoder.
        decoder_id: u32,
        /// RCN-218 select subcommand.
        subcommand: u8,
    },
    /// RCN-218 automatic logon assign packet addressed to 254.
    ///
    /// Registers the decoder under `address` for this session. The assignment
    /// is always temporary: the decoder's own CV1 or CV17/18 stay untouched.
    LogonAssign {
        /// Manufacturer of the decoder; the low 12 bits travel.
        manufacturer_id: u16,
        /// Unique identifier of the decoder.
        decoder_id: u32,
        /// Address the decoder answers to from now on.
        address: DccAddress,
    },
    /// Service Mode: Verify Byte (instruction 0b0111_01AA)
    /// Tests if CV equals a specific value (decoder ACKs if match)
    /// CV range: 1-256 (Direct Mode, single-byte addressing)
    ServiceModeVerifyByte {
        /// CV to compare.
        cv: ServiceModeCv,
        /// Value the CV is compared against.
        value: u8,
    },
    /// Service Mode: Write Byte (instruction 0b0111_11AA)
    /// Sets CV to a specific value (decoder ACKs on success)
    /// CV range: 1-256 (Direct Mode, single-byte addressing)
    ServiceModeWriteByte {
        /// CV to write.
        cv: ServiceModeCv,
        /// Value to write.
        value: u8,
    },
    /// Programming on the Main: Write Byte (Long Form CV Access).
    PomWriteByte {
        /// Decoder addressed.
        address: DccAddress,
        /// CV to write.
        cv: PomCv,
        /// Value to write.
        value: u8,
    },
    /// Programming on the Main: Read Byte via Verify Byte + RailCom feedback.
    PomReadByte {
        /// Decoder addressed.
        address: DccAddress,
        /// CV to read.
        cv: PomCv,
    },
}

/// Maximum number of bytes in an encoded DCC packet, including its checksum.
///
/// RCN-218 `WriteBlock` is the longest packet currently supported. The
/// standard allows up to 15 bytes with its `SET_DATA` command.
pub const DCC_MAX_PACKET_BYTES: usize = 13;

/// RCN-218 §3.6: the two top bits of the assigned address, `11` for an
/// assignment that leaves the decoder's own address CVs untouched.
const LOGON_ASSIGN_TEMPORARY: u8 = 0xC0;

/// A complete fixed-size frame, with the final byte reserved for its XOR checksum.
#[inline]
fn frame<const N: usize>(mut bytes: [u8; N]) -> Vec<u8, DCC_MAX_PACKET_BYTES> {
    const {
        assert!(N >= 3 && N <= DCC_MAX_PACKET_BYTES);
    }
    bytes[N - 1] = bytes[..N - 1]
        .iter()
        .fold(0, |checksum, &byte| checksum ^ byte);
    Vec::from_array(bytes)
}

/// RCN-218 frames reserve the last two bytes for CRC8 and XOR respectively.
fn logon_frame<const N: usize>(mut bytes: [u8; N]) -> Vec<u8, DCC_MAX_PACKET_BYTES> {
    bytes[N - 2] = crate::logon::crc8_dallas_maxim(&bytes[..N - 2]);
    frame(bytes)
}

fn select_frame(
    manufacturer_id: u16,
    decoder_id: u32,
    subcommand: u8,
) -> Vec<u8, DCC_MAX_PACKET_BYTES> {
    let [mh, ml] = manufacturer_id.to_be_bytes();
    let [d0, d1, d2, d3] = decoder_id.to_be_bytes();
    logon_frame([
        254,
        0xD0 | (mh & 0x0F),
        ml,
        d0,
        d1,
        d2,
        d3,
        subcommand,
        0,
        0,
    ])
}

fn write_block_frame(
    manufacturer_id: u16,
    decoder_id: u32,
    space: u8,
    size: u16,
) -> Vec<u8, DCC_MAX_PACKET_BYTES> {
    let [mh, ml] = manufacturer_id.to_be_bytes();
    let [a, b, c, d] = decoder_id.to_be_bytes();
    let [hi, lo] = size.to_be_bytes();
    logon_frame([
        254,
        0xd0 | (mh & 15),
        ml,
        a,
        b,
        c,
        d,
        0xfc,
        space,
        hi,
        lo,
        0,
        0,
    ])
}

fn assign_frame(
    manufacturer_id: u16,
    decoder_id: u32,
    address: DccAddress,
) -> Vec<u8, DCC_MAX_PACKET_BYTES> {
    let [mh, ml] = manufacturer_id.to_be_bytes();
    let [d0, d1, d2, d3] = decoder_id.to_be_bytes();
    let [ah, al] = crate::logon::encode_address(address);
    logon_frame([
        254,
        0xe0 | (mh & 15),
        ml,
        d0,
        d1,
        d2,
        d3,
        LOGON_ASSIGN_TEMPORARY | ah,
        al,
        0,
        0,
    ])
}

fn function_group_frame(
    address: DccAddress,
    kind: FunctionGroupKind,
    bits: u8,
) -> Vec<u8, DCC_MAX_PACKET_BYTES> {
    let data = bits & kind.data_mask();
    match kind {
        FunctionGroupKind::G1 => address.encode_payload([0x80 | data]),
        FunctionGroupKind::G2a => address.encode_payload([0xB0 | data]),
        FunctionGroupKind::G2b => address.encode_payload([0xA0 | data]),
        FunctionGroupKind::G3 => address.encode_payload([0xDE, data]),
        FunctionGroupKind::G4 => address.encode_payload([0xDF, data]),
    }
}

/// CV instruction and data bytes for Direct Mode (NMRA S-9.2.2) or POM (S-9.2.1).
/// The zero-based CV address occupies the low two instruction bits and the
/// following byte; the prefix supplies the operation bits.
fn cv_payload(cv: u16, op_prefix: u8, value: u8) -> [u8; 3] {
    let [high, low] = (cv - 1).to_be_bytes();
    [op_prefix | (high & 0b11), low, value]
}

impl DccPacket {
    /// Address whose decoder may answer in the following RailCom cutout.
    #[must_use]
    pub const fn railcom_target_address(&self) -> Option<DccAddress> {
        match *self {
            Self::Speed28 { address, .. }
            | Self::Speed128 { address, .. }
            | Self::FunctionGroup { address, .. }
            | Self::EmergencyStop { address, .. }
            | Self::PomWriteByte { address, .. }
            | Self::PomReadByte { address, .. } => Some(address),
            Self::Idle
            | Self::Reset
            | Self::BroadcastStop
            | Self::BroadcastBinaryStateShort { .. }
            | Self::ProbeReadBlock(_)
            | Self::GetDataStart(_)
            | Self::ReadBlock { .. }
            | Self::WriteBlock { .. }
            | Self::SetDataEnd
            | Self::GetData { .. }
            | Self::LogonEnable { .. }
            | Self::LogonSelect { .. }
            | Self::LogonAssign { .. }
            | Self::ServiceModeVerifyByte { .. }
            | Self::ServiceModeWriteByte { .. } => None,
        }
    }

    /// Local capture identifier, carried alongside the waveform and omitted on the rails.
    #[must_use]
    pub const fn probe_id(self) -> Option<u32> {
        if let Self::ProbeReadBlock(id) | Self::GetDataStart(id) = self {
            Some(id)
        } else {
            None
        }
    }

    /// Logon command this packet carries, whose answer fills its cutout.
    #[must_use]
    pub const fn logon_command(&self) -> LogonCommand {
        match *self {
            Self::LogonEnable { .. } => LogonCommand::Enable,
            Self::LogonSelect { .. } => LogonCommand::Select,
            Self::LogonAssign { .. } => LogonCommand::Assign,
            Self::ReadBlock { .. } => LogonCommand::ReadBlock,
            Self::WriteBlock { .. } => LogonCommand::WriteBlock,
            Self::SetDataEnd => LogonCommand::SetDataEnd,
            Self::GetData { .. } => LogonCommand::GetData,
            Self::ProbeReadBlock(_)
            | Self::GetDataStart(_)
            | Self::Idle
            | Self::Reset
            | Self::Speed28 { .. }
            | Self::Speed128 { .. }
            | Self::FunctionGroup { .. }
            | Self::EmergencyStop { .. }
            | Self::BroadcastStop
            | Self::BroadcastBinaryStateShort { .. }
            | Self::ServiceModeVerifyByte { .. }
            | Self::ServiceModeWriteByte { .. }
            | Self::PomWriteByte { .. }
            | Self::PomReadByte { .. } => LogonCommand::None,
        }
    }

    #[inline]
    fn bool_mask(value: bool, mask: u8) -> u8 {
        if value { mask } else { 0 }
    }

    #[inline]
    fn direction_mask(direction: Direction, mask: u8) -> u8 {
        Self::bool_mask(direction == Direction::Forward, mask)
    }

    fn encode_speed28_instruction(direction: Direction, speed: NmraSpeed28) -> u8 {
        // Instruction format: 01DCSSSS (NMRA S-9.2 §2.3.2.3)
        0b0100_0000
            | Self::direction_mask(direction, 0b0010_0000)
            | encode_nmra_instruction_speed_bits(speed)
    }

    fn encode_speed128_data(direction: Direction, speed: NmraSpeed128) -> u8 {
        let raw = speed.value();
        let wire_speed = if raw == 0 { 0 } else { raw + 1 };
        Self::direction_mask(direction, 0x80) | (wire_speed & 0x7F)
    }

    fn encode_emergency_stop_instruction(direction: Direction) -> u8 {
        // E-stop per NMRA S-9.2: 01DC0001 with C=0, SSSS=0001
        0b0100_0001 | Self::direction_mask(direction, 0b0010_0000)
    }

    /// Helper function for tests - create an idle packet.
    #[cfg(test)]
    pub fn idle() -> Self {
        Self::Idle
    }

    /// Create a function group packet for `address`.
    ///
    /// `bits` are the group's data bits as laid out on the wire; bits outside
    /// `kind`'s data mask are dropped so equal packets compare equal.
    #[must_use]
    pub const fn function_group(address: DccAddress, kind: FunctionGroupKind, bits: u8) -> Self {
        Self::FunctionGroup {
            address,
            kind,
            bits: bits & kind.data_mask(),
        }
    }

    /// Create a 28-step speed packet.
    ///
    /// Returns `None` if speed > 29 (NMRA S-9.2 §2.3.2.3).
    pub fn speed_28step(address: DccAddress, speed: u8, direction: Direction) -> Option<Self> {
        Some(Self::Speed28 {
            address,
            direction,
            speed: NmraSpeed28::new(speed)?,
        })
    }

    /// Create a 128-step speed packet.
    ///
    /// Returns `None` if speed > 126 (NMRA S-9.2.1).
    pub fn speed_128step(address: DccAddress, speed: u8, direction: Direction) -> Option<Self> {
        Some(Self::Speed128 {
            address,
            direction,
            speed: NmraSpeed128::new(speed)?,
        })
    }

    /// Encode packet to bytes with checksum.
    ///
    /// Returns a vector containing the complete DCC packet payload bytes
    /// followed by the error detection checksum byte. Every variant encodes:
    /// speed, address and CV ranges are enforced by the field newtypes.
    #[must_use]
    pub fn to_bytes(&self) -> Vec<u8, DCC_MAX_PACKET_BYTES> {
        match *self {
            Self::Idle => Vec::from_array([0xFF, 0x00, 0xFF]),
            Self::Reset => Vec::from_array([0, 0, 0]),
            Self::Speed28 {
                address,
                direction,
                speed,
            } => address.encode_payload([Self::encode_speed28_instruction(direction, speed)]),
            // Advanced operations instruction 0x3F.
            Self::Speed128 {
                address,
                direction,
                speed,
            } => address.encode_payload([0x3F, Self::encode_speed128_data(direction, speed)]),
            Self::FunctionGroup {
                address,
                kind,
                bits,
            } => function_group_frame(address, kind, bits),
            Self::EmergencyStop { address, direction } => {
                address.encode_payload([Self::encode_emergency_stop_instruction(direction)])
            }
            Self::BroadcastStop => frame([
                0,
                Self::encode_emergency_stop_instruction(Direction::Forward),
                0,
            ]),
            Self::BroadcastBinaryStateShort { bin_addr, state } => {
                frame([0, 0xDD, Self::bool_mask(state, 0x80) | bin_addr.value(), 0])
            }
            Self::LogonEnable {
                group,
                command_station_id,
                session_id,
            } => {
                let [high, low] = command_station_id.to_be_bytes();
                frame([254, 0xFC | group.value(), high, low, session_id.value(), 0])
            }
            // RCN-218 6.3: ReadBlock of data space zero at the all-ones UID.
            Self::ProbeReadBlock(_) => {
                logon_frame([254, 0xDF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0, 0, 0])
            }
            Self::GetDataStart(_) | Self::GetData { start: true } => Vec::from_array([254, 0, 254]),
            Self::GetData { start: false } => Vec::from_array([254, 1, 255]),
            Self::ReadBlock {
                manufacturer_id,
                decoder_id,
                space,
            } => {
                let [mh, ml] = manufacturer_id.to_be_bytes();
                let [a, b, c, d] = decoder_id.to_be_bytes();
                logon_frame([254, 0xd0 | (mh & 15), ml, a, b, c, d, 0xfe, space, 0, 0])
            }
            Self::WriteBlock {
                manufacturer_id,
                decoder_id,
                space,
                size,
            } => write_block_frame(manufacturer_id, decoder_id, space, size),
            Self::SetDataEnd => frame([254, 3, 0]),
            Self::LogonSelect {
                manufacturer_id,
                decoder_id,
                subcommand,
            } => select_frame(manufacturer_id, decoder_id, subcommand),
            Self::LogonAssign {
                manufacturer_id,
                decoder_id,
                address,
            } => assign_frame(manufacturer_id, decoder_id, address),
            Self::ServiceModeVerifyByte { cv, value } => {
                let [high, low, data] = cv_payload(cv.value(), 0b0111_0100, value);
                frame([high, low, data, 0])
            }
            Self::ServiceModeWriteByte { cv, value } => {
                let [high, low, data] = cv_payload(cv.value(), 0b0111_1100, value);
                frame([high, low, data, 0])
            }
            Self::PomWriteByte { address, cv, value } => {
                address.encode_payload(cv_payload(cv.value(), 0b1110_1100, value))
            }
            Self::PomReadByte { address, cv } => {
                address.encode_payload(cv_payload(cv.value(), 0b1110_0100, 0))
            }
        }
    }
}

#[cfg(test)]
mod tests;
