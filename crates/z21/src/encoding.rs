use dcc_protocol::function_groups::group_bits;
use dcc_protocol::{DccAddress, Direction, FunctionGroupKind, PomCv, SpeedFormat};

use super::wire::*;
use super::{CentralState, LocoInfo};

fn output_with_capacity<const LEN: usize>(out: &mut [u8]) -> Option<&mut [u8]> {
    out.get_mut(..LEN)
}

/// Encode `LAN_X_LOCO_INFO` into `out`.
///
/// Returns `None` when `out` is shorter than 14 bytes.
///
/// Wire format per spec §4.4:
/// ```text
/// [DataLen:2][Header:0x0040:2][XH:0xEF]
/// [DB0:AdrH][DB1:AdrL][DB2:0000BKKK][DB3:RVVVVVVV]
/// [DB4:0DSLFGHJ][DB5:F5-F12][DB6:F13-F20][DB7:F21-F28][XCS]
/// ```
/// KKK: 0=14-step, 2=28-step, 4=128-step.  DB4: L=F0, F=F4, G=F3, H=F2, J=F1.
/// Total: 14 bytes.
pub fn encode_loco_info(state: &LocoInfo, out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 14;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_LOCO_INFO;

    // DB0, DB1: address
    write_loco_address_be(state.address, out, 5);

    // DB2: 0000BKKK, B=0 (not busy), KKK=speed steps format
    let kkk: u8 = match state.speed.format() {
        SpeedFormat::Speed28 => 2,
        SpeedFormat::Speed128 => 4,
    };
    out[7] = kkk;

    // DB3: RVVVVVVV, direction and speed, encoded in the native format
    let wire_speed: u8 = match state.speed.format() {
        SpeedFormat::Speed128 => speed128_logical_to_wire(state.speed.value()),
        SpeedFormat::Speed28 => logical_to_z21_wire(state.speed.value()).unwrap_or(0),
    };
    let dir_bit: u8 = if state.direction == Direction::Forward {
        0x80
    } else {
        0x00
    };
    out[8] = dir_bit | (wire_speed & 0x7F);

    // The function bytes share the DCC function-group layouts.
    let group = |kind| group_bits(state.functions, kind);
    // DB4: 0DSLFGHJ, D=double traction(0), S=smartsearch(0), L=F0, F=F4,
    // G=F3, H=F2, J=F1: exactly the group-one data bits.
    out[9] = group(FunctionGroupKind::G1);
    // DB5: F5(bit0)..F12(bit7)
    out[10] = group(FunctionGroupKind::G2a) | (group(FunctionGroupKind::G2b) << 4);
    // DB6: F13(bit0)..F20(bit7)
    out[11] = group(FunctionGroupKind::G3);
    // DB7: F21(bit0)..F28(bit7)
    out[12] = group(FunctionGroupKind::G4);

    // XBus checksum: XOR of bytes [4..13)
    write_xbus_checksum(out, 4, 9);

    Some(LEN)
}

/// Encode `LAN_X_BC_TRACK_POWER_ON` or `LAN_X_BC_TRACK_POWER_OFF` into `out`.
/// Returns `None` if `out` is shorter than 7 bytes.
pub fn encode_bc_track_power(on: bool, out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 7;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_TRACK_POWER;
    if on {
        out[5] = RESP_DB0_POWER_ON;
    } else {
        out[5] = RESP_DB0_POWER_OFF;
    }
    write_xbus_checksum(out, 4, 2);
    Some(LEN)
}

/// Encode `LAN_X_BC_TRACK_SHORT_CIRCUIT` into `out`: `07 00 40 00 61 08 69`
/// (§2.10).
///
/// Returns `None` if `out` is shorter than 7 bytes.
pub fn encode_bc_track_short_circuit(out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 7;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_TRACK_POWER;
    out[5] = RESP_DB0_SHORT_CIRCUIT;
    write_xbus_checksum(out, 4, 2);
    Some(LEN)
}

/// Encode `LAN_X_BC_STOPPED` into `out`: `07 00 40 00 81 00 81` (§2.14).
///
/// Returns `None` if `out` is shorter than 7 bytes.
pub fn encode_bc_stopped(out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 7;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_BC_STOPPED;
    out[5] = 0x00;
    write_xbus_checksum(out, 4, 2);
    Some(LEN)
}

/// Encode `LAN_X_UNKNOWN_COMMAND` into `out`.
///
/// Returns `None` if `out` is shorter than 7 bytes.
pub fn encode_unknown_command(out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 7;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_TRACK_POWER;
    out[5] = RESP_DB0_UNKNOWN_COMMAND;
    write_xbus_checksum(out, 4, 2);
    Some(LEN)
}

/// Encode `LAN_X_CV_RESULT` into `out`.
///
/// Returns `None` if `out` is too short.
pub fn encode_cv_result(cv: PomCv, value: u8, out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 10;
    let wire_cv = cv_to_wire(cv);
    let out = output_with_capacity::<LEN>(out)?;

    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_CV_RESULT;
    out[5] = RESP_DB0_CV_RESULT;
    out[6] = ((wire_cv >> 8) & 0x03) as u8;
    out[7] = (wire_cv & 0xFF) as u8;
    out[8] = value;
    write_xbus_checksum(out, 4, 5);
    Some(LEN)
}

/// Encode `LAN_X_CV_NACK` into `out`.
///
/// Returns `None` if `out` is shorter than 7 bytes.
pub fn encode_cv_nack(out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 7;
    let out = output_with_capacity::<LEN>(out)?;

    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_TRACK_POWER;
    out[5] = RESP_DB0_CV_NACK;
    write_xbus_checksum(out, 4, 2);
    Some(LEN)
}

/// Encode `LAN_X_TURNOUT_INFO` into `out`.
///
/// Returns `None` if `out` is shorter than 9 bytes.
///
/// XBus reply, header=0x0040, X-Header=0x43 (same byte as request).
/// DB2=0x00 means state unknown, since there is no accessory decoder support.
/// Spec section: Z21 LAN Protocol v1.13, accessory decoder chapter.
pub fn encode_turnout_info(address: u16, out: &mut [u8]) -> Option<usize> {
    // [DataLen:2][Header=0x0040:2][0x43][AddrH][AddrL][DB2=0x00][XCS]
    const LEN: usize = 9;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = XHEADER_TURNOUT_INFO;
    out[5] = (address >> 8) as u8;
    out[6] = (address & 0xFF) as u8;
    out[7] = 0x00; // state: unknown
    write_xbus_checksum(out, 4, 4);
    Some(LEN)
}

/// Encode `LAN_SERIAL_NUMBER` into `out`.
///
/// Returns `None` if `out` is shorter than 8 bytes.
pub fn encode_serial_number(serial: u32, out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 8;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, RESP_GET_SERIAL_NUMBER);
    write_u32_le(out, 4, serial);
    Some(LEN)
}

/// Encode `LAN_X_GET_VERSION` reply into `out`.
///
/// Returns `None` if `out` is shorter than 9 bytes.
///
/// Per spec §2.3: XBus reply, header=0x0040, X-Header=0x63.
/// DB0=0x21 (echo), DB1=XBUS_VER=0x30 (V3.0), DB2=CMDST_ID=0x12 (Z21 family).
pub fn encode_xbus_version(out: &mut [u8]) -> Option<usize> {
    // [DataLen:2][Header=0x0040:2][0x63][0x21][0x30][0x12][XCS]
    const LEN: usize = 9;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_VERSION;
    out[5] = DB0_GET_XBUS_VERSION; // DB0 echo
    out[6] = XBUS_VERSION;
    out[7] = CMDST_ID;
    write_xbus_checksum(out, 4, 4);
    Some(LEN)
}

/// Encode `LAN_X_GET_FIRMWARE_VERSION` reply into `out`.
///
/// Returns `None` if `out` is shorter than 9 bytes.
///
/// Spec §2.15: XBus reply, header=0x0040, X-Header=0xF3, DB0=0x0A,
/// DB1/DB2 contain the BCD firmware version. `FW_VERSION=0x00000140` is reported as 1.40.
pub fn encode_firmware_version(out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 9;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_FIRMWARE_VERSION;
    out[5] = DB0_GET_FIRMWARE_VERSION;
    out[6] = ((FW_VERSION >> 8) & 0xFF) as u8;
    out[7] = (FW_VERSION & 0xFF) as u8;
    write_xbus_checksum(out, 4, 4);
    Some(LEN)
}

/// Encode `LAN_GET_CODE` response into `out`.
///
/// Returns `None` if `out` is shorter than 5 bytes.
///
/// Code=0x00 means no feature restrictions, so all Z21 functionality available.
pub fn encode_code(out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 5;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, RESP_GET_CODE);
    out[4] = 0x00; // no feature lock
    Some(LEN)
}

/// Encode `LAN_GET_HWINFO` response into `out`.
///
/// Returns `None` if `out` is shorter than 12 bytes.
///
/// Reports HW_TYPE = 0x00000200 (Z21 black, full-featured) so the app enables
/// all controls. FW_VERSION = 1.40 (consistent with `encode_xbus_version`).
pub fn encode_hwinfo(out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 12;
    let out = output_with_capacity::<LEN>(out)?;
    // The protocol echoes the request header in the reply.
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_GET_HWINFO);
    write_u32_le(out, 4, HW_TYPE);
    write_u32_le(out, 8, FW_VERSION);
    Some(LEN)
}

/// Encode `LAN_X_STATUS_CHANGED` into `out`.
///
/// Returns `None` if `out` is shorter than 8 bytes.
///
/// Per spec §2.12: XBus reply, header=0x0040, X-Header=0x62, DB0=0x22, DB1=Status, XCS.
/// Bitmask: bit0=EmergencyStop, bit1=TrackVoltageOff, bit2=ShortCircuit, bit5=ProgrammingMode.
///
/// Bit2 follows `state.short_circuit`, as in [`encode_system_state`]: the
/// Z21 app renders its short-circuit notice from this reply.
pub fn encode_status(state: CentralState, out: &mut [u8]) -> Option<usize> {
    // [DataLen:2][Header=0x0040:2][0x62][0x22][Status][XCS]
    const LEN: usize = 8;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, HEADER_XBUS);
    out[4] = RESP_XH_STATUS_CHANGED;
    out[5] = RESP_DB0_STATUS_CHANGED;
    let mut status: u8 = 0;
    if state.estop {
        status |= CS_EMERGENCY_STOP;
    }
    if !state.track_on {
        status |= CS_TRACK_VOLTAGE_OFF;
    }
    if state.short_circuit {
        status |= CS_SHORT_CIRCUIT;
    }
    out[6] = status;
    write_xbus_checksum(out, 4, 3);
    Some(LEN)
}

/// Encode `LAN_SYSTEMSTATE_DATACHANGED` (0x0084) into `out`.
///
/// Returns `None` if `out` is shorter than 20 bytes.
///
/// Layout (Z21 spec §2.2):
///   [4-5]  MainCurrent         i16 mA  (we report 0, no live ADC path here)
///   [6-7]  ProgCurrent         i16 mA
///   [8-9]  FilteredMainCurrent i16 mA
///   [10-11] Temperature        i16 °C  (nominal 25)
///   [12-13] SupplyVoltage      u16 mV  (nominal 18 V)
///   [14-15] VCCVoltage         u16 mV  (nominal 3.3 V)
///   \[16\]   CentralState: bit0=EmergencyStop, bit1=TrackVoltageOff, bit2=ShortCircuit
///   \[17\]   CentralStateEx (0)
///   [18-19] reserved
pub fn encode_system_state(state: CentralState, out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 20;
    let out = output_with_capacity::<LEN>(out)?;
    write_frame_header(out, u16::try_from(LEN).ok()?, RESP_SYSTEMSTATE);
    // MainCurrent, ProgCurrent, FilteredMainCurrent are all 0 (no ADC)
    out[4] = 0;
    out[5] = 0;
    out[6] = 0;
    out[7] = 0;
    out[8] = 0;
    out[9] = 0;
    // Temperature: 25 °C
    out[10] = 25;
    out[11] = 0;
    // SupplyVoltage: 18000 mV
    write_u16_le(out, 12, 18000);
    // VCCVoltage: 3300 mV
    write_u16_le(out, 14, 3300);
    // CentralState: bit0=EmergencyStop, bit1=TrackVoltageOff, bit2=ShortCircuit
    let mut cs: u8 = 0;
    if state.estop {
        cs |= CS_EMERGENCY_STOP;
    }
    if !state.track_on {
        cs |= CS_TRACK_VOLTAGE_OFF;
    }
    if state.short_circuit {
        cs |= CS_SHORT_CIRCUIT;
    }
    out[16] = cs;
    out[17] = 0; // CentralStateEx
    out[18] = 0;
    out[19] = 0;
    Some(LEN)
}

/// Encode `LAN_GET_LOCOMODE` reply. Mode 0 means DCC output format.
pub fn encode_loco_mode(address: DccAddress, out: &mut [u8]) -> Option<usize> {
    const LEN: usize = 7;
    let out = output_with_capacity::<LEN>(out)?;

    write_frame_header(out, u16::try_from(LEN).ok()?, RESP_LOCOMODE);
    // A plain big-endian number, without the X-Bus flag bits (§3.1).
    out[4..6].copy_from_slice(&address.value().to_be_bytes());
    out[6] = LOCO_MODE_DCC;
    Some(LEN)
}

/// Encode `LAN_RAILCOM_DATACHANGED`.
///
/// This is the Z21 LAN-level RailCom cache response, not the NMRA RailCom UART payload.
/// The address and counters are enough for apps that poll whether a loco has RailCom data.
pub fn encode_railcom_data(
    address: DccAddress,
    receive_counter: u32,
    error_counter: u16,
    out: &mut [u8],
) -> Option<usize> {
    const LEN: usize = 17;
    let out = output_with_capacity::<LEN>(out)?;

    write_frame_header(out, u16::try_from(LEN).ok()?, RESP_RAILCOM_DATACHANGED);
    write_u16_le(out, 4, address.value());
    write_u32_le(out, 6, receive_counter);
    write_u16_le(out, 10, error_counter);
    out[12] = 0; // reserved
    out[13] = 0; // no speed/QoS options available yet
    out[14] = 0; // speed
    out[15] = 0; // QoS
    out[16] = 0; // reserved
    Some(LEN)
}
