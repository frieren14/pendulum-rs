//! Wire protocol of the ACROME controller board (Raspberry Pi shield) in
//! "Pendulum" mode.
//!
//! Reverse-referenced from ACROME's official Python library
//! (`acrome` on PyPI, `acrome/controller.py`, class `Pendulum`, device id 0xBF)
//! and its unit tests, whose byte vectors are reproduced in the tests below.
//!
//! All frames: `0x55, <device id>, <payload...>, <CRC32/MPEG-2, little endian>`.
//!
//! * Command (host -> board, 9 bytes): `0x55 0xBF cfg motor:i16le crc:u32le`
//!   * `cfg` bit0 = motor driver enable, bit1 = reset cart (motor) encoder
//!   * `motor` = PWM duty in [-1000, 1000] of the 12 V supply
//! * Reply (board -> host, 10 bytes): `0x55 0xBF position:u16le encoder:u16le crc:u32le`
//!   * `position` = 12-bit absolute rod-angle reading (0..4095)
//!   * `encoder`  = cart quadrature encoder counter, 16-bit, wraps
//!
//! Every command frame produces exactly one reply frame. The board has no other
//! way to request a measurement, so a control loop does one exchange per tick.

pub const HEADER: u8 = 0x55;
pub const DEVID_PENDULUM: u8 = 0xBF;
pub const DEVID_PING: u8 = 0x00;
pub const DEVID_CONFIG: u8 = 0xFC;

pub const CFG_ENABLE: u8 = 1 << 0;
pub const CFG_RESET_ENCODER: u8 = 1 << 1;

pub const MOTOR_MAX: i16 = 1000;

pub const COMMAND_LEN: usize = 9;
pub const REPLY_LEN: usize = 10;
pub const PING_LEN: usize = 6;
pub const BOARD_INFO_REQ_LEN: usize = 11;
pub const BOARD_INFO_REPLY_LEN: usize = 19;

pub const CMD_NULL: u8 = 0;
pub const CMD_REBOOT: u8 = 1 << 0;
pub const CMD_BOOTLOADER: u8 = 1 << 1;

/// CRC-32/MPEG-2: poly 0x04C11DB7, init 0xFFFFFFFF, no reflection, no final xor.
/// This is what the STM32 hardware CRC unit computes and what `crccheck.Crc32Mpeg2` implements.
pub fn crc32_mpeg2(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= (b as u32) << 24;
        for _ in 0..8 {
            crc = if crc & 0x8000_0000 != 0 { (crc << 1) ^ 0x04C1_1DB7 } else { crc << 1 };
        }
    }
    crc
}

fn push_crc(buf: &mut Vec<u8>) {
    let c = crc32_mpeg2(buf);
    buf.extend_from_slice(&c.to_le_bytes());
}

/// True when the last four bytes are a valid CRC over the rest.
pub fn crc_ok(frame: &[u8]) -> bool {
    if frame.len() < 5 {
        return false;
    }
    let (body, crc) = frame.split_at(frame.len() - 4);
    crc32_mpeg2(body).to_le_bytes() == crc
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CommandFrame {
    pub enable: bool,
    pub reset_encoder: bool,
    /// PWM duty, clamped to [-1000, 1000] on encode.
    pub motor: i16,
}

impl CommandFrame {
    pub fn disabled() -> Self {
        Self::default()
    }

    pub fn encode(&self) -> [u8; COMMAND_LEN] {
        let mut cfg = 0u8;
        if self.enable {
            cfg |= CFG_ENABLE;
        }
        if self.reset_encoder {
            cfg |= CFG_RESET_ENCODER;
        }
        let m = self.motor.clamp(-MOTOR_MAX, MOTOR_MAX);
        let mut v = Vec::with_capacity(COMMAND_LEN);
        v.push(HEADER);
        v.push(DEVID_PENDULUM);
        v.push(cfg);
        v.extend_from_slice(&m.to_le_bytes());
        push_crc(&mut v);
        v.try_into().unwrap()
    }

    /// Parse a command frame (used by the board emulator).
    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != COMMAND_LEN || b[0] != HEADER || b[1] != DEVID_PENDULUM || !crc_ok(b) {
            return None;
        }
        Some(Self {
            enable: b[2] & CFG_ENABLE != 0,
            reset_encoder: b[2] & CFG_RESET_ENCODER != 0,
            motor: i16::from_le_bytes([b[3], b[4]]),
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ReplyFrame {
    /// Raw 12-bit rod-angle reading.
    pub position: u16,
    /// Raw 16-bit cart encoder counter.
    pub encoder: u16,
}

impl ReplyFrame {
    pub fn encode(&self) -> [u8; REPLY_LEN] {
        let mut v = Vec::with_capacity(REPLY_LEN);
        v.push(HEADER);
        v.push(DEVID_PENDULUM);
        v.extend_from_slice(&self.position.to_le_bytes());
        v.extend_from_slice(&self.encoder.to_le_bytes());
        push_crc(&mut v);
        v.try_into().unwrap()
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != REPLY_LEN || b[0] != HEADER || b[1] != DEVID_PENDULUM || !crc_ok(b) {
            return None;
        }
        Some(Self {
            position: u16::from_le_bytes([b[2], b[3]]),
            encoder: u16::from_le_bytes([b[4], b[5]]),
        })
    }
}

pub fn ping_frame() -> [u8; PING_LEN] {
    let mut v = vec![HEADER, DEVID_PING];
    push_crc(&mut v);
    v.try_into().unwrap()
}

pub fn board_info_request(cmd: u8) -> [u8; BOARD_INFO_REQ_LEN] {
    let mut v = vec![HEADER, DEVID_CONFIG, cmd, 0, 0, 0, 0];
    push_crc(&mut v);
    v.try_into().unwrap()
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct BoardInfo {
    pub software_version: String,
    pub hardware_version: String,
    pub status_flags: u8,
}

pub fn decode_board_info(r: &[u8]) -> Option<BoardInfo> {
    if r.len() != BOARD_INFO_REPLY_LEN || r[0] != HEADER || r[1] != DEVID_CONFIG || !crc_ok(r) {
        return None;
    }
    Some(BoardInfo {
        software_version: format!("{}.{}.{}", r[4], r[3], r[2]),
        hardware_version: format!("{}.{}.{}", r[8], r[7], r[6]),
        status_flags: r[10],
    })
}

/// Board-info reply as the emulator produces it (layout from the Python parser).
pub fn encode_board_info(sw: [u8; 3], hw: [u8; 3], flags: u8) -> [u8; BOARD_INFO_REPLY_LEN] {
    // bytes 2..5 = sw (patch, minor, major), 5 = pad, 6..9 = hw (patch, minor, major), 10 = flags
    let mut v = vec![HEADER, DEVID_CONFIG, sw[2], sw[1], sw[0], 0, hw[2], hw[1], hw[0], 0, flags, 0, 0, 0, 0];
    push_crc(&mut v);
    v.try_into().unwrap()
}

#[cfg(test)]
mod tests {
    use super::*;

    // Vectors from acrome python-library tests/test_pendulum.py
    #[test]
    fn command_vector_from_acrome_tests() {
        let f = CommandFrame { enable: true, reset_encoder: true, motor: 500 };
        assert_eq!(f.encode(), [0x55, 0xBF, 0x03, 0xF4, 0x01, 0x98, 0xB2, 0x36, 0x45]);
        assert_eq!(CommandFrame::decode(&f.encode()), Some(f));
    }

    #[test]
    fn reply_vector_from_acrome_tests() {
        let b = [0x55, 0xBF, 0xF7, 0x0B, 0x64, 0x06, 0xD3, 0xE7, 0x7E, 0x58];
        let r = ReplyFrame::decode(&b).unwrap();
        assert_eq!(r.position, 3063);
        assert_eq!(r.encoder, 1636);
        assert_eq!(r.encode(), b);
    }

    #[test]
    fn ping_and_config_vectors() {
        assert_eq!(ping_frame(), [0x55, 0x0, 0x57, 0x73, 0x9D, 0xC6]);
        assert_eq!(
            board_info_request(CMD_NULL),
            [0x55, 0xFC, 0x0, 0x0, 0x0, 0x0, 0x0, 0x2E, 0x26, 0x98, 0x9B]
        );
        assert_eq!(
            board_info_request(CMD_REBOOT),
            [0x55, 0xFC, 0x1, 0x0, 0x0, 0x0, 0x0, 0xA3, 0x41, 0x95, 0xD2]
        );
        assert_eq!(
            board_info_request(CMD_BOOTLOADER),
            [0x55, 0xFC, 0x2, 0x0, 0x0, 0x0, 0x0, 0x34, 0xE9, 0x82, 0x9]
        );
    }

    #[test]
    fn board_info_vector() {
        let r = [0x55, 0xFC, 0x0, 0x1, 0x0, 0x0, 0x0, 0x1, 0x1, 0x0, 0x15, 0x0, 0x0, 0x0, 0x0, 0xF1, 0x79, 0xD6, 0x6F];
        let bi = decode_board_info(&r).unwrap();
        assert_eq!(bi.software_version, "0.1.0");
        assert_eq!(bi.hardware_version, "1.1.0");
        assert_eq!(bi.status_flags, 0x15);
    }

    #[test]
    fn corrupted_frame_rejected() {
        let mut b = ReplyFrame { position: 1, encoder: 2 }.encode();
        b[3] ^= 0x10;
        assert!(ReplyFrame::decode(&b).is_none());
    }

    #[test]
    fn motor_clamped() {
        let f = CommandFrame { enable: true, reset_encoder: false, motor: 5000 };
        assert_eq!(CommandFrame::decode(&f.encode()).unwrap().motor, 1000);
    }
}
