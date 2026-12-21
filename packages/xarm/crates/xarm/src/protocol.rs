// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! The xArm controller's command protocol on TCP 502, as UFACTORY's xArm-Python-SDK 1.17 speaks it (core/wrapper/uxbus_cmd_tcp.py): Modbus-TCP framing with protocol id 2, the register as the unit id, u16s big-endian and f32s little-endian.

use std::io::{self, Read};

/// The controller's command port.
pub const PORT: u16 = 502;
/// The SDK's private protocol id (standard Modbus-TCP is 0).
const PROTOCOL: u16 = 0x0002;

/// The registers this driver uses (x_config.py's UxbusReg).
pub mod reg {
    pub const GET_VERSION: u8 = 1;
    pub const MOTION_EN: u8 = 11;
    pub const SET_STATE: u8 = 12;
    pub const GET_ERROR: u8 = 15;
    pub const CLEAN_ERR: u8 = 16;
    pub const CLEAN_WAR: u8 = 17;
    pub const SET_MODE: u8 = 19;
    pub const MOVE_SERVOJ: u8 = 29;
    pub const GET_JOINT_POS: u8 = 42;
    pub const VC_SET_JOINTV: u8 = 81;
    pub const RS485_RTU: u8 = 124;
    pub const TGPIO_R16B: u8 = 128;
}

/// One request: transaction id, protocol, length (register + params), register, params.
pub fn request(transaction: u16, register: u8, params: &[u8]) -> Vec<u8> {
    let mut frame = Vec::new();
    frame.extend_from_slice(&transaction.to_be_bytes());
    frame.extend_from_slice(&PROTOCOL.to_be_bytes());
    frame.extend_from_slice(&((params.len() + 1) as u16).to_be_bytes());
    frame.push(register);
    frame.extend_from_slice(params);
    frame
}

/// One reply: the register it answers, the controller's status byte, and the data after it.
#[derive(Debug, Clone, PartialEq)]
pub struct Reply {
    pub transaction: u16,
    pub register: u8,
    pub status: u8,
    pub data: Vec<u8>,
}

impl Reply {
    /// The controller has an error it has not cleared.
    pub fn has_error(&self) -> bool {
        self.status & 0x40 != 0
    }

    /// The controller has a warning it has not cleared.
    pub fn has_warning(&self) -> bool {
        self.status & 0x20 != 0
    }

    /// The arm is stopped (an error, or a stop from outside), so it takes no motion.
    pub fn not_ready(&self) -> bool {
        self.status & 0x10 != 0
    }

    /// The controller refused the request as invalid.
    pub fn invalid(&self) -> bool {
        self.status & 0x08 != 0
    }
}

/// Read one reply frame off `stream`.
pub fn read_reply(stream: &mut impl Read) -> io::Result<Reply> {
    let mut header = [0u8; 6];
    stream.read_exact(&mut header)?;
    let protocol = u16::from_be_bytes([header[2], header[3]]);
    if protocol != PROTOCOL {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("reply with protocol id {protocol}, expected {PROTOCOL}"),
        ));
    }
    let length = u16::from_be_bytes([header[4], header[5]]) as usize;
    if length < 2 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("reply {length} bytes long, too short for a register and a status"),
        ));
    }
    let mut body = vec![0u8; length];
    stream.read_exact(&mut body)?;
    Ok(Reply {
        transaction: u16::from_be_bytes([header[0], header[1]]),
        register: body[0],
        status: body[1],
        data: body[2..].to_vec(),
    })
}

/// `values` as little-endian f32s.
pub fn f32s(values: impl IntoIterator<Item = f64>) -> Vec<u8> {
    values
        .into_iter()
        .flat_map(|v| (v as f32).to_le_bytes())
        .collect()
}

/// Little-endian f32s out of `data`, as f64s.
pub fn read_f32s(data: &[u8]) -> Vec<f64> {
    data.as_chunks::<4>()
        .0
        .iter()
        .map(|c| f32::from_le_bytes(*c) as f64)
        .collect()
}

/// The arm's identity and firmware, from GET_VERSION's text: "axis,type,sn,box,... vX.Y.Z".
#[derive(Debug, Clone, PartialEq)]
pub struct Version {
    pub axis: u32,
    pub device_type: u32,
    pub firmware: (u32, u32, u32),
}

/// Parse GET_VERSION's text as the SDK does (base.py's version regex).
pub fn parse_version(text: &str) -> Option<Version> {
    let fields: Vec<&str> = text.splitn(5, ',').collect();
    if fields.len() < 5 {
        return None;
    }
    let axis = fields[0]
        .trim()
        .chars()
        .rev()
        .take_while(char::is_ascii_digit)
        .collect::<String>();
    let axis: u32 = axis.chars().rev().collect::<String>().parse().ok()?;
    let device_type: u32 = fields[1].trim().parse().ok()?;
    // The last "X.Y.Z" in the text.
    let firmware = text
        .split(|c: char| !(c.is_ascii_digit() || c == '.'))
        .filter_map(|word| {
            let parts: Vec<u32> = word
                .split('.')
                .map(str::parse)
                .collect::<Result<_, _>>()
                .ok()?;
            match parts[..] {
                [major, minor, patch] => Some((major, minor, patch)),
                _ => None,
            }
        })
        .next_back()?;
    Some(Version {
        axis,
        device_type,
        firmware,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_matches_the_sdk_framing() {
        // set_state(0) as transaction 1: 00 01 | 00 02 | 00 02 | 0c | 00
        assert_eq!(
            request(1, reg::SET_STATE, &[0]),
            vec![0, 1, 0, 2, 0, 2, reg::SET_STATE, 0]
        );
    }

    #[test]
    fn reply_reads_status_and_data() {
        let frame = [0, 7, 0, 2, 0, 4, reg::GET_ERROR, 0x40, 22, 0];
        let reply = read_reply(&mut &frame[..]).unwrap();
        assert_eq!(reply.transaction, 7);
        assert_eq!(reply.register, reg::GET_ERROR);
        assert!(reply.has_error());
        assert!(!reply.not_ready());
        assert_eq!(reply.data, vec![22, 0]);
    }

    #[test]
    fn reply_with_another_protocol_is_refused() {
        let frame = [0, 1, 0, 0, 0, 2, 1, 0];
        assert!(read_reply(&mut &frame[..]).is_err());
    }

    #[test]
    fn f32s_round_trip() {
        let bytes = f32s([1.5, -0.25]);
        assert_eq!(bytes.len(), 8);
        assert_eq!(read_f32s(&bytes), vec![1.5, -0.25]);
    }

    #[test]
    fn version_text_parses() {
        let version = parse_version("6,1,XI1304C2203F12,DL1301C2202Z15,v2.3.5").unwrap();
        assert_eq!(version.axis, 6);
        assert_eq!(version.device_type, 1);
        assert_eq!(version.firmware, (2, 3, 5));
        assert!(parse_version("no commas here").is_none());
    }
}
