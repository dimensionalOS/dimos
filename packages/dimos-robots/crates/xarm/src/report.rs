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

//! The reports the controller pushes once connected, as UFACTORY's SDK reads them (xarm/x3/base.py): the real-time report (port 30003) with every joint's angle and torque, and the rich report (port 30002) with the error and warning codes and every joint's speed.

use std::io::{self, Read};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

use crate::arm::JOINT_SLOTS;
use crate::protocol;

/// The real-time report's port: angles, pose and torques (__handle_report_real).
pub const REAL_PORT: u16 = 30003;
/// The rich report's port: the normal report's codes, then speeds and more (__handle_report_normal, __handle_report_rich).
pub const RICH_PORT: u16 = 30002;

/// Where each field starts in a report, its u32 length included.
const ANGLES: usize = 7;
const TORQUES: usize = 59;
const ERROR_CODE: usize = 89;
const WARNING_CODE: usize = 90;
/// The rich report's speeds: the tool's, then each joint's.
const JOINT_SPEEDS: usize = 256;

/// Every joint's angle (rad) and torque (Nm), seven of each (unused joints 0).
#[derive(Debug, Clone, PartialEq)]
pub struct RealReport {
    pub angles: Vec<f64>,
    pub torques: Vec<f64>,
}

/// The controller's error and warning codes (0 for none) and every joint's speed (rad/s).
#[derive(Debug, Clone, PartialEq)]
pub struct RichReport {
    pub error: u8,
    pub warning: u8,
    pub speeds: Vec<f64>,
}

fn joint_values(frame: &[u8], start: usize) -> Option<Vec<f64>> {
    frame
        .get(start..start + 4 * JOINT_SLOTS)
        .map(protocol::read_f32s)
}

pub fn real(frame: &[u8]) -> Option<RealReport> {
    Some(RealReport {
        angles: joint_values(frame, ANGLES)?,
        torques: joint_values(frame, TORQUES)?,
    })
}

pub fn rich(frame: &[u8]) -> Option<RichReport> {
    Some(RichReport {
        error: *frame.get(ERROR_CODE)?,
        warning: *frame.get(WARNING_CODE)?,
        speeds: joint_values(frame, JOINT_SPEEDS)?,
    })
}

/// One report off the stream: its big-endian u32 length counts itself.
pub fn read_frame(stream: &mut impl Read) -> io::Result<Vec<u8>> {
    let mut length = [0; 4];
    stream.read_exact(&mut length)?;
    let total = u32::from_be_bytes(length) as usize;
    if total < length.len() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("a report {total} bytes long"),
        ));
    }
    let mut frame = length.to_vec();
    frame.resize(total, 0);
    stream.read_exact(&mut frame[length.len()..])?;
    Ok(frame)
}

/// Hand each report on `stream` that `parse` reads to `deliver`, until `deliver` refuses one or the stream ends.
pub fn follow<T>(
    mut stream: impl Read,
    parse: fn(&[u8]) -> Option<T>,
    mut deliver: impl FnMut(T) -> bool,
) -> io::Result<()> {
    loop {
        let frame = read_frame(&mut stream)?;
        let report = parse(&frame).ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("a report too short to read ({} bytes)", frame.len()),
            )
        })?;
        if !deliver(report) {
            return Ok(());
        }
    }
}

/// Connect to the report `port` on `host`; a report not arriving within `silence` ends the stream.
pub fn connect(
    host: &str,
    port: u16,
    timeout: Duration,
    silence: Duration,
) -> io::Result<TcpStream> {
    let addr = (host, port).to_socket_addrs()?.next().ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::NotFound,
            format!("{host} resolves to no address"),
        )
    })?;
    let stream = TcpStream::connect_timeout(&addr, timeout)?;
    stream.set_read_timeout(Some(silence))?;
    Ok(stream)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A report `total` bytes long with `fields` (start, bytes) written in.
    fn frame(total: usize, fields: &[(usize, Vec<u8>)]) -> Vec<u8> {
        let mut frame = vec![0; total];
        frame[..4].copy_from_slice(&(total as u32).to_be_bytes());
        for (start, bytes) in fields {
            frame[*start..start + bytes.len()].copy_from_slice(bytes);
        }
        frame
    }

    fn sevens(first: f64) -> Vec<f64> {
        (0..7).map(|i| first + i as f64).collect()
    }

    #[test]
    fn real_report_reads_angles_and_torques() {
        let bytes = frame(
            87,
            &[
                (7, protocol::f32s(sevens(1.0))),
                (59, protocol::f32s(sevens(10.0))),
            ],
        );
        let report = real(&bytes).unwrap();
        assert_eq!(report.angles, sevens(1.0));
        assert_eq!(report.torques, sevens(10.0));
        assert!(real(&bytes[..80]).is_none());
    }

    #[test]
    fn rich_report_reads_codes_and_joint_speeds() {
        let mut speeds = vec![99.0];
        speeds.extend(sevens(0.5));
        let bytes = frame(300, &[(89, vec![22, 3]), (252, protocol::f32s(speeds))]);
        let report = rich(&bytes).unwrap();
        assert_eq!((report.error, report.warning), (22, 3));
        assert_eq!(report.speeds, sevens(0.5));
        // An older controller's rich report stops before the speeds.
        assert!(rich(&bytes[..245]).is_none());
    }

    #[test]
    fn reports_are_split_by_their_length() {
        let one = frame(87, &[(7, protocol::f32s(sevens(1.0)))]);
        let two = frame(90, &[(7, protocol::f32s(sevens(2.0)))]);
        let stream: Vec<u8> = one.iter().chain(&two).copied().collect();
        let mut angles = Vec::new();
        let ended = follow(stream.as_slice(), real, |report| {
            angles.push(report.angles[0]);
            true
        });
        assert_eq!(angles, vec![1.0, 2.0]);
        assert_eq!(ended.unwrap_err().kind(), io::ErrorKind::UnexpectedEof);
    }
}
