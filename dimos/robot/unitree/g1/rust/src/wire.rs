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

//! The G1's DDS message layouts, as CDR: `unitree_hg` (rt/lowcmd, rt/lowstate) and `unitree_api` (rt/api/*/request, response).

use serde::{Deserialize, Serialize};
use serde_big_array::BigArray;

/// Motor slots in a unitree_hg LowCmd/LowState; the G1 29-DoF uses the first 29.
pub const MOTOR_SLOTS: usize = 35;

/// `unitree_hg::msg::dds_::MotorCmd_`.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorCmd {
    pub mode: u8,
    pub q: f32,
    pub dq: f32,
    pub tau: f32,
    pub kp: f32,
    pub kd: f32,
    pub reserve: u32,
}

/// `unitree_hg::msg::dds_::LowCmd_` on rt/lowcmd.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct LowCmd {
    pub mode_pr: u8,
    pub mode_machine: u8,
    #[serde(with = "BigArray")]
    pub motor_cmd: [MotorCmd; MOTOR_SLOTS],
    pub reserve: [u32; 4],
    pub crc: u32,
}

impl Default for LowCmd {
    fn default() -> Self {
        Self {
            mode_pr: 0,
            mode_machine: 0,
            motor_cmd: [MotorCmd::default(); MOTOR_SLOTS],
            reserve: [0; 4],
            crc: 0,
        }
    }
}

/// `unitree_hg::msg::dds_::IMUState_`: the pelvis IMU, quaternion w x y z.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuState {
    pub quaternion: [f32; 4],
    pub gyroscope: [f32; 3],
    pub accelerometer: [f32; 3],
    pub rpy: [f32; 3],
    pub temperature: i16,
}

/// `unitree_hg::msg::dds_::MotorState_`.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorState {
    pub mode: u8,
    pub q: f32,
    pub dq: f32,
    pub ddq: f32,
    pub tau_est: f32,
    pub temperature: [i16; 2],
    pub vol: f32,
    pub sensor: [u32; 2],
    pub motorstate: u32,
    pub reserve: [u32; 4],
}

/// `unitree_hg::msg::dds_::LowState_` on rt/lowstate (500 Hz, in every mode).
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct LowState {
    pub version: [u32; 2],
    pub mode_pr: u8,
    pub mode_machine: u8,
    pub tick: u32,
    pub imu_state: ImuState,
    #[serde(with = "BigArray")]
    pub motor_state: [MotorState; MOTOR_SLOTS],
    #[serde(with = "BigArray")]
    pub wireless_remote: [u8; 40],
    pub reserve: [u32; 4],
    pub crc: u32,
}

impl Default for LowState {
    fn default() -> Self {
        Self {
            version: [0; 2],
            mode_pr: 0,
            mode_machine: 0,
            tick: 0,
            imu_state: ImuState::default(),
            motor_state: [MotorState::default(); MOTOR_SLOTS],
            wireless_remote: [0; 40],
            reserve: [0; 4],
            crc: 0,
        }
    }
}

/// `unitree_api::msg::dds_::RequestIdentity_`: a call's id (the caller's choice, echoed back) and its api id.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, Default, PartialEq)]
pub struct RequestIdentity {
    pub id: i64,
    pub api_id: i64,
}

/// `unitree_api::msg::dds_::RequestHeader_`.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, Default, PartialEq)]
pub struct RequestHeader {
    // RequestLease_ and RequestPolicy_ inlined: CDR adds nothing for a nested struct
    pub identity: RequestIdentity,
    pub lease_id: i64,
    pub priority: i32,
    pub noreply: bool,
}

/// `unitree_api::msg::dds_::Request_`: a JSON parameter and an optional binary payload.
#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Request {
    pub header: RequestHeader,
    pub parameter: String,
    pub binary: Vec<u8>,
}

/// `unitree_api::msg::dds_::ResponseHeader_`: the request's identity and a status code (0 is success).
#[derive(Serialize, Deserialize, Clone, Copy, Debug, Default, PartialEq)]
pub struct ResponseHeader {
    pub identity: RequestIdentity,
    pub code: i32,
}

/// `unitree_api::msg::dds_::Response_`: JSON data and an optional binary payload.
#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Response {
    pub header: ResponseHeader,
    pub data: String,
    pub binary: Vec<u8>,
}

/// DDS type names, as Unitree's CycloneDDS participants register them.
pub const LOW_CMD_TYPE: &str = "unitree_hg::msg::dds_::LowCmd_";
pub const LOW_STATE_TYPE: &str = "unitree_hg::msg::dds_::LowState_";
pub const REQUEST_TYPE: &str = "unitree_api::msg::dds_::Request_";
pub const RESPONSE_TYPE: &str = "unitree_api::msg::dds_::Response_";

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use byteorder::LittleEndian;

    // Reference samples serialized by Unitree's own IDL classes (unitree_sdk2_python b7fec60 idl/, cyclonedds 0.10),
    // encapsulation header included; the generator is tests/reference_samples.py.
    const LOW_CMD: &str = include_str!("../tests/fixtures/lowcmd.hex");
    const LOW_STATE: &str = include_str!("../tests/fixtures/lowstate.hex");
    const REQUEST: &str = include_str!("../tests/fixtures/request.hex");
    const RESPONSE: &str = include_str!("../tests/fixtures/response.hex");

    pub(crate) fn unhex(hex: &str) -> Vec<u8> {
        let hex = hex.trim();
        (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect()
    }

    fn cdr<T: Serialize>(value: &T) -> Vec<u8> {
        rustdds::cdr_encoding::to_vec::<T, LittleEndian>(value).unwrap()
    }

    fn decode<T: serde::de::DeserializeOwned>(bytes: &[u8]) -> T {
        rustdds::cdr_encoding::from_bytes::<T, LittleEndian>(&bytes[4..])
            .unwrap()
            .0
    }

    /// Unitree pads the last field to 4 bytes; ours stops at the last byte written.
    fn same_up_to_padding(ours: &[u8], theirs: &[u8]) {
        assert!(theirs.len() >= ours.len() && theirs.len() - ours.len() < 4);
        assert_eq!(ours, &theirs[..ours.len()]);
        assert!(theirs[ours.len()..].iter().all(|b| *b == 0));
    }

    #[test]
    fn low_cmd_round_trips_unitree_bytes() {
        let bytes = unhex(LOW_CMD);
        let cmd: LowCmd = decode(&bytes);
        assert_eq!((cmd.mode_pr, cmd.mode_machine), (0, 5));
        assert_eq!(cmd.motor_cmd[3].kp, 63.0);
        assert_eq!(cmd.motor_cmd[34].mode, 1);
        assert_eq!(cmd.crc, 0xdc38_2598);
        same_up_to_padding(&cdr(&cmd), &bytes[4..]);
    }

    #[test]
    fn low_state_round_trips_unitree_bytes() {
        let bytes = unhex(LOW_STATE);
        let state: LowState = decode(&bytes);
        assert_eq!(state.tick, 123_456);
        assert_eq!(state.imu_state.quaternion, [0.9, 0.1, 0.2, 0.3]);
        assert_eq!(state.imu_state.accelerometer[2], 9.8);
        assert_eq!(state.imu_state.temperature, 40);
        assert_eq!(state.motor_state[10].q, 0.2 * 10.0);
        assert_eq!(state.motor_state[34].temperature, [30, 31]);
        same_up_to_padding(&cdr(&state), &bytes[4..]);
    }

    #[test]
    fn request_and_response_round_trip_unitree_bytes() {
        let bytes = unhex(REQUEST);
        let request: Request = decode(&bytes);
        assert_eq!(
            request.header.identity,
            RequestIdentity {
                id: 42,
                api_id: 7105
            }
        );
        assert!(!request.header.noreply);
        assert_eq!(
            request.parameter,
            r#"{"velocity": [0.3, 0.0, 0.1], "duration": 1.0}"#
        );
        same_up_to_padding(&cdr(&request), &bytes[4..]);

        let bytes = unhex(RESPONSE);
        let response: Response = decode(&bytes);
        assert_eq!(
            response.header.identity,
            RequestIdentity {
                id: 42,
                api_id: 7001
            }
        );
        assert_eq!(response.header.code, 0);
        assert_eq!(response.data, r#"{"data": 500}"#);
        same_up_to_padding(&cdr(&response), &bytes[4..]);
    }
}
