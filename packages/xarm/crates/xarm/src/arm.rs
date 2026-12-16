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

//! One xArm controller over its command port: the calls the SDK's XArmAPI makes for joint servoing, joint jogging, errors and the xArm Gripper, each answered before the next is sent.

use std::fmt;
use std::io::{self, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs};
use std::time::Duration;

use crate::protocol::{self, reg, Reply, Version};

/// The SDK's set_servo_angle_j defaults (20 deg/s, 500 deg/s^2, no move time): the controller ignores them (the SDK calls them "reserved") but the call carries them.
const SERVO_SPEED: f64 = 0.349_065_850_398_865_9;
const SERVO_ACC: f64 = 8.726_646_259_971_648;

/// motion_enable's axis id for every joint.
const ALL_AXES: u8 = 8;

/// The robot-side RS-485 (tool connector) and the xArm Gripper's id on it.
const TOOL_RS485: u8 = 9;
const GRIPPER_ID: u8 = 8;
/// The tool port's baud rate register, its table of rates, and the gripper's rate (2 Mbaud).
const TOOL_BAUD_REGISTER: u16 = 0x0A0B;
const BAUDRATES: [u32; 13] = [
    4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600, 1_000_000, 1_500_000,
    2_000_000, 2_500_000,
];
const GRIPPER_BAUD: u32 = 2_000_000;
/// The gripper's registers: enable, target and current position (pulses, 850 open to 0 closed).
const GRIPPER_ENABLE: u16 = 0x0100;
const GRIPPER_TARGET: u16 = 0x0700;
const GRIPPER_POSITION: u16 = 0x0702;

/// The controller always carries seven joints; a six-joint arm's seventh is 0.
pub(crate) const JOINT_SLOTS: usize = 7;

/// The controller's modes and states this driver uses.
pub const MODE_SERVO: u8 = 1;
pub const MODE_VELOCITY: u8 = 4;
pub const STATE_READY: u8 = 0;
pub const STATE_STOPPED: u8 = 4;

/// Why a call failed; the message says which call and what the arm answered.
#[derive(Debug)]
pub enum ArmError {
    /// The connection failed or timed out.
    Io(String, io::Error),
    /// The arm answered, but refused.
    Refused(String),
    /// The arm is stopped (an error, or a stop from outside dimos) and takes no motion.
    NotReady(String),
}

impl fmt::Display for ArmError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ArmError::Io(call, err) => write!(f, "{call}: {err}"),
            ArmError::Refused(why) | ArmError::NotReady(why) => f.write_str(why),
        }
    }
}

impl std::error::Error for ArmError {}

/// What the arm reported after the last reply: an error, a warning, or neither.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Flags {
    pub error: bool,
    pub warning: bool,
}

/// The joints' positions (rad), speeds (rad/s) and torques (Nm), seven of each (unused joints 0).
#[derive(Debug, Clone, PartialEq)]
pub struct JointStates {
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
}

/// How long to wait for the controller: to connect, to answer, and to turn the motors on.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    pub connect: Duration,
    pub reply: Duration,
    pub enable: Duration,
}

pub struct Arm {
    stream: TcpStream,
    timeouts: Timeouts,
    transaction: u16,
    flags: Flags,
}

impl Arm {
    /// Connect to the controller at `host` (its command port).
    pub fn connect(host: &str, timeouts: Timeouts) -> Result<Arm, ArmError> {
        let addr: SocketAddr = (host, protocol::PORT)
            .to_socket_addrs()
            .map_err(|e| ArmError::Io(format!("resolve {host}"), e))?
            .next()
            .ok_or_else(|| ArmError::Refused(format!("{host} resolves to no address")))?;
        Arm::connect_addr(addr, timeouts)
    }

    /// Connect to `addr` itself, for a controller on another port.
    pub fn connect_addr(addr: SocketAddr, timeouts: Timeouts) -> Result<Arm, ArmError> {
        let stream = TcpStream::connect_timeout(&addr, timeouts.connect)
            .map_err(|e| ArmError::Io(format!("connect to {addr}"), e))?;
        stream
            .set_nodelay(true)
            .map_err(|e| ArmError::Io("set_nodelay".into(), e))?;
        Ok(Arm {
            stream,
            timeouts,
            transaction: 1,
            flags: Flags::default(),
        })
    }

    /// The error and warning flags of the last reply.
    pub fn flags(&self) -> Flags {
        self.flags
    }

    fn call(
        &mut self,
        name: &str,
        register: u8,
        params: &[u8],
        timeout: Duration,
    ) -> Result<Reply, ArmError> {
        let io = |e| ArmError::Io(name.to_string(), e);
        let transaction = self.transaction;
        self.transaction = self.transaction % u16::MAX + 1;
        self.stream.set_read_timeout(Some(timeout)).map_err(io)?;
        self.stream
            .write_all(&protocol::request(transaction, register, params))
            .map_err(io)?;
        loop {
            let reply = protocol::read_reply(&mut self.stream).map_err(io)?;
            // A late reply to an earlier call that timed out.
            if reply.transaction != transaction {
                continue;
            }
            if reply.register != register {
                return Err(ArmError::Refused(format!(
                    "{name}: the reply answers register {}, not {register}",
                    reply.register
                )));
            }
            self.flags = Flags {
                error: reply.has_error(),
                warning: reply.has_warning(),
            };
            if reply.invalid() {
                return Err(ArmError::Refused(format!(
                    "{name}: the arm refused it as invalid"
                )));
            }
            return Ok(reply);
        }
    }

    /// A call that moves the arm: refused while the arm is stopped or has an error, as the SDK's move commands are.
    fn motion(&mut self, name: &str, register: u8, params: &[u8]) -> Result<(), ArmError> {
        let reply = self.call(name, register, params, self.timeouts.reply)?;
        if reply.has_error() {
            return Err(ArmError::NotReady(format!("{name}: the arm has an error")));
        }
        if reply.not_ready() {
            return Err(ArmError::NotReady(format!("{name}: the arm is stopped")));
        }
        Ok(())
    }

    pub fn version(&mut self) -> Result<Version, ArmError> {
        let reply = self.call("get_version", reg::GET_VERSION, &[], self.timeouts.reply)?;
        let end = reply
            .data
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(reply.data.len());
        let text = String::from_utf8_lossy(&reply.data[..end]).into_owned();
        protocol::parse_version(&text)
            .ok_or_else(|| ArmError::Refused(format!("get_version: cannot read {text:?}")))
    }

    /// The controller's error and warning codes (0 for none).
    pub fn error_codes(&mut self) -> Result<(u8, u8), ArmError> {
        let reply = self.call("get_err_code", reg::GET_ERROR, &[], self.timeouts.reply)?;
        match reply.data[..] {
            [error, warning, ..] => Ok((error, warning)),
            _ => Err(ArmError::Refused("get_err_code: short reply".into())),
        }
    }

    pub fn clean_error(&mut self) -> Result<(), ArmError> {
        self.call("clean_error", reg::CLEAN_ERR, &[], self.timeouts.reply)
            .map(drop)
    }

    pub fn clean_warning(&mut self) -> Result<(), ArmError> {
        self.call("clean_warn", reg::CLEAN_WAR, &[], self.timeouts.reply)
            .map(drop)
    }

    /// Turn every joint's motor on.
    pub fn motion_enable(&mut self) -> Result<(), ArmError> {
        self.call(
            "motion_enable",
            reg::MOTION_EN,
            &[ALL_AXES, 1],
            self.timeouts.enable,
        )
        .map(drop)
    }

    pub fn set_mode(&mut self, mode: u8) -> Result<(), ArmError> {
        self.call("set_mode", reg::SET_MODE, &[mode], self.timeouts.reply)
            .map(drop)
    }

    pub fn set_state(&mut self, state: u8) -> Result<(), ArmError> {
        self.call("set_state", reg::SET_STATE, &[state], self.timeouts.reply)
            .map(drop)
    }

    /// Stream one joint target (rad, up to seven; servo mode): set_servo_angle_j.
    pub fn servo_j(&mut self, angles: &[f64]) -> Result<(), ArmError> {
        let mut params = protocol::f32s(padded(angles));
        params.extend(protocol::f32s([SERVO_SPEED, SERVO_ACC, 0.0]));
        self.motion("set_servo_angle_j", reg::MOVE_SERVOJ, &params)
    }

    /// Jog the joints (rad/s, up to seven; velocity mode), together, for at most `duration` s: vc_set_joint_velocity.
    pub fn joint_velocity(&mut self, speeds: &[f64], duration: f64) -> Result<(), ArmError> {
        let mut params = protocol::f32s(padded(speeds));
        params.push(1);
        params.extend((duration as f32).to_le_bytes());
        self.motion("vc_set_joint_velocity", reg::VC_SET_JOINTV, &params)
    }

    /// Every joint's position, speed and torque: get_joint_states.
    pub fn joint_states(&mut self) -> Result<JointStates, ArmError> {
        let reply = self.call(
            "get_joint_states",
            reg::GET_JOINT_POS,
            &[3],
            self.timeouts.reply,
        )?;
        let values = protocol::read_f32s(&reply.data);
        let mut kinds = values
            .as_chunks::<JOINT_SLOTS>()
            .0
            .iter()
            .map(|kind| kind.to_vec());
        match (kinds.next(), kinds.next(), kinds.next()) {
            (Some(position), Some(velocity), Some(effort)) => Ok(JointStates {
                position,
                velocity,
                effort,
            }),
            _ => Err(ArmError::Refused(format!(
                "get_joint_states: {} values, expected {}",
                values.len(),
                3 * JOINT_SLOTS
            ))),
        }
    }

    /// The tool port's baud rate.
    pub fn tool_baud(&mut self) -> Result<u32, ArmError> {
        let mut params = vec![TOOL_RS485];
        params.extend(TOOL_BAUD_REGISTER.to_be_bytes());
        let reply = self.call(
            "get_tgpio_modbus_baudrate",
            reg::TGPIO_R16B,
            &params,
            self.timeouts.reply,
        )?;
        let index = match reply.data[..] {
            [a, b, c, d, ..] => i32::from_be_bytes([a, b, c, d]),
            _ => {
                return Err(ArmError::Refused(
                    "get_tgpio_modbus_baudrate: short reply".into(),
                ))
            }
        };
        usize::try_from(index)
            .ok()
            .and_then(|i| BAUDRATES.get(i).copied())
            .ok_or_else(|| ArmError::Refused(format!("the tool port reports baud index {index}")))
    }

    /// Refuse a tool port the gripper cannot talk on, rather than rewrite it and reboot the tool board as the SDK does.
    pub fn check_gripper_baud(&mut self) -> Result<(), ArmError> {
        let baud = self.tool_baud()?;
        if baud != GRIPPER_BAUD {
            return Err(ArmError::Refused(format!(
                "the tool port runs at {baud} baud; the xArm Gripper needs {GRIPPER_BAUD}. Set it in xArm \
                 Studio (or the SDK's set_tgpio_modbus_baudrate) and restart"
            )));
        }
        Ok(())
    }

    pub fn gripper_enable(&mut self) -> Result<(), ArmError> {
        self.gripper_write("set_gripper_enable", GRIPPER_ENABLE, &1u16.to_be_bytes())
    }

    /// Send the gripper to `pulses` (850 open, 0 closed).
    pub fn gripper_move(&mut self, pulses: i32) -> Result<(), ArmError> {
        self.gripper_write(
            "set_gripper_position",
            GRIPPER_TARGET,
            &pulses.to_be_bytes(),
        )
    }

    /// Where the gripper is, in pulses.
    pub fn gripper_position(&mut self) -> Result<i32, ArmError> {
        let mut frame = vec![GRIPPER_ID, 0x03];
        frame.extend(GRIPPER_POSITION.to_be_bytes());
        frame.extend(2u16.to_be_bytes());
        let data = self.rs485("get_gripper_position", &frame)?;
        // The tool port's id, the gripper's, the function, the byte count, then the 4 bytes.
        match data[..] {
            [_, _, 0x03, 4, a, b, c, d] => Ok(i32::from_be_bytes([a, b, c, d])),
            _ => Err(ArmError::Refused(format!(
                "get_gripper_position: the gripper answered {data:?}"
            ))),
        }
    }

    /// Write registers from `addr` on the gripper (Modbus function 0x10).
    fn gripper_write(&mut self, name: &str, addr: u16, values: &[u8]) -> Result<(), ArmError> {
        let mut frame = vec![GRIPPER_ID, 0x10];
        frame.extend(addr.to_be_bytes());
        frame.extend(((values.len() / 2) as u16).to_be_bytes());
        frame.push(values.len() as u8);
        frame.extend_from_slice(values);
        let data = self.rs485(name, &frame)?;
        match data[..] {
            [_, _, 0x10, ..] => Ok(()),
            _ => Err(ArmError::Refused(format!(
                "{name}: the gripper answered {data:?}"
            ))),
        }
    }

    /// One Modbus-RTU frame to the tool port, and the bytes that came back.
    fn rs485(&mut self, name: &str, frame: &[u8]) -> Result<Vec<u8>, ArmError> {
        let mut params = vec![TOOL_RS485];
        params.extend_from_slice(frame);
        Ok(self
            .call(name, reg::RS485_RTU, &params, self.timeouts.reply)?
            .data)
    }
}

/// `values` padded with zeros to the controller's seven joints.
fn padded(values: &[f64]) -> impl Iterator<Item = f64> + '_ {
    values
        .iter()
        .copied()
        .chain(std::iter::repeat(0.0))
        .take(JOINT_SLOTS)
}
