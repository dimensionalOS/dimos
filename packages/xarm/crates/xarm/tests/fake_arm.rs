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

//! The driver against a fake xArm controller that answers each register the way the SDK expects, fed the reports the arm would push.

use std::io::Write;
use std::net::{TcpListener, TcpStream};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};

use xarm::arm::Arm;
use xarm::config::Config;
use xarm::driver::{gripper_rad, Command, Driver, Event, Reading, Sink};
use xarm::protocol::{self, reg};
use xarm::report::{RealReport, RichReport};

#[derive(Debug, Default)]
struct FakeArm {
    axis: u32,
    positions: [f64; 7],
    error: u8,
    /// Stopped until set_state(0); an error stops it too.
    ready: bool,
    mode: u8,
    gripper_pulses: i32,
    gripper_enabled: bool,
    servo_targets: Vec<Vec<f64>>,
    speeds: Vec<(Vec<f64>, f64)>,
}

impl FakeArm {
    fn status(&self) -> u8 {
        let mut status = 0;
        if self.error != 0 {
            status |= 0x40;
        }
        if !self.ready || self.error != 0 {
            status |= 0x10;
        }
        status
    }

    fn answer(&mut self, register: u8, params: &[u8]) -> Vec<u8> {
        match register {
            reg::GET_VERSION => {
                let mut text =
                    format!("{},1,XI1304C2203F12,DL1301C2202Z15,v2.3.5", self.axis).into_bytes();
                text.resize(40, 0);
                text
            }
            reg::TGPIO_R16B => 11i32.to_be_bytes().to_vec(),
            reg::GET_JOINT_POS => {
                let mut values = self.positions.to_vec();
                values.extend([0.0; 14]);
                protocol::f32s(values)
            }
            reg::GET_ERROR => vec![self.error, 0],
            reg::CLEAN_ERR => {
                self.error = 0;
                vec![]
            }
            reg::SET_MODE => {
                self.mode = params[0];
                self.ready = false;
                vec![]
            }
            reg::SET_STATE => {
                self.ready = params[0] == 0;
                vec![]
            }
            reg::MOVE_SERVOJ => {
                if self.status() == 0 {
                    let target = protocol::read_f32s(&params[..28]);
                    self.positions.copy_from_slice(&target);
                    self.servo_targets.push(target);
                }
                vec![]
            }
            reg::VC_SET_JOINTV => {
                let speeds = protocol::read_f32s(&params[..28]);
                let duration = protocol::read_f32s(&params[29..33])[0];
                self.speeds.push((speeds, duration));
                vec![]
            }
            reg::RS485_RTU => {
                // [tool port, gripper id, function, ...]
                match params[2] {
                    0x10 => {
                        let addr = u16::from_be_bytes([params[3], params[4]]);
                        let value = &params[8..];
                        match addr {
                            0x0100 => self.gripper_enabled = value == [0, 1],
                            0x0700 => {
                                self.gripper_pulses =
                                    i32::from_be_bytes([value[0], value[1], value[2], value[3]])
                            }
                            _ => panic!("unexpected gripper register {addr:#x}"),
                        }
                        vec![9, 8, 0x10, params[3], params[4], 0, 0]
                    }
                    0x03 => {
                        let mut reply = vec![9, 8, 0x03, 4];
                        reply.extend(self.gripper_pulses.to_be_bytes());
                        reply
                    }
                    other => panic!("unexpected modbus function {other:#x}"),
                }
            }
            _ => vec![],
        }
    }
}

/// A controller on a local port, answering from `arm`; dropping it closes its socket and joins its thread.
struct FakeController {
    addr: std::net::SocketAddr,
    accepted: Arc<Mutex<Option<TcpStream>>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Drop for FakeController {
    fn drop(&mut self) {
        match self.accepted.lock().unwrap().take() {
            Some(stream) => {
                let _ = stream.shutdown(std::net::Shutdown::Both);
            }
            // Never connected to: connect once so accept returns, then it reads the close.
            None => drop(TcpStream::connect(self.addr)),
        }
        if let Some(thread) = self.thread.take() {
            let joined = thread.join();
            if !std::thread::panicking() {
                joined.expect("the fake controller panicked");
            }
        }
    }
}

fn serve(arm: Arc<Mutex<FakeArm>>) -> FakeController {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let accepted = Arc::new(Mutex::new(None));
    let shared = accepted.clone();
    let thread = std::thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        stream.set_nodelay(true).unwrap();
        *shared.lock().unwrap() = Some(stream.try_clone().unwrap());
        loop {
            let Some((transaction, register, params)) = read_request(&mut stream) else {
                return;
            };
            let mut arm = arm.lock().unwrap();
            let data = arm.answer(register, &params);
            let mut frame = transaction.to_be_bytes().to_vec();
            frame.extend(2u16.to_be_bytes());
            frame.extend(((data.len() + 2) as u16).to_be_bytes());
            frame.push(register);
            frame.push(arm.status());
            frame.extend(data);
            if stream.write_all(&frame).is_err() {
                return;
            }
        }
    });
    FakeController {
        addr,
        accepted,
        thread: Some(thread),
    }
}

fn read_request(stream: &mut TcpStream) -> Option<(u16, u8, Vec<u8>)> {
    use std::io::Read;
    let mut header = [0u8; 7];
    stream.read_exact(&mut header).ok()?;
    let length = u16::from_be_bytes([header[4], header[5]]) as usize;
    let mut params = vec![0u8; length - 1];
    stream.read_exact(&mut params).ok()?;
    Some((
        u16::from_be_bytes([header[0], header[1]]),
        header[6],
        params,
    ))
}

/// Long enough that no wait in these tests can run out, however slow the machine.
const NEVER_S: f64 = 86_400.0;

fn config() -> Config {
    serde_json::from_value(serde_json::json!({
        "ip": "127.0.0.1",
        "connect_timeout_s": NEVER_S,
        "reply_timeout_s": NEVER_S,
        "enable_timeout_s": NEVER_S,
        "gripper_closed_rad": 0.85,
        "joints_from_tf": false,
        "tf_joints": [],
        "arm_joints": ["arm/joint1", "arm/joint2", "arm/joint3", "arm/joint4", "arm/joint5", "arm/joint6"],
        "gripper_joint": "arm/drive_joint",
        "gripper_read_every": 2,
        "stale_after_s": NEVER_S,
        "jump_limit_s": 0.1,
        "max_joint_speed": 3.0,
        "velocity_hold_s": 0.2,
    }))
    .unwrap()
}

fn connect(arm: &Arc<Mutex<FakeArm>>, dof: usize) -> Result<(Driver, FakeController), String> {
    let controller = serve(arm.clone());
    let client =
        Arm::connect_addr(controller.addr, config().timeouts()).map_err(|e| e.to_string())?;
    let driver = Driver::connect(config(), dof, client, None).map_err(|e| e.to_string())?;
    Ok((driver, controller))
}

fn fake(axis: u32) -> Arc<Mutex<FakeArm>> {
    Arc::new(Mutex::new(FakeArm {
        axis,
        gripper_pulses: 850,
        ..Default::default()
    }))
}

/// The real-time report `arm` would push now.
fn real_report(arm: &Arc<Mutex<FakeArm>>) -> Event {
    Event::Real(RealReport {
        angles: arm.lock().unwrap().positions.to_vec(),
        torques: vec![0.0; 7],
    })
}

/// Keeps the first `wanted` readings, pushing the next report after each, then stops the run.
struct Collect {
    readings: Vec<Reading>,
    wanted: usize,
    arm: Arc<Mutex<FakeArm>>,
    events: mpsc::Sender<Event>,
}

impl Sink for Collect {
    fn reading(&mut self, reading: &Reading) -> bool {
        self.readings.push(reading.clone());
        let more = self.readings.len() < self.wanted;
        if more {
            self.events.send(real_report(&self.arm)).unwrap();
        }
        more
    }
}

/// Run until `wanted` readings came out, after the `first` events (then one real-time report).
fn read_after(
    driver: &mut Driver,
    arm: &Arc<Mutex<FakeArm>>,
    first: Vec<Event>,
    wanted: usize,
) -> Vec<Reading> {
    let (events, received) = mpsc::channel();
    for event in first {
        events.send(event).unwrap();
    }
    events.send(real_report(arm)).unwrap();
    let mut sink = Collect {
        readings: Vec::new(),
        wanted,
        arm: arm.clone(),
        events,
    };
    driver.run(&received, &mut sink);
    sink.readings
}

fn read(driver: &mut Driver, arm: &Arc<Mutex<FakeArm>>, wanted: usize) -> Vec<Reading> {
    read_after(driver, arm, Vec::new(), wanted)
}

fn rich_report(error: u8, speeds: Vec<f64>) -> Event {
    Event::Rich(RichReport {
        error,
        warning: 0,
        speeds,
    })
}

#[test]
fn connect_enables_the_arm_and_the_gripper() {
    let arm = fake(6);
    let _connected = connect(&arm, 6).unwrap();
    let arm = arm.lock().unwrap();
    assert!(arm.ready);
    assert_eq!(arm.mode, 1);
    assert!(arm.gripper_enabled);
}

#[test]
fn another_arm_is_refused() {
    let err = connect(&fake(7), 6).err().unwrap();
    assert!(err.contains("has 7 joints"), "{err}");
}

#[test]
fn readings_carry_this_arms_joints_and_the_gripper() {
    let arm = fake(7);
    arm.lock().unwrap().positions = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7];
    arm.lock().unwrap().gripper_pulses = 425;
    let (mut driver, _controller) = connect(&arm, 7).unwrap();
    let readings = read(&mut driver, &arm, 4);
    assert_eq!(readings.len(), 4);
    let positions: Vec<f32> = readings[0]
        .joints
        .position
        .iter()
        .map(|&p| p as f32)
        .collect();
    assert_eq!(positions, vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]);
    assert_eq!(readings[0].gripper, Some(gripper_rad(425, 0.85)));
    // The gripper is read every second report.
    assert_eq!(readings[1].gripper, None);
    assert!(readings[2].gripper.is_some());
    // No speeds until a rich report arrives.
    assert!(readings[0].joints.velocity.is_empty());
}

#[test]
fn readings_carry_the_latest_rich_reports_speeds() {
    let arm = fake(6);
    let (mut driver, _controller) = connect(&arm, 6).unwrap();
    let speeds = vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.0];
    let readings = read_after(&mut driver, &arm, vec![rich_report(0, speeds)], 2);
    assert_eq!(
        readings[0].joints.velocity,
        vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    );
    assert_eq!(readings[1].joints.velocity, readings[0].joints.velocity);
}

#[test]
fn a_lost_report_stream_ends_the_run() {
    let arm = fake(6);
    let (mut driver, _controller) = connect(&arm, 6).unwrap();
    let readings = read_after(&mut driver, &arm, vec![Event::Lost("gone".into())], 5);
    assert!(readings.is_empty());
}

#[test]
fn position_targets_move_the_arm_and_a_jump_is_refused() {
    let arm = fake(6);
    let (mut driver, _controller) = connect(&arm, 6).unwrap();
    driver
        .command(Command::Position {
            arm: vec![Some(0.2), None, None, None, None, None],
            gripper: Some(0.85),
        })
        .unwrap();
    {
        let arm = arm.lock().unwrap();
        assert_eq!(arm.servo_targets.len(), 1);
        assert!((arm.servo_targets[0][0] - 0.2).abs() < 1e-6);
        assert_eq!(arm.gripper_pulses, 0);
    }
    read(&mut driver, &arm, 1);
    let err = driver
        .command(Command::Position {
            arm: vec![Some(1.0), None, None, None, None, None],
            gripper: None,
        })
        .err()
        .unwrap();
    assert!(err.to_string().contains("rad from where it is"), "{err}");
    assert_eq!(arm.lock().unwrap().servo_targets.len(), 1);
}

#[test]
fn speeds_go_out_with_the_hold_time() {
    let arm = fake(6);
    let (mut driver, _controller) = connect(&arm, 6).unwrap();
    driver
        .command(Command::Velocity {
            arm: vec![Some(0.5), None, None, None, None, None],
        })
        .unwrap();
    let arm = arm.lock().unwrap();
    assert_eq!(arm.mode, 4);
    let (speeds, duration) = &arm.speeds[0];
    assert_eq!(speeds[0], 0.5);
    assert!((duration - 0.2).abs() < 1e-6);
}

#[test]
fn an_error_stops_commands_until_clear_errors() {
    let arm = fake(6);
    let (mut driver, _controller) = connect(&arm, 6).unwrap();
    arm.lock().unwrap().error = 22;
    read_after(&mut driver, &arm, vec![rich_report(22, vec![0.0; 7])], 1);
    let target = Command::Position {
        arm: vec![Some(0.1), None, None, None, None, None],
        gripper: None,
    };
    let err = driver.command(target.clone()).err().unwrap();
    assert!(err.to_string().contains("error 22"), "{err}");
    // Refused once loudly, then quietly.
    assert!(driver.command(target.clone()).is_ok());
    assert!(arm.lock().unwrap().servo_targets.is_empty());

    driver.command(Command::ClearErrors).unwrap();
    read_after(&mut driver, &arm, vec![rich_report(0, vec![0.0; 7])], 1);
    driver.command(target).unwrap();
    assert_eq!(arm.lock().unwrap().servo_targets.len(), 1);
}

#[test]
fn nan_and_out_of_range_values_are_refused() {
    let arm = fake(6);
    let (mut driver, _controller) = connect(&arm, 6).unwrap();
    let nan = Command::Position {
        arm: vec![Some(f64::NAN), None, None, None, None, None],
        gripper: None,
    };
    assert!(driver.command(nan).is_err());
    let wide_gripper = Command::Position {
        arm: vec![None; 6],
        gripper: Some(1.5),
    };
    assert!(driver.command(wide_gripper).is_err());
    let fast = Command::Velocity {
        arm: vec![Some(10.0), None, None, None, None, None],
    };
    assert!(driver.command(fast).is_err());
    let arm = arm.lock().unwrap();
    assert!(arm.servo_targets.is_empty() && arm.speeds.is_empty());
}

/// An estimator that says every joint is at `angles`.
struct At(Vec<f64>);

impl xarm::estimate::Estimate for At {
    fn angles(&mut self) -> Option<Vec<f64>> {
        Some(self.0.clone())
    }
}

#[test]
fn joint_targets_go_by_the_estimate_while_it_flows() {
    let arm = fake(6);
    let controller = serve(arm.clone());
    let client = Arm::connect_addr(controller.addr, config().timeouts()).unwrap();
    // The encoders read 0; the estimate puts joint1 at 1.0 rad.
    let estimate = Box::new(At(vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
    let mut driver = Driver::connect(config(), 6, client, Some(estimate)).unwrap();
    let near_estimate = Command::Position {
        arm: vec![Some(1.1), None, None, None, None, None],
        gripper: None,
    };
    driver.command(near_estimate).unwrap();
    let near_encoders = Command::Position {
        arm: vec![Some(0.1), None, None, None, None, None],
        gripper: None,
    };
    assert!(driver.command(near_encoders).is_err());
    assert_eq!(arm.lock().unwrap().servo_targets.len(), 1);
}
