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

//! The R1 Pro CAN FD bus: every frame published as it arrives; commands sent at the vendor's rates when `transmit`.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::lcm_msgs::diagnostic_msgs::DiagnosticArray;
use crate::lcm_msgs::geometry_msgs::Twist;
#[cfg(target_os = "linux")]
use crate::lcm_msgs::geometry_msgs::{
    Point, Pose, PoseWithCovariance, Quaternion, Transform, TransformStamped, TwistWithCovariance,
    Vector3,
};
use crate::lcm_msgs::nav_msgs::Odometry;
use crate::lcm_msgs::sensor_msgs::{BatteryState, Imu, JointState};
use crate::lcm_msgs::std_msgs::{Bool, Float32};
use crate::lcm_msgs::tf2_msgs::TFMessage;
use dimos_module::{native_config, Input, Module, Output};
use r1_canfd::arm::Side;
use r1_canfd::commander::{ChassisAuthority, FrameSink, FAN_PERIOD_S, FAN_THERMAL_ZONE};
use r1_canfd::encode::OutgoingFrame;
use r1_canfd::frame::{FLAG_FDF, VENDOR_HOST_FLAGS};
use r1_canfd::joint_tracker::TrackerSettings;

#[cfg(target_os = "linux")]
use crate::convert::{header, Message, Naming};
#[cfg(target_os = "linux")]
use crate::engine::WheelOdometry;
use crate::engine::{Command, Engine};

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// SocketCAN interface, already up in FD mode (the vendor boot script sets the bit rates).
    interface: String,
    /// frame_id of joint_state, wheel_state, battery and diagnostics, and the wheel odometry's child frame.
    frame_id: String,
    chassis_imu_frame_id: String,
    torso_imu_frame_id: String,
    /// Prepended to every joint name.
    joint_name_prefix: String,
    /// Full-pack capacity in the BMS's units, the denominator of the battery percentage.
    #[validate(range(exclusive_min = 0.0))]
    battery_full_capacity: f64,
    /// Off (shadow): every command is computed at the vendor's rates and only logged to `frame_log`. On: also sent.
    transmit: bool,
    /// candump -L file of every frame sent (interface name) or that would be sent (`shadow`); empty: no log.
    frame_log: String,
    /// "gatekeeper" (software always drives) or "remote_mode" (vendor: drive only in RC mode 5, 200 ms timeout).
    chassis_authority: String,
    /// Vendor gripper startup sweep; off when joining a running vendor, whose commands are then continued.
    gripper_startup: bool,
    /// The URDF jt's gravity feed-forward comes from (Galaxea's r1_pro.urdf on the robot); empty: no feed-forward.
    gravity_urdf: String,
    /// Wheel odometry's fixed frame.
    odom_frame_id: String,
    /// Joint names in CAN order (dimos/robot/galaxea/r1pro/joints.py).
    #[validate(length(equal = 4))]
    torso_joints: Vec<String>,
    #[validate(length(equal = 7))]
    left_arm_joints: Vec<String>,
    #[validate(length(equal = 7))]
    right_arm_joints: Vec<String>,
    #[validate(length(equal = 2))]
    gripper_joints: Vec<String>,
    #[validate(length(equal = 3))]
    steer_joints: Vec<String>,
    #[validate(length(equal = 3))]
    wheel_joints: Vec<String>,
    /// Drive wheel radius (m), for the wheel joints' rad/s.
    #[validate(range(exclusive_min = 0.0))]
    wheel_radius_m: f64,
    /// Also publish odom_frame_id -> frame_id on tf (off where Point-LIO owns base_link's parent).
    publish_odom_tf: bool,
}

impl Config {
    #[cfg(target_os = "linux")]
    fn naming(&self) -> Naming {
        Naming {
            frame_id: self.frame_id.clone(),
            chassis_imu_frame_id: self.chassis_imu_frame_id.clone(),
            torso_imu_frame_id: self.torso_imu_frame_id.clone(),
            joint_name_prefix: self.joint_name_prefix.clone(),
            battery_full_capacity: self.battery_full_capacity,
            interface: self.interface.clone(),
            torso_joints: self.torso_joints.clone(),
            left_arm_joints: self.left_arm_joints.clone(),
            right_arm_joints: self.right_arm_joints.clone(),
            gripper_joints: self.gripper_joints.clone(),
            steer_joints: self.steer_joints.clone(),
            wheel_joints: self.wheel_joints.clone(),
            wheel_radius_m: self.wheel_radius_m,
        }
    }

    fn authority(&self) -> Result<ChassisAuthority, String> {
        match self.chassis_authority.as_str() {
            "gatekeeper" => Ok(ChassisAuthority::Gatekeeper),
            "remote_mode" => Ok(ChassisAuthority::RemoteMode),
            other => Err(format!(
                "chassis_authority {other:?}: expected gatekeeper or remote_mode"
            )),
        }
    }

    fn tracker_settings(&self) -> Result<TrackerSettings, String> {
        if self.gravity_urdf.is_empty() {
            if self.transmit {
                return Err(
                    "transmit needs gravity_urdf (Galaxea's r1_pro.urdf): without it the arms sag"
                        .into(),
                );
            }
            return TrackerSettings::vendor(None).map_err(|error| error.to_string());
        }
        let urdf = std::fs::read_to_string(&self.gravity_urdf)
            .map_err(|error| format!("gravity_urdf {}: {error}", self.gravity_urdf))?;
        TrackerSettings::vendor(Some(&urdf)).map_err(|error| error.to_string())
    }
}

#[cfg(target_os = "linux")]
#[derive(Clone)]
struct Outputs {
    chassis_imu: Output<Imu>,
    torso_imu: Output<Imu>,
    battery: Output<BatteryState>,
    joint_state: Output<JointState>,
    wheel_state: Output<JointState>,
    estop: Output<Bool>,
    diagnostics: Output<DiagnosticArray>,
    wheel_odometry: Output<Odometry>,
    tf: Output<TFMessage>,
}

#[cfg(target_os = "linux")]
impl Outputs {
    async fn publish(&self, message: &Message) {
        let result = match message {
            Message::ChassisImu(msg) => self.chassis_imu.publish(msg).await,
            Message::TorsoImu(msg) => self.torso_imu.publish(msg).await,
            Message::Battery(msg) => self.battery.publish(msg).await,
            Message::JointState(msg) => self.joint_state.publish(msg).await,
            Message::WheelState(msg) => self.wheel_state.publish(msg).await,
            Message::Estop(msg) => self.estop.publish(msg).await,
            Message::Diagnostics(msg) => self.diagnostics.publish(msg).await,
        };
        warn_once("publish", result);
    }

    async fn publish_odometry(&self, config: &Config, odometry: &WheelOdometry) {
        let msg = odometry_message(config, odometry);
        warn_once("publish", self.wheel_odometry.publish(&msg).await);
        if config.publish_odom_tf {
            let pose = &msg.pose.pose;
            let edge = TransformStamped {
                header: msg.header.clone(),
                child_frame_id: msg.child_frame_id.clone(),
                transform: Transform {
                    translation: Vector3 {
                        x: pose.position.x,
                        y: pose.position.y,
                        z: pose.position.z,
                    },
                    rotation: pose.orientation.clone(),
                },
            };
            let result = self
                .tf
                .publish(&TFMessage {
                    transforms: vec![edge],
                })
                .await;
            warn_once("publish", result);
        }
    }
}

/// Planar pose and body twist of the wheel odometry (no covariance: the vendor has none to copy).
#[cfg(target_os = "linux")]
fn odometry_message(config: &Config, odometry: &WheelOdometry) -> Odometry {
    let half_yaw = odometry.pose.yaw_rad / 2.0;
    Odometry {
        header: header(&config.odom_frame_id, odometry.timestamp_ns),
        child_frame_id: config.frame_id.clone(),
        pose: PoseWithCovariance {
            pose: Pose {
                position: Point {
                    x: odometry.pose.x_m,
                    y: odometry.pose.y_m,
                    z: 0.0,
                },
                orientation: Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: half_yaw.sin(),
                    w: half_yaw.cos(),
                },
            },
            covariance: [0.0; 36],
        },
        twist: TwistWithCovariance {
            twist: Twist {
                linear: Vector3 {
                    x: odometry.twist.vx_m_s,
                    y: odometry.twist.vy_m_s,
                    z: 0.0,
                },
                angular: Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: odometry.twist.wz_rad_s,
                },
            },
            covariance: [0.0; 36],
        },
    }
}

// Off Linux nothing reads the bus, so the feedback outputs are never published.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
#[derive(Module)]
#[module(setup = start)]
pub struct R1ProCanFd {
    #[output(encode = Imu::encode)]
    chassis_imu: Output<Imu>,
    #[output(encode = Imu::encode)]
    torso_imu: Output<Imu>,
    #[output(encode = BatteryState::encode)]
    battery: Output<BatteryState>,
    #[output(encode = JointState::encode)]
    joint_state: Output<JointState>,
    #[output(encode = JointState::encode)]
    wheel_state: Output<JointState>,
    #[output(encode = Bool::encode)]
    estop: Output<Bool>,
    #[output(encode = DiagnosticArray::encode)]
    diagnostics: Output<DiagnosticArray>,
    #[output(encode = Odometry::encode)]
    wheel_odometry: Output<Odometry>,
    /// odom -> base_link from wheel odometry with `publish_odom_tf` (an output, since `#[tf]` would subscribe).
    #[output(encode = TFMessage::encode)]
    tf: Output<TFMessage>,

    #[input(decode = Twist::decode)]
    cmd_vel: Input<Twist>,
    #[input(decode = JointState::decode)]
    torso_command: Input<JointState>,
    #[input(decode = JointState::decode)]
    left_arm_command: Input<JointState>,
    #[input(decode = JointState::decode)]
    right_arm_command: Input<JointState>,
    #[input(decode = Float32::decode)]
    left_gripper_command: Input<Float32>,
    #[input(decode = Float32::decode)]
    right_gripper_command: Input<Float32>,

    #[config]
    config: Config,

    engine: Option<Arc<Mutex<Engine>>>,
    /// Input kinds whose drop was already logged (like HDAS's throttled log: once per input).
    reported: std::collections::BTreeSet<&'static str>,
}

/// Where every frame the send side produces goes: the bus (transmit) and/or the frame log.
struct Sink {
    #[cfg(target_os = "linux")]
    bus: Option<r1_canfd::Bus>,
    log: Option<BufWriter<File>>,
    label: String,
    /// A write error was already reported, so a dead bus logs once.
    #[cfg(target_os = "linux")]
    reported: bool,
}

impl FrameSink for Sink {
    fn push(&mut self, frame: OutgoingFrame) {
        #[cfg(target_os = "linux")]
        if let Some(bus) = &self.bus {
            if let Err(error) = bus.send(&frame, VENDOR_HOST_FLAGS) {
                if !std::mem::replace(&mut self.reported, true) {
                    tracing::error!(%error, id = frame.id, "CAN write failed (reported once)");
                }
            }
        }
        if let Some(log) = &mut self.log {
            let now_ns = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_nanos() as u64)
                .unwrap_or(0);
            // FDF as candump -L prints it on the vendor's frames (7), so the log diffs against a capture.
            let flags = VENDOR_HOST_FLAGS | FLAG_FDF;
            let line = r1_canfd::candump::format_line(now_ns, &self.label, &frame, flags);
            warn_once("frame_log write", writeln!(log, "{line}"));
        }
    }
}

impl R1ProCanFd {
    async fn start(&mut self) {
        let config = self.config.clone();
        let engine = match config.authority().and_then(|authority| {
            Ok(Engine::new(
                authority,
                config.gripper_startup,
                config.tracker_settings()?,
            ))
        }) {
            Ok(engine) => Arc::new(Mutex::new(engine)),
            Err(error) => {
                fail(&format!("bad config: {error}"));
                return;
            }
        };
        self.engine = Some(engine.clone());
        let sink = match open_sink(&config) {
            Ok(sink) => Arc::new(Mutex::new(sink)),
            Err(error) => {
                fail(&format!("cannot open the send side: {error}"));
                return;
            }
        };
        tracing::info!(transmit = config.transmit, frame_log = %config.frame_log, authority = %config.chassis_authority, "send side up");
        #[cfg(not(target_os = "linux"))]
        tracing::warn!(interface = %config.interface, "SocketCAN needs Linux; not reading the bus");
        #[cfg(target_os = "linux")]
        self.spawn_reader(config.clone(), engine.clone());
        self.spawn_send_loops(engine, sink);
    }

    #[cfg(target_os = "linux")]
    fn spawn_reader(&self, config: Config, engine: Arc<Mutex<Engine>>) {
        let outputs = Outputs {
            chassis_imu: self.chassis_imu.clone(),
            torso_imu: self.torso_imu.clone(),
            battery: self.battery.clone(),
            joint_state: self.joint_state.clone(),
            wheel_state: self.wheel_state.clone(),
            estop: self.estop.clone(),
            diagnostics: self.diagnostics.clone(),
            wheel_odometry: self.wheel_odometry.clone(),
            tf: self.tf.clone(),
        };
        let runtime = tokio::runtime::Handle::current();
        // The socket read blocks, so it gets its own thread; the process exit ends it.
        let spawned = std::thread::Builder::new()
            .name(format!("canfd:{}", config.interface))
            .spawn(move || {
                let error = read_bus(&config, &outputs, &runtime, &engine);
                fail(&format!("CAN bus {} closed: {error}", config.interface));
            });
        if let Err(error) = spawned {
            fail(&format!("cannot spawn the CAN reader thread: {error}"));
        }
    }

    fn spawn_send_loops(&self, engine: Arc<Mutex<Engine>>, sink: Arc<Mutex<Sink>>) {
        // One thread per vendor loop, each at that loop's own period.
        let trackers = r1_canfd::joint_tracker::PERIODS;
        let loops: [(&str, f64, LoopStep); 6] = [
            (
                "grippers",
                r1_canfd::gripper_controller::OTG_CYCLE_S,
                Box::new(|e, s| e.tick_grippers(s)),
            ),
            (
                "chassis",
                r1_canfd::chassis_controller::LOOP_PERIOD_S,
                Box::new(|e, s| e.tick_chassis(s)),
            ),
            (
                "fan",
                FAN_PERIOD_S,
                Box::new(|e, s| {
                    if let Some(millicelsius) = read_thermal_zone() {
                        e.tick_fan(millicelsius, s);
                    }
                }),
            ),
            (
                "arm_targets",
                trackers.target_loop,
                Box::new(|e, _| e.tick_arm_targets()),
            ),
            ("arms", trackers.arm, Box::new(|e, s| e.tick_arms(s))),
            ("torso", trackers.torso, Box::new(|e, s| e.tick_torso(s))),
        ];
        for (name, period_s, step) in loops {
            if let Err(error) = spawn_loop(
                name,
                Duration::from_secs_f64(period_s),
                engine.clone(),
                sink.clone(),
                step,
            ) {
                fail(&format!("cannot spawn the {name} send loop: {error}"));
            }
        }
    }

    /// Every command input lands here.
    fn command(&mut self, command: Command) {
        let Some(engine) = &self.engine else { return };
        let kind = command.kind();
        let result = engine.lock().map(|mut engine| engine.command(command));
        if let Ok(Err(error)) = result {
            if self.reported.insert(kind) {
                tracing::warn!(input = kind, %error, "command dropped (reported once per input)");
            }
        }
    }

    async fn handle_cmd_vel(&mut self, msg: Twist) {
        self.command(Command::Chassis(msg));
    }

    async fn handle_torso_command(&mut self, msg: JointState) {
        self.command(Command::Torso(msg));
    }

    async fn handle_left_arm_command(&mut self, msg: JointState) {
        self.command(Command::Arm(Side::Left, msg));
    }

    async fn handle_right_arm_command(&mut self, msg: JointState) {
        self.command(Command::Arm(Side::Right, msg));
    }

    async fn handle_left_gripper_command(&mut self, msg: Float32) {
        self.command(Command::Gripper(Side::Left, f64::from(msg.data)));
    }

    async fn handle_right_gripper_command(&mut self, msg: Float32) {
        self.command(Command::Gripper(Side::Right, f64::from(msg.data)));
    }
}

/// The bus is gone, so end the process (the native-module host reports the exit).
fn fail(reason: &str) {
    tracing::error!(reason, "stopping");
    std::process::exit(1);
}

/// The send-only socket (transmit) and the frame log.
fn open_sink(config: &Config) -> std::io::Result<Sink> {
    let log = if config.frame_log.is_empty() {
        None
    } else {
        Some(BufWriter::new(File::create(&config.frame_log)?))
    };
    #[cfg(target_os = "linux")]
    let bus = if config.transmit {
        Some(r1_canfd::Bus::open_send_only(&config.interface)?)
    } else {
        None
    };
    #[cfg(not(target_os = "linux"))]
    if config.transmit {
        return Err(std::io::Error::new(
            std::io::ErrorKind::Unsupported,
            "SocketCAN needs Linux",
        ));
    }
    Ok(Sink {
        #[cfg(target_os = "linux")]
        bus,
        log,
        label: if config.transmit {
            config.interface.clone()
        } else {
            "shadow".into()
        },
        #[cfg(target_os = "linux")]
        reported: false,
    })
}

/// HDAS's fan_control_thread input; `None` off the Orin.
fn read_thermal_zone() -> Option<i64> {
    std::fs::read_to_string(FAN_THERMAL_ZONE)
        .ok()?
        .trim()
        .parse()
        .ok()
}

type LoopStep = Box<dyn FnMut(&mut Engine, &mut Sink) + Send>;

/// Logs the first failure of each kind; later ones of the same kind are dropped silently.
fn warn_once<E: std::fmt::Display>(kind: &'static str, result: Result<(), E>) {
    static REPORTED: Mutex<std::collections::BTreeSet<&'static str>> =
        Mutex::new(std::collections::BTreeSet::new());
    if let Err(error) = result {
        if REPORTED
            .lock()
            .map(|mut reported| reported.insert(kind))
            .unwrap_or(false)
        {
            tracing::warn!(kind, %error, "failed (reported once per kind)");
        }
    }
}

/// `step` every `period` on absolute deadlines like rclcpp::Rate (over a period late resets instead of bursting).
fn spawn_loop(
    name: &str,
    period: Duration,
    engine: Arc<Mutex<Engine>>,
    sink: Arc<Mutex<Sink>>,
    mut step: LoopStep,
) -> std::io::Result<()> {
    std::thread::Builder::new()
        .name(format!("canfd-tx:{name}"))
        .spawn(move || {
            let mut next = Instant::now();
            loop {
                {
                    let (Ok(mut engine), Ok(mut sink)) = (engine.lock(), sink.lock()) else {
                        return;
                    };
                    step(&mut engine, &mut sink);
                    if let Some(log) = &mut sink.log {
                        warn_once("frame_log flush", log.flush());
                    }
                }
                next += period;
                let now = Instant::now();
                if now > next + period {
                    next = now;
                }
                std::thread::sleep(next.saturating_duration_since(now));
            }
        })?;
    Ok(())
}

/// Reads until the socket fails; returns why.
#[cfg(target_os = "linux")]
fn read_bus(
    config: &Config,
    outputs: &Outputs,
    runtime: &tokio::runtime::Handle,
    engine: &Mutex<Engine>,
) -> std::io::Error {
    let bus = match r1_canfd::Bus::open(&config.interface) {
        Ok(bus) => bus,
        Err(error) => return error,
    };
    tracing::info!(interface = %config.interface, "reading the CAN FD bus");
    let naming = config.naming();
    for frame in bus {
        let frame = match frame {
            Ok(frame) => frame,
            Err(error) => return error,
        };
        let odometry = match engine.lock() {
            Ok(mut engine) => engine.on_frame(&frame),
            Err(_) => return std::io::Error::other("engine lock poisoned"),
        };
        for message in crate::convert::convert(&naming, &frame) {
            runtime.block_on(outputs.publish(&message));
        }
        if let Some(odometry) = odometry {
            runtime.block_on(outputs.publish_odometry(config, &odometry));
        }
    }
    std::io::Error::other("the bus iterator ended")
}
