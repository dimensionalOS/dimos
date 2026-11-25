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

//! The R1 Pro CAN FD bus as a native module: a raw SocketCAN FD socket (receive only, no filter), every frame
//! converted as it arrives and published stamped with its kernel receive time. No timers, no throttling.

use std::sync::Arc;

use dimos_module::{native_config, Module, Output};
use lcm_msgs::diagnostic_msgs::DiagnosticArray;
use lcm_msgs::sensor_msgs::{BatteryState, Imu, JointState};
use lcm_msgs::std_msgs::Bool;

use crate::convert::{Message, Naming};

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// SocketCAN interface, already up in FD mode (the vendor boot script sets the bit rates).
    interface: String,
    /// frame_id of joint_state, wheel_state, battery and diagnostics.
    frame_id: String,
    chassis_imu_frame_id: String,
    torso_imu_frame_id: String,
    /// Prepended to every joint name.
    joint_name_prefix: String,
    /// Full-pack capacity in the BMS's units, the denominator of the battery percentage.
    #[validate(range(exclusive_min = 0.0))]
    battery_full_capacity: f64,
}

impl Config {
    fn naming(&self) -> Naming {
        Naming {
            frame_id: self.frame_id.clone(),
            chassis_imu_frame_id: self.chassis_imu_frame_id.clone(),
            torso_imu_frame_id: self.torso_imu_frame_id.clone(),
            joint_name_prefix: self.joint_name_prefix.clone(),
            battery_full_capacity: self.battery_full_capacity,
            interface: self.interface.clone(),
        }
    }
}

#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
#[derive(Clone)]
struct Outputs {
    chassis_imu: Output<Imu>,
    torso_imu: Output<Imu>,
    battery: Output<BatteryState>,
    joint_state: Output<JointState>,
    wheel_state: Output<JointState>,
    estop: Output<Bool>,
    diagnostics: Output<DiagnosticArray>,
}

#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
impl Outputs {
    async fn publish(&self, message: &Message) {
        let _ = match message {
            Message::ChassisImu(msg) => self.chassis_imu.publish(msg).await,
            Message::TorsoImu(msg) => self.torso_imu.publish(msg).await,
            Message::Battery(msg) => self.battery.publish(msg).await,
            Message::JointState(msg) => self.joint_state.publish(msg).await,
            Message::WheelState(msg) => self.wheel_state.publish(msg).await,
            Message::Estop(msg) => self.estop.publish(msg).await,
            Message::Diagnostics(msg) => self.diagnostics.publish(msg).await,
        };
    }
}

#[derive(Module)]
#[module(name = "r1pro_canfd", setup = start, handle = wait)]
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

    #[config]
    config: Config,

    failed: Arc<tokio::sync::Notify>,
}

impl R1ProCanFd {
    async fn start(&mut self) {
        let outputs = Outputs {
            chassis_imu: self.chassis_imu.clone(),
            torso_imu: self.torso_imu.clone(),
            battery: self.battery.clone(),
            joint_state: self.joint_state.clone(),
            wheel_state: self.wheel_state.clone(),
            estop: self.estop.clone(),
            diagnostics: self.diagnostics.clone(),
        };
        let config = self.config.clone();
        let failed = self.failed.clone();
        let runtime = tokio::runtime::Handle::current();
        // The socket read blocks, so it gets its own thread; the process exit ends it.
        let spawned = std::thread::Builder::new()
            .name(format!("canfd:{}", config.interface))
            .spawn(move || {
                let error = read_bus(&config, &outputs, &runtime);
                tracing::error!(interface = %config.interface, %error, "CAN bus closed, stopping");
                failed.notify_one();
            });
        if let Err(error) = spawned {
            tracing::error!(%error, "cannot spawn the CAN reader thread");
            self.failed.notify_one();
        }
    }

    /// Ends the module when the bus fails, so the framework runs every teardown.
    async fn wait(&mut self) {
        self.failed.notified().await;
    }
}

/// Reads until the socket fails; returns why.
#[cfg(target_os = "linux")]
fn read_bus(
    config: &Config,
    outputs: &Outputs,
    runtime: &tokio::runtime::Handle,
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
        for message in crate::convert::convert(&naming, &frame) {
            runtime.block_on(outputs.publish(&message));
        }
    }
    std::io::Error::other("the bus iterator ended")
}

#[cfg(not(target_os = "linux"))]
fn read_bus(
    config: &Config,
    _outputs: &Outputs,
    _runtime: &tokio::runtime::Handle,
) -> std::io::Error {
    let _ = config.naming();
    std::io::Error::new(std::io::ErrorKind::Unsupported, "SocketCAN needs Linux")
}
