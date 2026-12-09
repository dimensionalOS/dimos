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

//! An xArm on the graph (each driver stamps its own with [xarm_module!]): joint targets in on `position_command`, joint speeds on `velocity_command`, a true on `clear_errors` lets a stopped arm move again; `joint_state` out at `read_hz`, the gripper's drive_joint in a message of its own. Joints are named beside link_base's frame id, e.g. "arm/joint1" under the namespace "arm".

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Sender};
use std::thread::JoinHandle;
use std::time::{SystemTime, UNIX_EPOCH};

use tokio::runtime::Handle;

use crate::arm::Arm;
use crate::config::Config;
use crate::driver::{Command, Driver, Reading, Sink};
use crate::lcm_msgs::sensor_msgs::JointState;
use crate::lcm_msgs::std_msgs::{Bool, Header, Time};
use dimos_module::{Frames, Output, Tf};

use crate::estimate::{Estimate, TfAngles};

/// The USD frame every joint name is put beside.
const BASE_ROLE: &str = "link_base";
const GRIPPER_JOINT: &str = "drive_joint";

/// This arm's joint names on the graph, in the arm's order, and the gripper's.
#[derive(Debug, Clone)]
pub struct Joints {
    pub arm: Vec<String>,
    pub gripper: String,
}

impl Joints {
    /// `dof` arm joints and the gripper, beside `base_frame` (link_base's frame id).
    pub fn new(base_frame: &str, dof: usize) -> Joints {
        let prefix = base_frame.strip_suffix(BASE_ROLE).unwrap_or_else(|| {
            panic!("the {BASE_ROLE} role's frame {base_frame:?} does not end in {BASE_ROLE}")
        });
        Joints {
            arm: (1..=dof).map(|i| format!("{prefix}joint{i}")).collect(),
            gripper: format!("{prefix}{GRIPPER_JOINT}"),
        }
    }

    /// The command in `msg`'s `values` (its positions or its velocities), by joint name.
    pub fn command(&self, msg: &JointState, velocity: bool) -> Result<Command, String> {
        let values = if velocity {
            &msg.velocity
        } else {
            &msg.position
        };
        if values.len() != msg.name.len() {
            let field = if velocity { "velocities" } else { "positions" };
            return Err(format!(
                "{} names but {} {field}",
                msg.name.len(),
                values.len()
            ));
        }
        let mut arm = vec![None; self.arm.len()];
        let mut gripper = None;
        for (name, value) in msg.name.iter().zip(values) {
            if let Some(i) = self.arm.iter().position(|joint| joint == name) {
                arm[i] = Some(*value);
            } else if *name == self.gripper {
                gripper = Some(*value);
            } else {
                return Err(format!(
                    "{name:?} is not one of this arm's joints ({:?}, {:?})",
                    self.arm, self.gripper
                ));
            }
        }
        if velocity {
            // A coordinator jogging the arm by speed tells the gripper 0 too.
            if gripper.is_some_and(|speed| speed != 0.0) {
                return Err(format!("{} takes a position, not a speed", self.gripper));
            }
            Ok(Command::Velocity { arm })
        } else {
            Ok(Command::Position { arm, gripper })
        }
    }
}

/// Everything the module struct holds besides its ports, the same for both arms.
#[derive(Default)]
pub struct State {
    joints: Option<Joints>,
    commands: Option<Sender<Command>>,
    thread: Option<JoinHandle<()>>,
    /// Logged once: commands dropped because the arm's thread has ended.
    ended_logged: AtomicBool,
}

impl State {
    /// Connect and start the thread that owns the arm; a failure to connect ends the module.
    pub async fn start(
        &mut self,
        config: &Config,
        frames: &Frames,
        tf: &Tf,
        dof: usize,
        joint_state: Output<JointState>,
    ) {
        let joints = Joints::new(&frames[BASE_ROLE], dof);
        let connecting = config.clone();
        let tf = tf.clone();
        let driver = tokio::task::spawn_blocking(move || {
            let arm = Arm::connect(&connecting.ip, connecting.timeouts())?;
            let estimate: Option<Box<dyn Estimate>> = connecting.joints_from_tf.then(|| {
                Box::new(TfAngles::new(
                    tf,
                    connecting.tf_joints.clone(),
                    connecting.stale_after_s(),
                )) as Box<dyn Estimate>
            });
            Driver::connect(connecting, dof, arm, estimate)
        })
        .await
        .expect("the connect task panicked");
        let mut driver = driver.unwrap_or_else(|err| panic!("xArm{dof} at {}: {err}", config.ip));
        tracing::info!(ip = %config.ip, ?joints, "xArm connected");

        let (commands, received) = mpsc::channel();
        let mut sink = JointStateSink {
            handle: Handle::current(),
            output: joint_state,
            joints: joints.clone(),
        };
        self.thread = Some(std::thread::spawn(move || {
            driver.run(&received, &mut sink);
            driver.stop();
        }));
        self.joints = Some(joints);
        self.commands = Some(commands);
    }

    pub fn send(&self, msg: &JointState, velocity: bool) {
        let (Some(joints), Some(commands)) = (&self.joints, &self.commands) else {
            return;
        };
        match joints.command(msg, velocity) {
            Ok(command) => self.deliver(commands, command),
            Err(why) => tracing::warn!(%why, "xArm command dropped"),
        }
    }

    pub fn clear_errors(&self, msg: &Bool) {
        if let (true, Some(commands)) = (msg.data, &self.commands) {
            self.deliver(commands, Command::ClearErrors);
        }
    }

    /// Hand `command` to the arm's thread; once that thread has ended (the arm was lost) nothing can carry it out.
    fn deliver(&self, commands: &Sender<Command>, command: Command) {
        if commands.send(command).is_err() && !self.ended_logged.swap(true, Ordering::Relaxed) {
            tracing::warn!("xArm commands are dropped: the connection to the arm has ended");
        }
    }

    /// Close the command channel, which ends the thread; it stops the arm on its way out.
    pub async fn stop(&mut self) {
        self.commands = None;
        if let Some(thread) = self.thread.take() {
            match tokio::task::spawn_blocking(move || thread.join()).await {
                Ok(Ok(())) => {}
                Ok(Err(_)) => tracing::error!("the xArm thread panicked"),
                Err(err) => tracing::error!(%err, "joining the xArm thread failed"),
            }
        }
    }
}

/// Readings onto `joint_state`: the arm joints, and the gripper (which reports no speed or effort) on its own.
struct JointStateSink {
    handle: Handle,
    output: Output<JointState>,
    joints: Joints,
}

impl Sink for JointStateSink {
    fn reading(&mut self, reading: &Reading) -> bool {
        let header = header_now();
        let mut messages = vec![JointState {
            header: header.clone(),
            name: self.joints.arm.clone(),
            position: reading.joints.position.clone(),
            velocity: reading.joints.velocity.clone(),
            effort: reading.joints.effort.clone(),
        }];
        if let Some(gripper) = reading.gripper {
            messages.push(JointState {
                header,
                name: vec![self.joints.gripper.clone()],
                position: vec![gripper],
                ..Default::default()
            });
        }
        for msg in &messages {
            if let Err(err) = self.handle.block_on(self.output.publish(msg)) {
                tracing::info!(%err, "joint_state output closed; the module is stopping");
                return false;
            }
        }
        true
    }
}

fn header_now() -> Header {
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    Header {
        stamp: Time {
            sec: now.as_secs() as i32,
            nsec: now.subsec_nanos() as i32,
        },
        ..Default::default()
    }
}

/// One arm's module struct, for a driver to stamp out with its name and joint count: the same ports, config and state for every arm.
#[macro_export]
macro_rules! xarm_module {
    ($name:ident, $dof:expr) => {
        #[derive(dimos_module::Module)]
        #[module(
                    traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE),
                    setup = start,
                    teardown = stop
                )]
        pub struct $name {
            #[input(decode = $crate::lcm_msgs::sensor_msgs::JointState::decode, handler = on_position_command)]
            position_command: dimos_module::Input<$crate::lcm_msgs::sensor_msgs::JointState>,
            #[input(decode = $crate::lcm_msgs::sensor_msgs::JointState::decode, handler = on_velocity_command)]
            velocity_command: dimos_module::Input<$crate::lcm_msgs::sensor_msgs::JointState>,
            #[input(decode = $crate::lcm_msgs::std_msgs::Bool::decode, handler = on_clear_errors)]
            clear_errors: dimos_module::Input<$crate::lcm_msgs::std_msgs::Bool>,

            #[output(encode = $crate::lcm_msgs::sensor_msgs::JointState::encode)]
            joint_state: dimos_module::Output<$crate::lcm_msgs::sensor_msgs::JointState>,

            #[config]
            config: $crate::config::Config,

            // Its USD's frame ids by role; the joint names sit beside link_base's.
            #[frames]
            frames: dimos_module::Frames,

            // Where JointEstimator says the joints are, which joint targets go by.
            #[tf]
            tf: dimos_module::Tf,

            state: $crate::module::State,
        }

        impl $name {
            async fn start(&mut self) {
                self.state
                    .start(&self.config, &self.frames, &self.tf, $dof, self.joint_state.clone())
                    .await;
            }

            async fn stop(&mut self) {
                self.state.stop().await;
            }

            async fn on_position_command(&mut self, msg: $crate::lcm_msgs::sensor_msgs::JointState) {
                self.state.send(&msg, false);
            }

            async fn on_velocity_command(&mut self, msg: $crate::lcm_msgs::sensor_msgs::JointState) {
                self.state.send(&msg, true);
            }

            async fn on_clear_errors(&mut self, msg: $crate::lcm_msgs::std_msgs::Bool) {
                self.state.clear_errors(&msg);
            }
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    // The drivers' own expansion, checked here where the macro lives.
    #[allow(dead_code)]
    mod expands {
        crate::xarm_module!(XArm6, 6);
    }

    fn joints() -> Joints {
        Joints::new("arm/link_base", 6)
    }

    #[test]
    fn joint_names_sit_beside_link_base() {
        let joints = joints();
        assert_eq!(joints.arm[0], "arm/joint1");
        assert_eq!(joints.arm[5], "arm/joint6");
        assert_eq!(joints.gripper, "arm/drive_joint");
    }

    #[test]
    fn position_command_by_name() {
        let msg = JointState {
            name: vec!["arm/joint3".into(), "arm/drive_joint".into()],
            position: vec![0.5, 0.2],
            ..Default::default()
        };
        let Command::Position { arm, gripper } = joints().command(&msg, false).unwrap() else {
            panic!("not a position command");
        };
        assert_eq!(arm, vec![None, None, Some(0.5), None, None, None]);
        assert_eq!(gripper, Some(0.2));
    }

    #[test]
    fn foreign_joint_is_refused() {
        let msg = JointState {
            name: vec!["other/joint1".into()],
            position: vec![0.0],
            ..Default::default()
        };
        assert!(joints().command(&msg, false).is_err());
    }

    #[test]
    fn gripper_speed_is_refused() {
        let msg = JointState {
            name: vec!["arm/drive_joint".into()],
            velocity: vec![0.1],
            ..Default::default()
        };
        assert!(joints().command(&msg, true).is_err());
    }
}
