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

//! The 29 joints on rt/lowcmd, one command per rt/lowstate once the vendor controller is released; damps without a fresh joint_command.

use std::time::Duration;

use futures::StreamExt;
use rustdds::dds::statusevents::StatusEvented;
use tokio::sync::{mpsc, watch};
use tokio::time::Instant;
use tracing::{info, warn};
use validator::ValidationError;

use dimos_module::{native_config, Input, Module, Output};

use crate::crc;
use crate::dds::Dds;
use crate::motion_switcher::{self, MotionSwitcher};
use crate::state::{self, StateOutputs, JOINT_NAMES};
use crate::wire::{LowCmd, LowState, MotorCmd, LOW_CMD_TYPE, LOW_STATE_TYPE};
use dimos_module::lcm_msgs::sensor_msgs::{Imu, JointState};

/// Unitree's motor mode that takes commands (0 is off).
const MOTOR_ENABLED: u8 = 1;

#[native_config]
#[derive(Clone)]
#[validate(schema(function = "validate_gains"))]
pub struct Config {
    /// DDS domain of rt/lowcmd and rt/lowstate.
    #[validate(range(max = 232))]
    domain_id: u16,
    /// Position and velocity gains per joint, in motor order.
    kp: Vec<f32>,
    kd: Vec<f32>,
    /// Velocity gain of every motor once commands stop.
    #[validate(range(min = 0.0))]
    damping_kd: f32,
    /// Seconds after the last joint_command before the motors only damp.
    #[validate(range(exclusive_min = 0.0))]
    command_timeout_s: f64,
    /// Seconds between checks of the motion switcher while the vendor controller is not yet released.
    #[validate(range(exclusive_min = 0.0))]
    switch_recheck_s: f64,
    /// The pelvis IMU's frame.
    imu_frame_id: String,
}

fn validate_gains(config: &Config) -> Result<(), ValidationError> {
    if config.kp.len() != JOINT_NAMES.len() || config.kd.len() != JOINT_NAMES.len() {
        return Err(ValidationError::new("kp_and_kd_need_one_gain_per_joint"));
    }
    Ok(())
}

#[derive(Module)]
#[module(setup = start, teardown = stop)]
pub struct G1Joints {
    #[input(decode = JointState::decode, handler = on_joint_command)]
    joint_command: Input<JointState>,

    #[output(encode = JointState::encode)]
    joint_state: Output<JointState>,
    #[output(encode = Imu::encode)]
    pelvis_imu: Output<Imu>,

    #[config]
    config: Config,

    commands: Option<mpsc::UnboundedSender<JointState>>,
    stop_tx: Option<watch::Sender<bool>>,
    task: Option<tokio::task::JoinHandle<()>>,
}

impl G1Joints {
    async fn start(&mut self) {
        let (commands, commands_rx) = mpsc::unbounded_channel();
        let (stop_tx, stop_rx) = watch::channel(false);
        let outputs = StateOutputs {
            joint_state: self.joint_state.clone(),
            pelvis_imu: self.pelvis_imu.clone(),
            imu_frame_id: self.config.imu_frame_id.clone(),
        };
        let config = self.config.clone();
        self.task = Some(tokio::spawn(async move {
            if let Err(error) = run(config, outputs, commands_rx, stop_rx).await {
                warn!(%error, "the G1 joint controller stopped");
            }
        }));
        self.commands = Some(commands);
        self.stop_tx = Some(stop_tx);
    }

    async fn stop(&mut self) {
        if let Some(stop) = self.stop_tx.take() {
            stop.send_replace(true);
        }
        if let Some(task) = self.task.take() {
            if let Err(error) = task.await {
                warn!(%error, "the G1 joint controller panicked");
            }
        }
    }

    async fn on_joint_command(&mut self, msg: JointState) {
        if let Some(commands) = &self.commands {
            if commands.send(msg).is_err() {
                warn!("the joint controller is not running; joint_command dropped");
            }
        }
    }
}

/// Per-joint position, velocity and torque targets, in motor order.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Targets {
    pub q: [f32; JOINT_NAMES.len()],
    pub dq: [f32; JOINT_NAMES.len()],
    pub tau: [f32; JOINT_NAMES.len()],
}

impl Targets {
    /// Holding still where `measured` says the joints are.
    pub fn holding(measured: &LowState) -> Self {
        let mut targets = Self::default();
        for (q, motor) in targets.q.iter_mut().zip(&measured.motor_state) {
            *q = motor.q;
        }
        targets
    }

    /// `command`'s joints, by name, over these; returns the names it does not know.
    pub fn apply(&mut self, command: &JointState) -> Vec<String> {
        let mut unknown = Vec::new();
        for (i, name) in command.name.iter().enumerate() {
            let Some(motor) = state::motor_index(name) else {
                unknown.push(name.clone());
                continue;
            };
            if let Some(q) = command.position.get(i) {
                self.q[motor] = *q as f32;
            }
            self.dq[motor] = command.velocity.get(i).copied().unwrap_or_default() as f32;
            self.tau[motor] = command.effort.get(i).copied().unwrap_or_default() as f32;
        }
        unknown
    }
}

/// The rt/lowcmd for `targets` (or damping only, without), signed.
pub fn low_cmd(config: &Config, mode_machine: u8, targets: Option<&Targets>) -> LowCmd {
    let mut cmd = LowCmd {
        mode_machine,
        ..LowCmd::default()
    };
    for (motor, slot) in cmd.motor_cmd.iter_mut().take(JOINT_NAMES.len()).enumerate() {
        *slot = match targets {
            Some(targets) => MotorCmd {
                mode: MOTOR_ENABLED,
                q: targets.q[motor],
                dq: targets.dq[motor],
                tau: targets.tau[motor],
                kp: config.kp[motor],
                kd: config.kd[motor],
                reserve: 0,
            },
            None => MotorCmd {
                mode: MOTOR_ENABLED,
                kd: config.damping_kd,
                ..MotorCmd::default()
            },
        };
    }
    crc::sign(cmd)
}

async fn run(
    config: Config,
    outputs: StateOutputs,
    mut commands: mpsc::UnboundedReceiver<JointState>,
    mut stop: watch::Receiver<bool>,
) -> Result<(), String> {
    let dds = Dds::open(config.domain_id)?;
    let low_cmd_writer = dds.writer::<LowCmd>("rt/lowcmd", LOW_CMD_TYPE)?;
    let mut low_state = dds.reader::<LowState>("rt/lowstate", LOW_STATE_TYPE)?;
    let mut switcher =
        MotionSwitcher::open(&dds, None, Duration::from_secs_f64(config.switch_recheck_s))?;
    let command_timeout = Duration::from_secs_f64(config.command_timeout_s);
    let mut measured: Option<LowState> = None;
    let mut targets: Option<Targets> = None;
    let mut last_command: Option<Instant> = None;
    let write = |cmd: LowCmd| {
        if let Err(error) = low_cmd_writer.write(cmd, None) {
            warn!(?error, "cannot write rt/lowcmd");
        }
    };
    info!("G1 joint controller up; releasing the vendor controller");
    let listener = dds.participant().status_listener();
    let mut events = listener.as_async_status_stream();
    loop {
        tokio::select! {
            _ = stop.changed() => break,
            Some(event) = events.next() => {
                switcher.client.on_event(&event);
            }
            Some(command) = commands.recv() => {
                let Some(measured) = &measured else {
                    warn!("joint_command before any rt/lowstate; ignored");
                    continue;
                };
                // after damping, joints the command leaves out hold where they are now, not an old target
                let resuming = !last_command.is_some_and(|sent| sent.elapsed() < command_timeout);
                if resuming {
                    targets = None;
                }
                let current = targets.get_or_insert_with(|| Targets::holding(measured));
                let unknown = current.apply(&command);
                if !unknown.is_empty() {
                    warn!(?unknown, "joint_command names joints the G1 does not have");
                }
                last_command = Some(Instant::now());
            }
            Some(Ok(sample)) = low_state.next() => {
                let state = sample.into_value();
                // the firmware's own state rate paces the commands
                if switcher.ready() {
                    let fresh = last_command.is_some_and(|sent| sent.elapsed() < command_timeout);
                    write(low_cmd(&config, state.mode_machine, targets.as_ref().filter(|_| fresh)));
                }
                outputs.publish(&state).await;
                measured = Some(state);
            }
            Some(Ok(sample)) = switcher.client.responses.next() => switcher.on_response(sample.into_value()),
            _ = motion_switcher::until(switcher.next_check) => switcher.check(),
        }
    }
    if let (Some(state), true) = (&measured, switcher.ready()) {
        write(low_cmd(&config, state.mode_machine, None));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> Config {
        Config {
            domain_id: 0,
            kp: (0..JOINT_NAMES.len()).map(|i| 40.0 + i as f32).collect(),
            kd: vec![1.0; JOINT_NAMES.len()],
            damping_kd: 2.0,
            command_timeout_s: 0.1,
            switch_recheck_s: 1.0,
            imu_frame_id: "imu".into(),
        }
    }

    #[test]
    fn a_command_moves_only_the_joints_it_names() {
        let mut measured = LowState::default();
        measured.motor_state[3].q = 0.7;
        measured.motor_state[18].q = -0.2;
        let mut targets = Targets::holding(&measured);
        let unknown = targets.apply(&JointState {
            name: vec!["left_elbow_joint".into(), "tail_joint".into()],
            position: vec![1.25, 0.0],
            velocity: vec![0.5, 0.0],
            effort: vec![],
            ..JointState::default()
        });
        assert_eq!(unknown, vec!["tail_joint".to_string()]);
        assert_eq!(targets.q[18], 1.25);
        assert_eq!(targets.dq[18], 0.5);
        assert_eq!(targets.tau[18], 0.0);
        assert_eq!(targets.q[3], 0.7);
    }

    #[test]
    fn low_cmd_carries_targets_gains_and_a_valid_crc() {
        let mut targets = Targets::default();
        targets.q[18] = 1.25;
        let cmd = low_cmd(&config(), 5, Some(&targets));
        assert_eq!(cmd.mode_machine, 5);
        assert_eq!(cmd.motor_cmd[18].q, 1.25);
        assert_eq!(cmd.motor_cmd[18].kp, 58.0);
        assert_eq!(cmd.motor_cmd[18].mode, MOTOR_ENABLED);
        assert_eq!(cmd.motor_cmd[JOINT_NAMES.len()], MotorCmd::default());
        assert_eq!(crc::sign(LowCmd { crc: 0, ..cmd }).crc, cmd.crc);
    }

    #[test]
    fn without_targets_every_motor_only_damps() {
        let cmd = low_cmd(&config(), 5, None);
        for motor in &cmd.motor_cmd[..JOINT_NAMES.len()] {
            assert_eq!(
                (motor.kp, motor.kd, motor.q, motor.tau),
                (0.0, 2.0, 0.0, 0.0)
            );
        }
    }

    #[test]
    fn pythons_default_config_parses_and_has_every_gain() {
        let config: Config =
            serde_json::from_str(include_str!("../tests/fixtures/joints_config.json"))
                .expect("python's config dump parses");
        assert!(validate_gains(&config).is_ok());
    }

    #[test]
    fn gains_must_cover_every_joint() {
        let mut short = config();
        short.kp.pop();
        assert!(validate_gains(&short).is_err());
        assert!(validate_gains(&config()).is_ok());
    }
}
