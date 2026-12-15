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

//! Unitree's walking controller via its sport service: cmd_vel, fsm_command and fsm_id, plus rt/lowstate out.

use futures::StreamExt;
use rustdds::dds::statusevents::StatusEvented;
use serde_json::json;
use tokio::sync::{mpsc, watch};
use tracing::{info, warn};

use dimos_module::{native_config, Input, Module, Output};

use crate::dds::Dds;
use crate::motion_switcher::{self, MotionSwitcher};
use crate::rpc::{Reply, ServiceClient};
use crate::state::StateOutputs;
use crate::wire::{LowState, LOW_STATE_TYPE};
use dimos_module::lcm_msgs::geometry_msgs::Twist;
use dimos_module::lcm_msgs::sensor_msgs::{Imu, JointState};
use dimos_module::lcm_msgs::std_msgs::{Int32, String as StringMsg};

const SPORT_SERVICE: &str = "sport";
const GET_FSM_ID: i64 = 7001;
const SET_FSM_ID: i64 = 7101;
const SET_VELOCITY: i64 = 7105;

/// The controller states `fsm_command` takes, by Unitree's FSM ids.
pub const FSM_STATES: [(&str, i32); 7] = [
    ("zero_torque", 0),
    ("damp", 1),
    ("sit", 3),
    ("walk", 200),
    ("start", 500),
    ("lie_to_stand", 702),
    ("squat_stand_toggle", 706),
];

pub fn fsm_id(name: &str) -> Option<i32> {
    FSM_STATES
        .iter()
        .find(|(state, _)| *state == name)
        .map(|(_, id)| *id)
}

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// DDS domain of the robot's services.
    #[validate(range(max = 232))]
    domain_id: u16,
    /// The motion switcher mode whose controller walks (Unitree's "ai").
    motion_mode: String,
    /// Seconds the robot keeps each velocity, so it stops this long after the last cmd_vel.
    #[validate(range(exclusive_min = 0.0))]
    command_timeout_s: f64,
    /// Seconds between checks of the motion switcher while it is not yet in motion_mode.
    #[validate(range(exclusive_min = 0.0))]
    switch_recheck_s: f64,
    /// The pelvis IMU's frame.
    imu_frame_id: String,
}

#[derive(Module)]
#[module(setup = start, teardown = stop)]
pub struct G1HighLevel {
    #[input(decode = Twist::decode, handler = on_cmd_vel)]
    cmd_vel: Input<Twist>,
    #[input(decode = StringMsg::decode, handler = on_fsm_command)]
    fsm_command: Input<StringMsg>,

    #[output(encode = Int32::encode)]
    fsm_id: Output<Int32>,
    #[output(encode = JointState::encode)]
    joint_state: Output<JointState>,
    #[output(encode = Imu::encode)]
    pelvis_imu: Output<Imu>,

    #[config]
    config: Config,

    velocity: Option<watch::Sender<Option<[f64; 3]>>>,
    fsm: Option<mpsc::UnboundedSender<i32>>,
    stop_tx: Option<watch::Sender<bool>>,
    task: Option<tokio::task::JoinHandle<()>>,
}

#[derive(Clone)]
struct Outputs {
    fsm_id: Output<Int32>,
    state: StateOutputs,
}

impl G1HighLevel {
    async fn start(&mut self) {
        let (velocity, velocity_rx) = watch::channel(None);
        let (fsm, fsm_rx) = mpsc::unbounded_channel();
        let (stop_tx, stop_rx) = watch::channel(false);
        let outputs = Outputs {
            fsm_id: self.fsm_id.clone(),
            state: StateOutputs {
                joint_state: self.joint_state.clone(),
                pelvis_imu: self.pelvis_imu.clone(),
                imu_frame_id: self.config.imu_frame_id.clone(),
            },
        };
        let config = self.config.clone();
        self.task = Some(tokio::spawn(async move {
            if let Err(error) = run(config, outputs, velocity_rx, fsm_rx, stop_rx).await {
                warn!(%error, "the G1 sport client stopped");
            }
        }));
        self.velocity = Some(velocity);
        self.fsm = Some(fsm);
        self.stop_tx = Some(stop_tx);
    }

    async fn stop(&mut self) {
        if let Some(stop) = self.stop_tx.take() {
            stop.send_replace(true);
        }
        if let Some(task) = self.task.take() {
            if let Err(error) = task.await {
                warn!(%error, "the G1 sport client panicked");
            }
        }
    }

    async fn on_cmd_vel(&mut self, msg: Twist) {
        if let Some(velocity) = &self.velocity {
            velocity.send_replace(Some([msg.linear.x, msg.linear.y, msg.angular.z]));
        }
    }

    async fn on_fsm_command(&mut self, msg: StringMsg) {
        let Some(id) = fsm_id(&msg.data) else {
            let known: Vec<_> = FSM_STATES.iter().map(|(name, _)| *name).collect();
            warn!(command = %msg.data, ?known, "unknown fsm_command");
            return;
        };
        if let Some(Err(error)) = self.fsm.as_ref().map(|fsm| fsm.send(id)) {
            warn!(%error, "the sport client is not running; fsm_command dropped");
        }
    }
}

fn velocity_request(velocity: [f64; 3], duration_s: f64) -> String {
    json!({ "velocity": velocity, "duration": duration_s }).to_string()
}

async fn run(
    config: Config,
    outputs: Outputs,
    mut velocity: watch::Receiver<Option<[f64; 3]>>,
    mut fsm: mpsc::UnboundedReceiver<i32>,
    mut stop: watch::Receiver<bool>,
) -> Result<(), String> {
    let dds = Dds::open(config.domain_id)?;
    let mut sport = ServiceClient::open(&dds, SPORT_SERVICE)?;
    let mut switcher = MotionSwitcher::open(
        &dds,
        Some(config.motion_mode.clone()),
        std::time::Duration::from_secs_f64(config.switch_recheck_s),
    )?;
    let mut low_state = dds.reader::<LowState>("rt/lowstate", LOW_STATE_TYPE)?;
    sport.query(GET_FSM_ID, "{}".into());
    info!(motion_mode = %config.motion_mode, "G1 sport client up");
    let listener = dds.participant().status_listener();
    let mut events = listener.as_async_status_stream();
    loop {
        tokio::select! {
            _ = stop.changed() => break,
            Some(event) = events.next() => {
                sport.on_event(&event);
                switcher.client.on_event(&event);
            }
            Ok(()) = velocity.changed() => {
                if let Some(command) = *velocity.borrow_and_update() {
                    sport.command(SET_VELOCITY, velocity_request(command, config.command_timeout_s), false);
                }
            }
            Some(id) = fsm.recv() => {
                sport.command(SET_FSM_ID, json!({ "data": id }).to_string(), true);
            }
            Some(Ok(sample)) = sport.responses.next() => {
                if let Some(reply) = sport.accept(sample.into_value()) {
                    on_sport_reply(&mut sport, &outputs, reply).await;
                }
            }
            Some(Ok(sample)) = switcher.client.responses.next() => switcher.on_response(sample.into_value()),
            _ = motion_switcher::until(switcher.next_check) => switcher.check(),
            Some(Ok(sample)) = low_state.next() => outputs.state.publish(&sample.into_value()).await,
        }
    }
    sport.command(
        SET_VELOCITY,
        velocity_request([0.0; 3], config.command_timeout_s),
        false,
    );
    Ok(())
}

async fn on_sport_reply(sport: &mut ServiceClient, outputs: &Outputs, reply: Reply) {
    if reply.code != 0 {
        warn!(api_id = reply.api_id, code = reply.code, data = %reply.data, "the sport service refused a request");
        return;
    }
    match reply.api_id {
        SET_FSM_ID => {
            sport.query(GET_FSM_ID, "{}".into());
        }
        GET_FSM_ID => {
            match motion_switcher::json_field(&reply.data, "data").and_then(|v| v.as_i64()) {
                Some(id) => {
                    if let Err(error) = outputs.fsm_id.publish(&Int32 { data: id as i32 }).await {
                        warn!(%error, "cannot publish fsm_id");
                    }
                }
                None => warn!(data = %reply.data, "cannot read the FSM id"),
            }
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn velocity_request_is_unitrees_json() {
        let request: serde_json::Value =
            serde_json::from_str(&velocity_request([0.3, 0.0, -0.1], 0.5)).unwrap();
        assert_eq!(
            request,
            json!({ "velocity": [0.3, 0.0, -0.1], "duration": 0.5 })
        );
    }

    #[test]
    fn pythons_default_config_parses() {
        let config: Config =
            serde_json::from_str(include_str!("../tests/fixtures/high_level_config.json"))
                .expect("python's config dump parses");
        assert_eq!(config.motion_mode, "ai");
    }

    #[test]
    fn fsm_names_are_unitrees_ids() {
        assert_eq!(fsm_id("damp"), Some(1));
        assert_eq!(fsm_id("squat_stand_toggle"), Some(706));
        assert_eq!(fsm_id("fly"), None);
    }
}
