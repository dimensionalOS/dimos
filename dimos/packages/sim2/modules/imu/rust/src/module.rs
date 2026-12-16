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

//! The IMU twins as native modules: SimImu (imu), and SimImuAngles (imu, and its orientation as roll, pitch, yaw in degrees on imu_rpy, as a Yesense writes it).

use std::sync::PoisonError;

use ciborium::Value;
use dimos_module::lcm_msgs::geometry_msgs::Vector3;
use dimos_module::lcm_msgs::sensor_msgs::Imu;
use dimos_module::nalgebra::{Quaternion, UnitQuaternion};
use dimos_module::{native_config, rpc_methods, Input, Module, Output, RpcInbox};
use sim2_world::lcm_msgs::world_msgs::WorldObservations;
use tokio::task::JoinHandle;
use tracing::warn;

use crate::twin::{read_forever, SharedTwin};

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// Readings per second of wall time.
    #[validate(range(exclusive_min = 0.0))]
    rate_hz: f64,
    /// Seconds a reading's stamp (the world time it read) may be off wall time and still go out.
    #[validate(range(min = 0.0))]
    stamp_tolerance: f64,
}

/// Ride the entity `frame_on_body` names: the arguments both twins' `ride` rpc takes.
fn ride(
    twin: &SharedTwin,
    snapshot: Value,
    entity: String,
    frame_on_body: Vec<f64>,
    frame_id: String,
) -> Result<(), String> {
    let on_body: [f64; 7] = frame_on_body.try_into().map_err(|given: Vec<f64>| {
        format!(
            "frame_on_body is x, y, z, qx, qy, qz, qw, not {} numbers",
            given.len()
        )
    })?;
    twin.lock()
        .unwrap_or_else(PoisonError::into_inner)
        .ride(&snapshot, entity, on_body, frame_id)
}

async fn publish(output: &Output<Imu>, imu: &Imu) {
    if let Err(error) = output.publish(imu).await {
        warn!(%error, "cannot publish the IMU reading");
    }
}

#[derive(Module)]
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE))]
pub struct SimImu {
    #[input(decode = WorldObservations::decode)]
    world_observations: Input<WorldObservations>,
    #[output(encode = Imu::encode)]
    imu: Output<Imu>,
    #[config]
    config: Config,
    #[rpc]
    rpc: RpcInbox,
    twin: SharedTwin,
    reading: Option<JoinHandle<()>>,
}

#[rpc_methods]
impl SimImu {
    async fn start(&mut self) -> Result<(), String> {
        let output = self.imu.clone();
        let reads = read_forever(
            self.twin.clone(),
            self.config.rate_hz,
            self.config.stamp_tolerance,
            move |imu| {
                let output = output.clone();
                async move { publish(&output, &imu).await }
            },
        );
        if let Some(old) = self.reading.replace(tokio::spawn(reads)) {
            old.abort();
        }
        Ok(())
    }

    async fn stop(&mut self) -> Result<(), String> {
        if let Some(reading) = self.reading.take() {
            reading.abort();
        }
        Ok(())
    }

    /// Ride `entity`'s body at `frame_on_body` (x, y, z, qx, qy, qz, qw), stamped `frame_id`, with the world's `snapshot` of what it said before this twin listened.
    async fn ride(
        &mut self,
        snapshot: Value,
        entity: String,
        frame_on_body: Vec<f64>,
        frame_id: String,
    ) -> Result<(), String> {
        ride(&self.twin, snapshot, entity, frame_on_body, frame_id)
    }
}

impl SimImu {
    async fn handle_world_observations(&mut self, message: WorldObservations) {
        self.twin
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .apply(&message);
    }
}

/// Roll, pitch, yaw (deg) of `imu`'s orientation, extrinsic about x, y, z.
fn angles(imu: &Imu) -> Vector3 {
    let q = &imu.orientation;
    let (roll, pitch, yaw) =
        UnitQuaternion::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z)).euler_angles();
    Vector3 {
        x: roll.to_degrees(),
        y: pitch.to_degrees(),
        z: yaw.to_degrees(),
    }
}

#[derive(Module)]
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE))]
pub struct SimImuAngles {
    #[input(decode = WorldObservations::decode)]
    world_observations: Input<WorldObservations>,
    #[output(encode = Imu::encode)]
    imu: Output<Imu>,
    #[output(encode = Vector3::encode)]
    imu_rpy: Output<Vector3>,
    #[config]
    config: Config,
    #[rpc]
    rpc: RpcInbox,
    twin: SharedTwin,
    reading: Option<JoinHandle<()>>,
}

#[rpc_methods]
impl SimImuAngles {
    async fn start(&mut self) -> Result<(), String> {
        let (output, rpy) = (self.imu.clone(), self.imu_rpy.clone());
        let reads = read_forever(
            self.twin.clone(),
            self.config.rate_hz,
            self.config.stamp_tolerance,
            move |imu| {
                let (output, rpy) = (output.clone(), rpy.clone());
                async move {
                    publish(&output, &imu).await;
                    if let Err(error) = rpy.publish(&angles(&imu)).await {
                        warn!(%error, "cannot publish the IMU angles");
                    }
                }
            },
        );
        if let Some(old) = self.reading.replace(tokio::spawn(reads)) {
            old.abort();
        }
        Ok(())
    }

    async fn stop(&mut self) -> Result<(), String> {
        if let Some(reading) = self.reading.take() {
            reading.abort();
        }
        Ok(())
    }

    /// Ride `entity`'s body at `frame_on_body` (x, y, z, qx, qy, qz, qw), stamped `frame_id`, with the world's `snapshot` of what it said before this twin listened.
    async fn ride(
        &mut self,
        snapshot: Value,
        entity: String,
        frame_on_body: Vec<f64>,
        frame_id: String,
    ) -> Result<(), String> {
        ride(&self.twin, snapshot, entity, frame_on_body, frame_id)
    }
}

impl SimImuAngles {
    async fn handle_world_observations(&mut self, message: WorldObservations) {
        self.twin
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .apply(&message);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_6;

    #[test]
    fn angles_are_scipy_s_extrinsic_xyz_in_degrees() {
        // Rotation.from_euler("xyz", [30, -20, 10], degrees=True).as_quat(), what the Python twin turned back into angles.
        let q =
            UnitQuaternion::from_euler_angles(FRAC_PI_6, -20f64.to_radians(), 10f64.to_radians());
        let imu = Imu {
            orientation: dimos_module::lcm_msgs::geometry_msgs::Quaternion {
                x: q.i,
                y: q.j,
                z: q.k,
                w: q.w,
            },
            ..Imu::default()
        };
        let rpy = angles(&imu);
        assert!(
            (rpy.x - 30.0).abs() < 1e-9
                && (rpy.y + 20.0).abs() < 1e-9
                && (rpy.z - 10.0).abs() < 1e-9
        );
    }
}
