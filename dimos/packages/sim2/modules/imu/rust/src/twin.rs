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

//! The IMU's twin of the world: the mirror it keeps, the body it rides, and its readings at its rate.

use std::future::Future;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use ciborium::Value;
use dimos_module::lcm_msgs::geometry_msgs;
use dimos_module::lcm_msgs::sensor_msgs::Imu;
use dimos_module::lcm_msgs::std_msgs::{Header, Time};
use dimos_module::nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion, Vector3};
use sim2_world_mirror::lcm_msgs::world_msgs::WorldObservations;
use sim2_world_mirror::WorldMirror;
use tokio::time::{interval, MissedTickBehavior};
use tracing::warn;

/// The entity whose body holds the IMU fixed, where the IMU sits on it, and the frame it stamps its readings with.
#[derive(Debug, Clone)]
struct Riding {
    entity: String,
    on_body: Isometry3<f64>,
    frame_id: String,
}

#[derive(Debug, Default)]
pub struct Twin {
    mirror: WorldMirror,
    riding: Option<Riding>,
}

pub type SharedTwin = Arc<Mutex<Twin>>;

impl Twin {
    pub fn apply(&mut self, message: &WorldObservations) {
        self.mirror.apply(message);
    }

    /// Ride `entity` at `on_body` (x, y, z, qx, qy, qz, qw), stamped `frame_id`, with the world's `snapshot` for what it said before this twin listened.
    pub fn ride(
        &mut self,
        snapshot: &Value,
        entity: String,
        on_body: [f64; 7],
        frame_id: String,
    ) -> Result<(), String> {
        self.mirror.load_snapshot(snapshot)?;
        let [x, y, z, qx, qy, qz, qw] = on_body;
        let on_body = Isometry3::from_parts(
            Translation3::new(x, y, z),
            UnitQuaternion::from_quaternion(Quaternion::new(qw, qx, qy, qz)),
        );
        self.riding = Some(Riding {
            entity,
            on_body,
            frame_id,
        });
        Ok(())
    }

    /// What it reads now, stamped with the world time of the frame it read: none until it rides a body the world has moved and the world has said its gravity.
    pub fn reading(&self) -> Option<Imu> {
        let riding = self.riding.as_ref()?;
        let reading = self.mirror.imu_reading(&riding.entity, &riding.on_body)?;
        let ts = self.mirror.time();
        let q = reading.orientation.quaternion();
        let vector = |v: Vector3<f64>| geometry_msgs::Vector3 {
            x: v.x,
            y: v.y,
            z: v.z,
        };
        Some(Imu {
            header: Header {
                seq: 0,
                stamp: Time {
                    sec: ts.trunc() as i32,
                    nsec: (ts.fract() * 1e9) as i32,
                },
                frame_id: riding.frame_id.clone(),
            },
            orientation: geometry_msgs::Quaternion {
                x: q.i,
                y: q.j,
                z: q.k,
                w: q.w,
            },
            angular_velocity: vector(reading.angular_velocity),
            linear_acceleration: vector(reading.linear_acceleration),
            ..Imu::default()
        })
    }
}

fn wall_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64()
}

fn stamp_s(imu: &Imu) -> f64 {
    f64::from(imu.header.stamp.sec) + f64::from(imu.header.stamp.nsec) * 1e-9
}

/// A reading every `1 / rate_hz` of wall time, `publish`ed when its stamp is within `tolerance` of wall time: one that is not, the real sensor would have missed.
pub async fn read_forever<F, Fut>(twin: SharedTwin, rate_hz: f64, tolerance: f64, mut publish: F)
where
    F: FnMut(Imu) -> Fut,
    Fut: Future<Output = ()>,
{
    let mut ticks = interval(Duration::from_secs_f64(1.0 / rate_hz));
    // A late tick skips what it missed and the next keeps the schedule, so readings stay at the rate.
    ticks.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut late = false;
    loop {
        ticks.tick().await;
        let reading = twin
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .reading();
        let Some(reading) = reading else { continue };
        let off = wall_s() - stamp_s(&reading);
        if off.abs() > tolerance {
            if !late {
                warn!(
                    frame = %reading.header.frame_id,
                    off_s = off,
                    "imu: the world is off wall time, so its readings are dropped until it is back"
                );
            }
            late = true;
            continue;
        }
        late = false;
        publish(reading).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim2_world_mirror::lcm_msgs::world_msgs::{BodyState, CborKeyValue};
    use sim2_world_mirror::{GRAVITY, WORLD};

    fn text(s: &str) -> Value {
        Value::Text(s.into())
    }

    fn cbor(value: &Value) -> Vec<u8> {
        let mut out = Vec::new();
        ciborium::into_writer(value, &mut out).unwrap();
        out
    }

    fn said(id: i64, key: &str, value: Value) -> CborKeyValue {
        CborKeyValue {
            entity_id: id,
            key: key.into(),
            value: cbor(&value),
        }
    }

    fn empty_snapshot() -> Value {
        Value::Map(vec![
            (text("ts"), Value::Integer(0.into())),
            (text("frame"), Value::Integer(0.into())),
            (text("entities"), Value::Map(vec![])),
        ])
    }

    #[test]
    fn it_reads_nothing_until_it_rides_a_body_the_world_moved_and_then_its_own_frame() {
        let mut twin = Twin::default();
        let gravity = Value::Array([0.0, 0.0, -9.81].map(Value::Float).to_vec());
        twin.apply(&WorldObservations {
            ts: 2_500_000_000,
            frame: 1,
            cbor_key_values: vec![
                said(WORLD, "path", text("world")),
                said(WORLD, GRAVITY, gravity),
                said(1, "path", text("dog")),
            ],
            body_states: vec![BodyState {
                entity_id: 1,
                pose: [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                ..Default::default()
            }],
            ..Default::default()
        });
        assert!(twin.reading().is_none());
        // Upside down on the dog: gravity's reaction reads along its -z.
        twin.ride(
            &empty_snapshot(),
            "dog".into(),
            [0.1, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            "dog/imu".into(),
        )
        .unwrap();
        let imu = twin.reading().unwrap();
        assert_eq!(imu.header.frame_id, "dog/imu");
        assert_eq!(
            (imu.header.stamp.sec, imu.header.stamp.nsec),
            (2, 500_000_000)
        );
        assert!((imu.linear_acceleration.z + 9.81).abs() < 1e-12);
        assert!((imu.orientation.x.abs() - 1.0).abs() < 1e-12);
    }
}
