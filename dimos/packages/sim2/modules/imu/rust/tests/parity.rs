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

//! The twin against the MuJoCo-view SimImu it replaced, on one scripted motion of the toy dog (fixtures/mujoco_view_imu.json, recorded from that SimImu before it was removed, with the world's frame_on_body of its IMU).

use ciborium::Value;
use dimos_module::serde_json::{self, Value as Json};
use sim2_imu::twin::Twin;
use sim2_world::lcm_msgs::world_msgs::{BodyState, CborKeyValue, WorldObservations};
use sim2_world::{GRAVITY, WORLD};

fn numbers(json: &Json) -> Vec<f64> {
    json.as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_f64().unwrap())
        .collect()
}

fn said(id: i64, key: &str, value: Value) -> CborKeyValue {
    let mut bytes = Vec::new();
    ciborium::into_writer(&value, &mut bytes).unwrap();
    CborKeyValue {
        entity_id: id,
        key: key.into(),
        value: bytes,
    }
}

#[test]
fn it_reads_what_the_mujoco_view_did_but_its_accelerometer_is_not_a_step_late() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/mujoco_view_imu.json"
    );
    let recorded: Json = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let gravity = Value::Array(
        numbers(&recorded["gravity"])
            .into_iter()
            .map(Value::Float)
            .collect(),
    );
    let empty = Value::Map(vec![
        (Value::Text("ts".into()), Value::Integer(0.into())),
        (Value::Text("frame".into()), Value::Integer(0.into())),
        (Value::Text("entities".into()), Value::Map(vec![])),
    ]);
    let mut twin = Twin::default();
    let on_body: [f64; 7] = numbers(&recorded["on_body"]).try_into().unwrap();
    let frame = recorded["frame"].as_str().unwrap().to_string();
    twin.ride(
        &empty,
        recorded["entity"].as_str().unwrap().into(),
        on_body,
        frame.clone(),
    )
    .unwrap();
    let start_ns = recorded["start_ns"].as_i64().unwrap();
    let (mut worst_gyro, mut worst_turn, mut worst_accel) = (0.0f64, 0.0f64, 0.0f64);
    let frames = recorded["frames"].as_array().unwrap();
    let readings = recorded["readings"].as_array().unwrap();
    for (k, (moved, old)) in frames.iter().zip(readings).enumerate() {
        let t = moved["t"].as_f64().unwrap();
        let first = k == 0;
        twin.apply(&WorldObservations {
            ts: start_ns + (t * 1e9).round() as i64,
            frame: k as i64 + 1,
            cbor_key_values: if first {
                vec![
                    said(WORLD, "path", Value::Text("world".into())),
                    said(WORLD, GRAVITY, gravity.clone()),
                    said(1, "path", Value::Text("dog".into())),
                ]
            } else {
                vec![]
            },
            body_states: vec![BodyState {
                entity_id: 1,
                pose: numbers(&moved["pose"]).try_into().unwrap(),
                velocity: numbers(&moved["velocity"]).try_into().unwrap(),
                acceleration: numbers(&moved["acceleration"]).try_into().unwrap(),
            }],
            ..Default::default()
        });
        let imu = twin.reading().unwrap();
        assert_eq!(imu.header.frame_id, frame);
        let stamp = f64::from(imu.header.stamp.sec) + f64::from(imu.header.stamp.nsec) * 1e-9;
        assert!((stamp - old["ts"].as_f64().unwrap()).abs() < 1e-6);
        let g = numbers(&old["gyro"]);
        let a = numbers(&old["accel"]);
        let q = numbers(&old["orientation"]);
        let o = &imu.orientation;
        let gyro = [
            imu.angular_velocity.x,
            imu.angular_velocity.y,
            imu.angular_velocity.z,
        ];
        let accel = [
            imu.linear_acceleration.x,
            imu.linear_acceleration.y,
            imu.linear_acceleration.z,
        ];
        worst_gyro = (0..3).fold(worst_gyro, |w, i| w.max((gyro[i] - g[i]).abs()));
        // The same turn whichever sign its quaternion has.
        let dot = o.x * q[0] + o.y * q[1] + o.z * q[2] + o.w * q[3];
        worst_turn = worst_turn.max(1.0 - dot.abs());
        // The view's first reading had no earlier velocity to difference, so it read gravity alone.
        if !first {
            worst_accel = (0..3).fold(worst_accel, |w, i| w.max((accel[i] - a[i]).abs()));
        }
    }
    println!(
        "worst gyro {worst_gyro:e} rad/s, turn {worst_turn:e}, accelerometer {worst_accel:e} m/s²"
    );
    assert!(worst_gyro < 1e-6, "gyro off by {worst_gyro}");
    assert!(worst_turn < 1e-9, "orientation off by {worst_turn}");
    // The view differenced the velocity over the last 5 ms, a half step behind this instant's acceleration: the angular acceleration times it, at most ALPHA*dt*|lever|-sized terms.
    assert!(worst_accel < 2e-2, "accelerometer off by {worst_accel}");
}
