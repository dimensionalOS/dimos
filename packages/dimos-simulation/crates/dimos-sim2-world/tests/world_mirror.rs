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

//! A port of sim2/test_state.py: loss and layout changes on the real wire representation, exercised through WorldMirror.

use dimos_module::lcm_msgs::world_msgs::{CborObservation, WorldState};
use dimos_sim2_world::{
    body_ids, body_names, body_rows, entity_paths, joint_ids, joint_rows, named_world_state,
    unix_time, world_state, BodyRow, JointRow, NamedCbor, WorldMirror, BODY_WIDTH,
};

/// A name as a numeric id: the first 8 bytes of its UTF-8 sha256, as a big-endian signed int64.
fn hashed_id(text: &str) -> i64 {
    use sha2::{Digest, Sha256};
    let digest = Sha256::digest(text.as_bytes());
    let mut bytes = [0u8; 8];
    bytes.copy_from_slice(&digest[..8]);
    i64::from_be_bytes(bytes)
}

/// The path of each joint row, in order.
fn joint_names(state: &WorldState) -> Result<Vec<String>, String> {
    let paths = entity_paths(state)?;
    joint_ids(state)
        .iter()
        .map(|id| {
            paths
                .get(id)
                .cloned()
                .ok_or_else(|| format!("entity {id} has no path"))
        })
        .collect()
}

fn property_id(prop: &CborObservation) -> (i64, &str) {
    (prop.entity_id, prop.key.as_str())
}

/// The producer's side, as sim2/state.py's changes_from: a change packet against `previous`, or the complete one when the shape changed.
fn changes_from(previous: Option<&WorldState>, current: &WorldState) -> Result<WorldState, String> {
    if current.incremental || previous.is_some_and(|p| p.incremental) {
        return Err("changes require complete inputs".into());
    }
    let bodies_now = body_ids(current);
    let joints_now = joint_ids(current);
    let same_shape = previous.is_some_and(|previous| {
        previous.model_revision == current.model_revision
            && body_ids(previous) == bodies_now
            && joint_ids(previous) == joints_now
            && previous
                .cbor_observations
                .iter()
                .map(property_id)
                .eq(current.cbor_observations.iter().map(property_id))
            && previous.sequence < current.sequence
    });
    let Some(previous) = previous.filter(|_| same_shape) else {
        return Ok(current.clone());
    };
    let bodies = body_rows(current);
    let joints = joint_rows(current);
    let prev_bodies = body_rows(previous);
    let prev_joints = joint_rows(previous);
    let changed_bodies: Vec<usize> = (0..bodies.len())
        .filter(|&i| prev_bodies[i] != bodies[i])
        .collect();
    let changed_joints: Vec<usize> = (0..joints.len())
        .filter(|&i| prev_joints[i] != joints[i])
        .collect();
    let properties: Vec<CborObservation> = previous
        .cbor_observations
        .iter()
        .zip(&current.cbor_observations)
        .filter(|(old, new)| old.value != new.value)
        .map(|(_, new)| new.clone())
        .collect();
    if changed_bodies.len() == bodies.len()
        && changed_joints.len() == joints.len()
        && properties.len() == current.cbor_observations.len()
    {
        return Ok(current.clone());
    }
    Ok(world_state(
        current,
        &changed_bodies
            .iter()
            .map(|&i| bodies_now[i])
            .collect::<Vec<i64>>(),
        &changed_bodies
            .iter()
            .map(|&i| bodies[i])
            .collect::<Vec<BodyRow>>(),
        &changed_joints
            .iter()
            .map(|&i| joints_now[i])
            .collect::<Vec<i64>>(),
        &changed_joints
            .iter()
            .map(|&i| joints[i])
            .collect::<Vec<JointRow>>(),
        properties,
        Some(previous.sequence),
    ))
}

// frame()'s ids: its bodies, then its joint, from 1.
const TIN: i64 = 1;
const CART: i64 = 2;
const JOINT: i64 = 3;

/// A two-body, one-joint complete WorldState, as test_state.py's frame() builds.
fn frame(sequence: i64, x: f64) -> WorldState {
    frame_full(sequence, x, 0.0, 0.0)
}

fn frame_full(sequence: i64, x: f64, acceleration: f64, effort: f64) -> WorldState {
    let template = WorldState {
        sequence,
        timestamp: unix_time(1_750_000_000_000_000_001 + sequence),
        model_revision: hashed_id("kitchen"),
        ..Default::default()
    };
    // tin: x, identity orientation, zero velocities, acceleration on linear.x; cart: identity pose at rest.
    let mut tin: BodyRow = [0.0; BODY_WIDTH];
    tin[0] = x;
    tin[6] = 1.0; // qw
    tin[13] = acceleration; // linear acceleration x
    let mut cart: BodyRow = [0.0; BODY_WIDTH];
    cart[6] = 1.0; // qw
    let joint: JointRow = [1.0, 0.0, effort];
    named_world_state(
        &template,
        &["tin", "cart"],
        &[tin, cart],
        &["joint"],
        &[joint],
        Vec::new(),
        None,
    )
    .expect("a well-formed fixture")
}

/// A one-byte "contact" property of the entity at `path` in frame()'s naming.
fn contact(path: &str, value: &[u8]) -> CborObservation {
    CborObservation {
        entity_id: if path == "tin" { TIN } else { CART },
        key: "contact".to_string(),
        value: value.to_vec(),
    }
}

fn wire(sample: &WorldState) -> WorldState {
    WorldState::decode(&sample.encode()).expect("round trips")
}

fn measured(sample: &WorldState) -> (i32, i32) {
    (sample.timestamp.sec, sample.timestamp.nsec)
}

/// `sample` with its body rows given `ids`.
fn with_body_ids(sample: &WorldState, ids: &[i64]) -> WorldState {
    let joints = joint_rows(sample);
    let base = if sample.incremental {
        Some(sample.base_sequence)
    } else {
        None
    };
    world_state(
        sample,
        ids,
        &body_rows(sample),
        &joint_ids(sample),
        &joints,
        sample.cbor_observations.clone(),
        base,
    )
}

#[test]
fn empty_delta_preserves_exact_wall_time_even_when_the_clock_steps_back() {
    let first = frame(3, 0.0);
    let mut second = frame(4, 0.0);
    second.timestamp = unix_time(1_750_000_000_000_000_001 - 1_000_001);
    let mut mirror = WorldMirror::default();
    mirror.apply(wire(&first)).unwrap();
    let delta = wire(&changes_from(Some(&first), &second).unwrap());
    assert!(delta.incremental && body_ids(&delta).is_empty() && joint_ids(&delta).is_empty());
    assert!(delta.cbor_observations.is_empty());
    assert_eq!(measured(&delta), measured(&second));
    let result = mirror.apply(delta).unwrap();
    assert!(result.is_some());
    assert_eq!(measured(&result.unwrap()), measured(&second));
}

#[test]
fn omitted_last_movement_waits_for_a_complete_frame_and_ignores_out_of_order_packets() {
    let initial = frame(2, 0.0);
    let moved = frame(5, 0.6);
    let stopped = frame(7, 0.6);
    let latest = frame(10, 0.6);
    let mut mirror = WorldMirror::new();
    mirror.apply(wire(&initial)).unwrap();
    // The update that moved the tin is missing. The next one has no body rows.
    let empty = wire(&changes_from(Some(&moved), &stopped).unwrap());
    assert!(empty.incremental && empty.base_sequence == 5 && body_ids(&empty).is_empty());
    assert!(mirror.apply(empty.clone()).unwrap().is_none());
    assert!(mirror.current.is_none());
    let result = mirror
        .apply(wire(&latest))
        .unwrap()
        .expect("a complete frame recovers");
    assert_eq!(body_rows(&result)[0][0], 0.6);
    assert!(mirror.apply(wire(&moved)).unwrap().is_none());
    assert!(mirror.apply(empty).unwrap().is_none());
    assert_eq!(mirror.current.as_ref().unwrap().sequence, result.sequence);
}

#[test]
fn late_join_waits_for_a_complete_frame() {
    let first = frame(7, 0.0);
    let second = frame(11, 0.3);
    let third = frame(14, 0.3);
    let mut mirror = WorldMirror::default();
    assert!(mirror
        .apply(wire(&changes_from(Some(&first), &second).unwrap()))
        .unwrap()
        .is_none());
    assert!(mirror.current.is_none());
    mirror.apply(wire(&first)).unwrap();
    assert!(mirror
        .apply(wire(&changes_from(Some(&second), &third).unwrap()))
        .unwrap()
        .is_none());
    assert!(mirror.current.is_none());
    assert!(mirror.apply(wire(&third)).unwrap().is_some());
    let current = mirror.current.as_ref().unwrap();
    assert_eq!(body_rows(current)[0][0], 0.3);
}

#[test]
fn acceleration_and_effort_only_changes_are_delivered() {
    let a = frame(0, 0.0);
    let b = frame_full(2, 0.0, 2.0, 0.0);
    let c = frame_full(5, 0.0, 2.0, 1.0);
    let mut mirror = WorldMirror::default();
    let old = mirror.apply(wire(&a)).unwrap();
    for (before, after) in [(&a, &b), (&b, &c)] {
        let delta = wire(&changes_from(Some(before), after).unwrap());
        assert!(delta.incremental);
        let result = mirror.apply(delta).unwrap().expect("delivered");
        assert_eq!(result.encode(), after.encode());
    }
    assert_eq!(old.unwrap().encode(), a.encode());
}

#[test]
fn incompatible_layout_or_model_revision_forces_a_complete_frame() {
    let first = frame(5, 0.0);
    let mut second = frame(7, 0.0);
    let reversed_ids: Vec<i64> = body_ids(&second).into_iter().rev().collect();
    second = with_body_ids(&second, &reversed_ids);
    assert!(!changes_from(Some(&first), &second).unwrap().incremental);

    let mut second = frame(7, 0.0);
    second.model_revision = hashed_id("table");
    assert!(!changes_from(Some(&first), &second).unwrap().incremental);
}

#[test]
fn unknown_row_never_updates_a_known_baseline() {
    let first = frame(5, 0.0);
    let second = frame(7, 1.0);
    let mut mirror = WorldMirror::default();
    mirror.apply(first.clone()).unwrap();
    let delta = with_body_ids(&changes_from(Some(&first), &second).unwrap(), &[JOINT + 1]);
    let err = mirror.apply(wire(&delta)).unwrap_err();
    assert!(err.contains("unknown row"), "{err}");
    assert!(mirror.current.is_none());
}

#[test]
fn malformed_state_is_rejected() {
    for damage in ["duplicate", "nonfinite", "quaternion", "base", "wall"] {
        let mut sample = frame(8, 0.0);
        let mut bodies = body_rows(&sample);
        match damage {
            "duplicate" => sample = with_body_ids(&sample, &[TIN, TIN]),
            "nonfinite" => {
                bodies[0][0] = f64::NAN;
                sample = world_state(
                    &sample,
                    &body_ids(&sample),
                    &bodies,
                    &joint_ids(&sample),
                    &joint_rows(&sample),
                    sample.cbor_observations.clone(),
                    None,
                );
            }
            "quaternion" => {
                bodies[0][6] = 0.0;
                sample = world_state(
                    &sample,
                    &body_ids(&sample),
                    &bodies,
                    &joint_ids(&sample),
                    &joint_rows(&sample),
                    sample.cbor_observations.clone(),
                    None,
                );
            }
            "wall" => sample.timestamp.sec = -1,
            "base" => {
                sample.incremental = true;
                sample.base_sequence = sample.sequence;
            }
            _ => unreachable!(),
        }
        assert!(
            WorldMirror::default().apply(sample).is_err(),
            "{damage} should be rejected"
        );
    }
}

#[test]
fn stale_keyframe_cannot_undo_a_gap() {
    let initial = frame(2, 0.0);
    let moved = frame(5, 0.6);
    let stopped = frame(7, 0.6);
    let mut mirror = WorldMirror::default();
    mirror.apply(wire(&initial)).unwrap();
    assert!(mirror
        .apply(wire(&changes_from(Some(&moved), &stopped).unwrap()))
        .unwrap()
        .is_none());
    assert!(mirror.apply(wire(&initial)).unwrap().is_none());
    assert!(mirror.apply(wire(&moved)).unwrap().is_none());
    assert!(mirror.current.is_none());
    assert!(mirror.apply(wire(&stopped)).unwrap().is_some());
}

#[test]
fn contact_updates_are_sparse_and_property_layout_changes_send_a_keyframe() {
    let mut frames: Vec<WorldState> = (0..5).map(|i| frame(i, 0.0)).collect();
    for (index, value) in [(1usize, &b"\xf5"[..]), (2, &b"\xf5"[..]), (3, &b"\xf4"[..])] {
        frames[index].cbor_observations.push(contact("cart", value));
        frames[index]
            .cbor_observations
            .push(contact("tin", b"\xf4"));
    }
    let (first, second, third, fourth, fifth) = (
        frames[0].clone(),
        frames[1].clone(),
        frames[2].clone(),
        frames[3].clone(),
        frames[4].clone(),
    );
    let mut mirror = WorldMirror::default();
    mirror.apply(wire(&first)).unwrap();
    let steps = [
        (&first, &second, false, 2usize),
        (&second, &third, true, 0),
        (&third, &fourth, true, 1),
        (&fourth, &fifth, false, 0),
    ];
    for (before, after, incremental, count) in steps {
        let packet = wire(&changes_from(Some(before), after).unwrap());
        assert_eq!(packet.incremental, incremental);
        let expected = if incremental {
            count
        } else {
            after.cbor_observations.len()
        };
        assert_eq!(packet.cbor_observations.len(), expected);
        let view = mirror.apply(packet).unwrap().expect("delivered");
        assert_eq!(view.encode(), after.encode());
    }

    // Missing an update invalidates even a later packet with no changed rows.
    let mut stopped = wire(&fourth);
    stopped.sequence += 1;
    let mut late = WorldMirror::new();
    late.apply(wire(&third)).unwrap();
    assert!(late
        .apply(wire(&changes_from(Some(&fourth), &stopped).unwrap()))
        .unwrap()
        .is_none());
}

#[test]
fn bad_sparse_properties_leave_no_usable_partial_frame() {
    for (count, reason) in [(1usize, "unknown property"), (2, "duplicate property")] {
        let a = frame(1, 0.0);
        let b = frame(2, 0.0);
        let mut mirror = WorldMirror::default();
        mirror.apply(wire(&a)).unwrap();
        let mut change = changes_from(Some(&a), &b).unwrap();
        change.cbor_observations = vec![
            CborObservation {
                entity_id: TIN,
                key: "new".to_string(),
                value: vec![0u8],
            };
            count
        ];
        let err = mirror.apply(wire(&change)).unwrap_err();
        assert!(err.contains(reason), "{err}");
        assert!(mirror.current.is_none());
    }
}

#[test]
fn a_complete_packet_names_every_row_and_a_change_packet_keeps_the_names() {
    let first = frame(1, 0.0);
    let second = frame(2, 0.5);
    assert_eq!(body_names(&first).unwrap(), vec!["tin", "cart"]);
    assert_eq!(joint_names(&first).unwrap(), vec!["joint"]);
    assert_eq!(body_ids(&first), vec![TIN, CART]);
    assert_eq!(joint_ids(&first), vec![JOINT]);
    let mut mirror = WorldMirror::default();
    mirror.apply(wire(&first)).unwrap();
    let delta = wire(&changes_from(Some(&first), &second).unwrap());
    assert!(
        delta.incremental && body_ids(&delta) == vec![TIN] && delta.cbor_observations.is_empty()
    );
    let result = mirror.apply(delta).unwrap().expect("delivered");
    assert_eq!(body_names(&result).unwrap(), vec!["tin", "cart"]);
}

#[test]
fn a_complete_packet_without_a_rows_path_is_rejected() {
    let mut sample = frame(3, 0.0);
    sample
        .cbor_observations
        .retain(|prop| prop.entity_id != CART);
    let err = WorldMirror::default().apply(sample).unwrap_err();
    assert!(err.contains("path"), "{err}");
}

#[test]
fn producer_properties_use_the_wire_order_actually_named_cbor_helper() {
    // Exercises NamedCbor end to end (not covered by frame()'s own fixtures).
    let template = WorldState {
        sequence: 1,
        timestamp: unix_time(1_750_000_000_000_000_001),
        model_revision: hashed_id("kitchen"),
        ..Default::default()
    };
    let state = named_world_state(
        &template,
        &["tin"],
        &[[
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0,
        ]],
        &[],
        &[],
        vec![NamedCbor {
            entity_path: "tin".to_string(),
            key: "contact".to_string(),
            value: vec![0xf5],
        }],
        None,
    )
    .unwrap();
    assert_eq!(body_ids(&state), vec![TIN]);
    assert!(state
        .cbor_observations
        .iter()
        .any(|prop| prop.key == "contact" && prop.entity_id == TIN));
}
