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

//! A Rust port of `dimos.sim2.state` (packages/dimos-simulation/python/dimos/sim2/state.py):
//! one state format for independent acquisitions and bandwidth-limited readers.
//!
//! A sensor that subscribes to the full `observations` stream never needs this crate. A
//! reader of the smaller `changes` stream keeps a [`WorldMirror`], which folds that ordered
//! subscription into the latest complete [`WorldState`]. Entities are the ids a producer
//! assigns (0 is the world); every complete packet names each one with a "path"
//! `CborObservation`, which the mirror keeps across change packets.

use std::collections::BTreeMap;
use std::io::Cursor;

use dimos_module::lcm_msgs::geometry_msgs::{Accel, Point, Pose, Quaternion, Twist, Vector3};
use dimos_module::lcm_msgs::std_msgs::Time;
use dimos_module::lcm_msgs::world_msgs::{BodyState, CborObservation, JointState, WorldState};

/// A body row: position, xyzw orientation, then linear and angular velocity and
/// acceleration in world axes (packages/dimos-simulation/python/dimos/sim2/constants.py's layout).
pub type BodyRow = [f64; BODY_WIDTH];
/// A joint row: position, velocity, effort.
pub type JointRow = [f64; JOINT_WIDTH];

pub const BODY_WIDTH: usize = 19;
pub const JOINT_WIDTH: usize = 3;
/// The entity id of the world itself.
pub const WORLD_ID: i64 = 0;
/// The CborObservation key that names an entity (a CBOR text string), in every complete packet.
pub const PATH_KEY: &str = "path";
/// The path a producer gives the world itself (its id is WORLD_ID).
pub const WORLD_PATH: &str = "world";

const NS_PER_SECOND: i64 = 1_000_000_000;
/// How far an orientation quaternion's length may be from 1: 16 float32 rounding steps.
const UNIT_QUATERNION_TOLERANCE: f64 = 16.0 * f32::EPSILON as f64;

/// A CBOR property or command addressed by entity path ("world" for the world), as
/// [`named_world_state`] takes it (dimos.sim2.cbor.NamedCbor).
pub struct NamedCbor {
    pub entity_path: String,
    pub key: String,
    pub value: Vec<u8>,
}

/// A name as a numeric id: the first 8 bytes of its UTF-8 sha256, as a big-endian signed int64.
pub fn hashed_id(text: &str) -> i64 {
    use sha2::{Digest, Sha256};
    let digest = Sha256::digest(text.as_bytes());
    let mut bytes = [0u8; 8];
    bytes.copy_from_slice(&digest[..8]);
    i64::from_be_bytes(bytes)
}

/// The Unix time `state` was measured or sent, in nanoseconds.
pub fn measured_ns(state: &WorldState) -> i64 {
    state.timestamp.sec as i64 * NS_PER_SECOND + state.timestamp.nsec as i64
}

/// `ns` Unix nanoseconds as a std_msgs.Time.
pub fn unix_time(ns: i64) -> Time {
    Time {
        sec: ns.div_euclid(NS_PER_SECOND) as i32,
        nsec: ns.rem_euclid(NS_PER_SECOND) as i32,
    }
}

fn body_row(row: &BodyState) -> BodyRow {
    let p = &row.pose.position;
    let o = &row.pose.orientation;
    let lv = &row.velocity.linear;
    let av = &row.velocity.angular;
    let la = &row.acceleration.linear;
    let aa = &row.acceleration.angular;
    [
        p.x, p.y, p.z, o.x, o.y, o.z, o.w, lv.x, lv.y, lv.z, av.x, av.y, av.z, la.x, la.y, la.z,
        aa.x, aa.y, aa.z,
    ]
}

fn joint_row(row: &JointState) -> JointRow {
    [row.position, row.velocity, row.effort]
}

fn body_from_row(entity_id: i64, row: &BodyRow) -> BodyState {
    BodyState {
        entity_id,
        pose: Pose {
            position: Point {
                x: row[0],
                y: row[1],
                z: row[2],
            },
            orientation: Quaternion {
                x: row[3],
                y: row[4],
                z: row[5],
                w: row[6],
            },
        },
        velocity: Twist {
            linear: Vector3 {
                x: row[7],
                y: row[8],
                z: row[9],
            },
            angular: Vector3 {
                x: row[10],
                y: row[11],
                z: row[12],
            },
        },
        acceleration: Accel {
            linear: Vector3 {
                x: row[13],
                y: row[14],
                z: row[15],
            },
            angular: Vector3 {
                x: row[16],
                y: row[17],
                z: row[18],
            },
        },
    }
}

fn joint_from_row(entity_id: i64, row: &JointRow) -> JointState {
    JointState {
        entity_id,
        position: row[0],
        velocity: row[1],
        effort: row[2],
    }
}

/// Each body row's entity id, in order.
pub fn body_ids(state: &WorldState) -> Vec<i64> {
    state.bodies.iter().map(|b| b.entity_id).collect()
}

/// Each joint row's entity id, in order.
pub fn joint_ids(state: &WorldState) -> Vec<i64> {
    state.joints.iter().map(|j| j.entity_id).collect()
}

/// Pose, twist and acceleration without gravity in body order, in world axes.
pub fn body_rows(state: &WorldState) -> Vec<BodyRow> {
    state.bodies.iter().map(body_row).collect()
}

/// Position, velocity and effort in joint order.
pub fn joint_rows(state: &WorldState) -> Vec<JointRow> {
    state.joints.iter().map(joint_row).collect()
}

fn decode_path(raw: &[u8]) -> Result<String, String> {
    let mut cursor = Cursor::new(raw);
    let value: ciborium::Value =
        ciborium::de::from_reader(&mut cursor).map_err(|e| format!("invalid CBOR path: {e}"))?;
    match value {
        ciborium::Value::Text(text) if !text.is_empty() => Ok(text),
        _ => Err("an entity path is a nonempty CBOR text string".into()),
    }
}

fn encode_path(path: &str) -> Vec<u8> {
    let mut raw = Vec::new();
    ciborium::into_writer(&ciborium::Value::Text(path.to_string()), &mut raw)
        .expect("a text string always encodes");
    raw
}

/// Each named entity's id -> its path, from the packet's "path" observations.
pub fn entity_paths(state: &WorldState) -> Result<BTreeMap<i64, String>, String> {
    let mut out = BTreeMap::new();
    for prop in &state.cbor_observations {
        if prop.key == PATH_KEY {
            out.insert(prop.entity_id, decode_path(&prop.value)?);
        }
    }
    Ok(out)
}

/// Each named entity's path -> its id.
pub fn entity_ids(state: &WorldState) -> Result<BTreeMap<String, i64>, String> {
    Ok(entity_paths(state)?
        .into_iter()
        .map(|(id, path)| (path, id))
        .collect())
}

fn named(ids: &[i64], paths: &BTreeMap<i64, String>) -> Result<Vec<String>, String> {
    ids.iter()
        .map(|id| {
            paths
                .get(id)
                .cloned()
                .ok_or_else(|| format!("entity {id} has no path"))
        })
        .collect()
}

/// The path of each body row, in order.
pub fn body_names(state: &WorldState) -> Result<Vec<String>, String> {
    named(&body_ids(state), &entity_paths(state)?)
}

/// The path of each joint row, in order.
pub fn joint_names(state: &WorldState) -> Result<Vec<String>, String> {
    named(&joint_ids(state), &entity_paths(state)?)
}

/// A rigid body's pose (x, y, z, qx, qy, qz, qw) by its tf path, for a sensor that casts
/// rays or draws pixels from it (shared by the lidar and camera NativeModules).
pub fn body_pose(state: &WorldState, path: &str) -> Result<Option<[f64; 7]>, String> {
    let names = body_names(state)?;
    let rows = body_rows(state);
    Ok(names.iter().position(|n| n == path).map(|i| {
        let r = rows[i];
        [r[0], r[1], r[2], r[3], r[4], r[5], r[6]]
    }))
}

/// Each named entity's path and the producer's id for it, in first-seen order.
pub type NamedIds = Vec<(String, i64)>;

/// A producer's ids for `paths` (1, 2, ... in order, last occurrence of a duplicate wins,
/// as a python dict's assignment would) and the "path" observations naming them.
pub fn naming(paths: &[String]) -> Result<(NamedIds, Vec<CborObservation>), String> {
    let mut ids: Vec<(String, i64)> = Vec::new();
    let mut index: BTreeMap<String, usize> = BTreeMap::new();
    for (i, path) in paths.iter().enumerate() {
        let entity = WORLD_ID + 1 + i as i64;
        match index.get(path) {
            Some(&pos) => ids[pos].1 = entity,
            None => {
                index.insert(path.clone(), ids.len());
                ids.push((path.clone(), entity));
            }
        }
    }
    if ids.len() != paths.len() {
        return Err("duplicate entity path".into());
    }
    let rows = ids
        .iter()
        .map(|(path, entity)| CborObservation {
            entity_id: *entity,
            key: PATH_KEY.to_string(),
            value: encode_path(path),
        })
        .collect();
    Ok((ids, rows))
}

/// A packet stamped as `latest` holding these rows; a change packet when `base` is given.
pub fn world_state(
    latest: &WorldState,
    body_entities: &[i64],
    bodies: &[BodyRow],
    joint_entities: &[i64],
    joints: &[JointRow],
    properties: Vec<CborObservation>,
    base: Option<i64>,
) -> WorldState {
    WorldState {
        timestamp: latest.timestamp.clone(),
        sequence: latest.sequence,
        model_revision: latest.model_revision,
        incremental: base.is_some(),
        base_sequence: base.unwrap_or(0),
        bodies: body_entities
            .iter()
            .zip(bodies)
            .map(|(&id, row)| body_from_row(id, row))
            .collect(),
        joints: joint_entities
            .iter()
            .zip(joints)
            .map(|(&id, row)| joint_from_row(id, row))
            .collect(),
        cbor_observations: properties,
    }
}

/// A complete packet stamped as `latest`, its rows and properties given by path ("world" for
/// the world); the ids are a producer's for `entities` (default: the bodies, then the joints).
pub fn named_world_state(
    latest: &WorldState,
    bodies: &[&str],
    body_values: &[BodyRow],
    joints: &[&str],
    joint_values: &[JointRow],
    properties: Vec<NamedCbor>,
    entities: Option<&[&str]>,
) -> Result<WorldState, String> {
    let owned_paths: Vec<String> = match entities {
        Some(entities) => entities.iter().map(|s| s.to_string()).collect(),
        None => bodies
            .iter()
            .chain(joints.iter())
            .map(|s| s.to_string())
            .collect(),
    };
    let (ids, path_rows) = naming(&owned_paths)?;
    let mut lookup: BTreeMap<&str, i64> = BTreeMap::new();
    lookup.insert(WORLD_PATH, WORLD_ID);
    for (path, entity) in &ids {
        lookup.insert(path.as_str(), *entity);
    }
    let resolve = |path: &str| -> Result<i64, String> {
        lookup
            .get(path)
            .copied()
            .ok_or_else(|| format!("not one of the producer's entities: {path}"))
    };
    let body_entities: Vec<i64> = bodies
        .iter()
        .map(|p| resolve(p))
        .collect::<Result<_, _>>()?;
    let joint_entities: Vec<i64> = joints
        .iter()
        .map(|p| resolve(p))
        .collect::<Result<_, _>>()?;
    let mut rows: Vec<CborObservation> = Vec::with_capacity(properties.len());
    for prop in properties {
        rows.push(CborObservation {
            entity_id: resolve(&prop.entity_path)?,
            key: prop.key,
            value: prop.value,
        });
    }
    let mut all_props = path_rows;
    all_props.append(&mut rows);
    Ok(world_state(
        latest,
        &body_entities,
        body_values,
        &joint_entities,
        joint_values,
        all_props,
        None,
    ))
}

/// Reject ambiguous addressing or malformed CBOR; payload semantics belong to the addressed key.
fn validate_cbor_entries(
    entries: &[CborObservation],
    entity_ids: &std::collections::BTreeSet<i64>,
) -> Result<(), String> {
    let mut seen = std::collections::BTreeSet::new();
    for prop in entries {
        if !entity_ids.contains(&prop.entity_id) || prop.key.is_empty() {
            return Err("CBOR entry requires a known entity, property key".into());
        }
        if !seen.insert((prop.entity_id, prop.key.clone())) {
            return Err("duplicate entity/key in CBOR entries".into());
        }
        validate_one_cbor_value(&prop.value)?;
    }
    Ok(())
}

fn validate_one_cbor_value(raw: &[u8]) -> Result<(), String> {
    let mut cursor = Cursor::new(raw);
    ciborium::de::from_reader::<ciborium::Value, _>(&mut cursor)
        .map_err(|_| "invalid CBOR".to_string())?;
    if cursor.position() as usize != raw.len() {
        return Err("CBOR entry must contain exactly one CBOR value".into());
    }
    Ok(())
}

/// Validate detached numeric data before it can become a reader's baseline.
pub fn validate_state(state: &WorldState) -> Result<(), String> {
    if state.model_revision == 0 || state.sequence.min(measured_ns(state)) < 0 {
        return Err("invalid acquisition identity".into());
    }
    if state.incremental && !(0 <= state.base_sequence && state.base_sequence < state.sequence) {
        return Err("invalid base sequence".into());
    }
    let mut rows = body_ids(state);
    rows.extend(joint_ids(state));
    let unique: std::collections::BTreeSet<i64> = rows.iter().copied().collect();
    if rows.contains(&WORLD_ID) || unique.len() != rows.len() {
        return Err("world, duplicate or shared row id".into());
    }
    if !state.incremental {
        let paths = entity_paths(state)?;
        let distinct_paths: std::collections::BTreeSet<&String> = paths.values().collect();
        if distinct_paths.len() != paths.len() {
            return Err("duplicate entity path".into());
        }
        if !unique.iter().all(|id| paths.contains_key(id)) {
            return Err("every body and joint of a complete packet needs its path".into());
        }
        let mut known = std::collections::BTreeSet::new();
        known.insert(WORLD_ID);
        known.extend(unique.iter().copied());
        known.extend(paths.keys().copied());
        validate_cbor_entries(&state.cbor_observations, &known)?;
    }
    let bodies = body_rows(state);
    let joints = joint_rows(state);
    let all_finite = bodies.iter().all(|row| row.iter().all(|v| v.is_finite()))
        && joints.iter().all(|row| row.iter().all(|v| v.is_finite()));
    if !all_finite {
        return Err("nonfinite world state".into());
    }
    for row in &bodies {
        let (x, y, z, w) = (row[3], row[4], row[5], row[6]);
        let norm = (x * x + y * y + z * z + w * w).sqrt();
        if (norm - 1.0).abs() > UNIT_QUATERNION_TOLERANCE {
            return Err("invalid body quaternion".into());
        }
    }
    Ok(())
}

fn property_id(prop: &CborObservation) -> (i64, &str) {
    (prop.entity_id, prop.key.as_str())
}

/// Diff complete samples exactly, including acceleration-only and effort-only changes.
pub fn changes_from(
    previous: Option<&WorldState>,
    current: &WorldState,
) -> Result<WorldState, String> {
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
    if !same_shape {
        return Ok(current.clone());
    }
    let previous = previous.expect("same_shape implied Some");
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
    // By encoded bytes, as a contact reading repeats over physics steps: no decoding, no precision lost.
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
    let changed_body_entities: Vec<i64> = changed_bodies.iter().map(|&i| bodies_now[i]).collect();
    let changed_body_rows: Vec<BodyRow> = changed_bodies.iter().map(|&i| bodies[i]).collect();
    let changed_joint_entities: Vec<i64> = changed_joints.iter().map(|&i| joints_now[i]).collect();
    let changed_joint_rows: Vec<JointRow> = changed_joints.iter().map(|&i| joints[i]).collect();
    Ok(world_state(
        current,
        &changed_body_entities,
        &changed_body_rows,
        &changed_joint_entities,
        &changed_joint_rows,
        properties,
        Some(previous.sequence),
    ))
}

fn replace_rows<const N: usize>(
    rows: Vec<[f64; N]>,
    ids: &[i64],
    updates: &[[f64; N]],
    changed: &[i64],
) -> Result<Vec<[f64; N]>, String> {
    let mut result = rows;
    let index: BTreeMap<i64, usize> = ids.iter().enumerate().map(|(i, &id)| (id, i)).collect();
    for (&entity, update) in changed.iter().zip(updates) {
        let &pos = index
            .get(&entity)
            .ok_or_else(|| format!("unknown row: {entity}"))?;
        result[pos] = *update;
    }
    Ok(result)
}

/// Fold one ordered changes subscription. Only complete current state is exposed.
///
/// A gap invalidates the baseline even when all row ids are known. With no snapshot
/// callback, or on a failed recovery, wait for a compatible full packet. Duplicates and
/// messages overtaken by a snapshot produce no acquisition. A restarted simulator numbers
/// its packets again: call [`WorldMirror::restart`] when its run starts.
pub struct WorldMirror {
    snapshot: Option<Box<dyn Fn() -> WorldState + Send>>,
    pub current: Option<WorldState>,
    latest: Option<i64>,
}

impl Default for WorldMirror {
    fn default() -> Self {
        Self::new(None)
    }
}

impl WorldMirror {
    pub fn new(snapshot: Option<Box<dyn Fn() -> WorldState + Send>>) -> Self {
        Self {
            snapshot,
            current: None,
            latest: None,
        }
    }

    /// Forget the baseline and the newest sequence seen, as the simulator started over.
    pub fn restart(&mut self) {
        self.current = None;
        self.latest = None;
    }

    pub fn apply(&mut self, packet: WorldState) -> Result<Option<WorldState>, String> {
        let current = self.current.clone();
        // One producer per topic, so only its sequence can duplicate or reorder a packet.
        if let Some(latest) = self.latest {
            if packet.sequence < latest || (packet.sequence == latest && current.is_some()) {
                return Ok(None);
            }
        }
        validate_state(&packet)?;
        self.latest = Some(packet.sequence);
        if !packet.incremental {
            self.current = Some(packet.clone());
            return Ok(Some(packet));
        }
        let mut current = current;
        let needs_baseline = match &current {
            None => true,
            Some(current) => {
                current.model_revision != packet.model_revision
                    || current.sequence != packet.base_sequence
            }
        };
        if needs_baseline {
            self.current = None;
            let Some(snapshot) = &self.snapshot else {
                return Ok(None);
            };
            let snap = snapshot();
            validate_state(&snap)?;
            if snap.incremental || snap.model_revision != packet.model_revision {
                return Ok(None);
            }
            if snap.sequence >= packet.sequence {
                self.current = Some(snap.clone());
                self.latest = Some(snap.sequence);
                return Ok(Some(snap));
            }
            if snap.sequence != packet.base_sequence {
                return Ok(None);
            }
            current = Some(snap);
        }
        let current = current.expect("resolved a complete baseline above");
        self.current = None;
        let current_bodies = body_ids(&current);
        let current_joints = joint_ids(&current);
        let bodies = replace_rows(
            body_rows(&current),
            &current_bodies,
            &body_rows(&packet),
            &body_ids(&packet),
        )?;
        let joints = replace_rows(
            joint_rows(&current),
            &current_joints,
            &joint_rows(&packet),
            &joint_ids(&packet),
        )?;
        let mut updates: BTreeMap<(i64, String), CborObservation> = BTreeMap::new();
        for prop in &packet.cbor_observations {
            let key = (prop.entity_id, prop.key.clone());
            if updates.insert(key, prop.clone()).is_some() {
                return Err("duplicate property update".into());
            }
        }
        let mut properties = Vec::with_capacity(current.cbor_observations.len());
        for old in &current.cbor_observations {
            let key = (old.entity_id, old.key.clone());
            properties.push(updates.remove(&key).unwrap_or_else(|| old.clone()));
        }
        if !updates.is_empty() {
            return Err("unknown property update".into());
        }
        let result = world_state(
            &packet,
            &current_bodies,
            &bodies,
            &current_joints,
            &joints,
            properties,
            None,
        );
        validate_state(&result)?;
        self.current = Some(result.clone());
        Ok(Some(result))
    }
}
