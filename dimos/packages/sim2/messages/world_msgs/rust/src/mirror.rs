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

//! A mirror of the world from its WorldObservations: each entity's path, CBOR values, body state and joint state.

use std::collections::{BTreeMap, HashMap};

use ciborium::Value;
use dimos_module::nalgebra::{Isometry3, Vector3};

use crate::lcm_msgs::world_msgs::WorldObservations;
use crate::motion::{ImuReading, Motion};

/// The world's own entity id.
pub const WORLD: i64 = 0;
/// The CBOR key an entity's path is announced under, and the snapshot's names for a body's and a joint's state.
const PATH: &str = "path";
const BODY: &str = "_body";
const JOINT: &str = "_joint";
/// The CBOR key the world announces its gravity under (world axes, m/s²), on its own entity: GRAVITY in protocols/sim.py.
pub const GRAVITY: &str = "gravity";

/// What the world has said about one entity, and the frame it last said it in.
#[derive(Debug, Clone, Default)]
pub struct Entity {
    pub path: Option<String>,
    pub cbor: BTreeMap<String, Value>,
    pub motion: Option<Motion>,
    /// A joint's position, velocity, effort.
    pub joint: Option<[f64; 3]>,
    frame: i64,
}

#[derive(Debug, Clone, Default)]
pub struct WorldMirror {
    pub frame: i64,
    /// The last frame's stamp: sim time plus the wall time the sim started at, nanoseconds.
    pub ts: i64,
    entities: HashMap<i64, Entity>,
    ids: HashMap<String, i64>,
}

impl WorldMirror {
    /// The last frame's time, seconds.
    pub fn time(&self) -> f64 {
        self.ts as f64 / 1e9
    }

    /// Apply a frame newer than any it holds; an entity it has not been told the path of is kept, for the snapshot that names it.
    pub fn apply(&mut self, message: &WorldObservations) -> bool {
        if message.frame <= self.frame {
            return false;
        }
        let frame = message.frame;
        for item in &message.cbor_key_values {
            let Ok(value) = ciborium::from_reader::<Value, _>(item.value.as_slice()) else {
                tracing::warn!(entity = item.entity_id, key = %item.key, "a CBOR value the world sent does not decode");
                continue;
            };
            let entity = self.touched(item.entity_id, frame);
            if item.key == PATH {
                if let Value::Text(path) = &value {
                    entity.path = Some(path.clone());
                    self.ids.insert(path.clone(), item.entity_id);
                }
            }
            if let Some(entity) = self.entities.get_mut(&item.entity_id) {
                entity.cbor.insert(item.key.clone(), value);
            }
        }
        for state in &message.body_states {
            self.touched(state.entity_id, frame).motion = Some(Motion::of(state));
        }
        for state in &message.joint_states {
            self.touched(state.entity_id, frame).joint =
                Some([state.position, state.velocity, state.effort]);
        }
        self.frame = frame;
        self.ts = message.ts;
        true
    }

    /// Load the world's `snapshot()` (ts, frame, and each entity id to everything said about it): every path, and the state of each entity no newer frame has moved.
    pub fn load_snapshot(&mut self, snapshot: &Value) -> Result<(), String> {
        let frame = integer(field(snapshot, "frame")?)?;
        let ts = integer(field(snapshot, "ts")?)?;
        let Value::Map(entities) = field(snapshot, "entities")? else {
            return Err("a snapshot's entities are not a map".into());
        };
        for (id, said) in entities {
            let id = integer(id)?;
            let Value::Map(said) = said else {
                return Err(format!("entity {id}'s snapshot is not a map"));
            };
            let newer = self.entities.get(&id).is_some_and(|e| e.frame >= frame);
            let entity = self.entities.entry(id).or_default();
            for (key, value) in said {
                let Value::Text(key) = key else { continue };
                match key.as_str() {
                    PATH => {
                        if let Value::Text(path) = value {
                            entity.path = Some(path.clone());
                            self.ids.insert(path.clone(), id);
                        }
                        entity.cbor.insert(key.clone(), value.clone());
                    }
                    _ if newer => {}
                    BODY => {
                        let [pose, velocity, acceleration] = numbers::<3>(value)?;
                        entity.motion = Some(Motion::new(
                            floats(&pose)?,
                            floats(&velocity)?,
                            floats(&acceleration)?,
                        ));
                    }
                    JOINT => entity.joint = Some(floats(value)?),
                    _ => {
                        entity.cbor.insert(key.clone(), value.clone());
                    }
                }
            }
            if !newer {
                entity.frame = frame;
            }
        }
        if frame > self.frame {
            self.frame = frame;
            self.ts = ts;
        }
        Ok(())
    }

    pub fn entity(&self, path: &str) -> Option<&Entity> {
        self.ids.get(path).and_then(|id| self.entities.get(id))
    }

    pub fn entity_by_id(&self, id: i64) -> Option<&Entity> {
        self.entities.get(&id)
    }

    /// Every entity it holds, by id, the ones not yet named included.
    pub fn entities(&self) -> impl Iterator<Item = (i64, &Entity)> {
        self.entities.iter().map(|(id, entity)| (*id, entity))
    }

    /// The gravity the world announced, world axes.
    pub fn gravity(&self) -> Option<Vector3<f64>> {
        let said = self.entity_by_id(WORLD)?.cbor.get(GRAVITY)?;
        floats::<3>(said).ok().map(Vector3::from)
    }

    /// How a frame fixed at `on_body` on `entity`'s body moves, once the world has moved that body.
    pub fn frame_motion(&self, entity: &str, on_body: &Isometry3<f64>) -> Option<Motion> {
        Some(self.entity(entity)?.motion.as_ref()?.fixed_at(on_body))
    }

    /// What an IMU fixed at `on_body` on `entity`'s body reads, in the world's gravity; `SimulatedWorldSpec.frame_on_body(frame)` gives the entity and `on_body` of a tf frame.
    pub fn imu_reading(&self, entity: &str, on_body: &Isometry3<f64>) -> Option<ImuReading> {
        Some(
            self.frame_motion(entity, on_body)?
                .imu_reading(&self.gravity()?),
        )
    }

    fn touched(&mut self, id: i64, frame: i64) -> &mut Entity {
        let entity = self.entities.entry(id).or_default();
        entity.frame = frame;
        entity
    }
}

fn field<'a>(map: &'a Value, key: &str) -> Result<&'a Value, String> {
    let Value::Map(entries) = map else {
        return Err(format!("no {key:?} in a value that is not a map"));
    };
    entries
        .iter()
        .find(|(k, _)| matches!(k, Value::Text(k) if k == key))
        .map(|(_, v)| v)
        .ok_or_else(|| format!("no {key:?} in the snapshot"))
}

fn integer(value: &Value) -> Result<i64, String> {
    match value {
        Value::Integer(i) => i64::try_from(*i).map_err(|e| e.to_string()),
        other => Err(format!("{other:?} is not an integer")),
    }
}

/// A CBOR array of exactly N values.
fn numbers<const N: usize>(value: &Value) -> Result<[Value; N], String> {
    let Value::Array(items) = value else {
        return Err(format!("{value:?} is not an array"));
    };
    <[Value; N]>::try_from(items.clone())
        .map_err(|items| format!("{} values, not {N}", items.len()))
}

/// A CBOR array of exactly N numbers, as floats.
pub fn floats<const N: usize>(value: &Value) -> Result<[f64; N], String> {
    let items = numbers::<N>(value)?;
    let mut out = [0.0; N];
    for (slot, item) in out.iter_mut().zip(items.iter()) {
        *slot = match item {
            Value::Float(f) => *f,
            Value::Integer(i) => i128::from(*i) as f64,
            other => return Err(format!("{other:?} is not a number")),
        };
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lcm_msgs::world_msgs::{BodyState, CborKeyValue};

    fn cbor(value: &Value) -> Vec<u8> {
        let mut out = Vec::new();
        ciborium::into_writer(value, &mut out).unwrap();
        out
    }

    fn named(id: i64, path: &str) -> CborKeyValue {
        let value = cbor(&Value::Text(path.into()));
        CborKeyValue {
            entity_id: id,
            key: PATH.into(),
            value,
        }
    }

    fn at(id: i64, x: f64) -> BodyState {
        BodyState {
            entity_id: id,
            pose: [x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ..Default::default()
        }
    }

    fn frame(number: i64, cbor: Vec<CborKeyValue>, bodies: Vec<BodyState>) -> WorldObservations {
        WorldObservations {
            ts: number * 1_000_000,
            frame: number,
            cbor_key_values: cbor,
            body_states: bodies,
            ..Default::default()
        }
    }

    fn x(mirror: &WorldMirror, path: &str) -> f64 {
        mirror
            .entity(path)
            .unwrap()
            .motion
            .as_ref()
            .unwrap()
            .pose
            .translation
            .x
    }

    fn snapshot(frame: i64, entities: Vec<(i64, &str, f64)>) -> Value {
        let body = |x: f64| {
            let row =
                |values: Vec<f64>| Value::Array(values.into_iter().map(Value::Float).collect());
            Value::Array(vec![
                row(vec![x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]),
                row(vec![0.0; 6]),
                row(vec![0.0; 6]),
            ])
        };
        Value::Map(vec![
            (
                Value::Text("ts".into()),
                Value::Integer((frame * 1_000_000).into()),
            ),
            (Value::Text("frame".into()), Value::Integer(frame.into())),
            (
                Value::Text("entities".into()),
                Value::Map(
                    entities
                        .into_iter()
                        .map(|(id, path, x)| {
                            (
                                Value::Integer(id.into()),
                                Value::Map(vec![
                                    (Value::Text(PATH.into()), Value::Text(path.into())),
                                    (Value::Text(BODY.into()), body(x)),
                                ]),
                            )
                        })
                        .collect(),
                ),
            ),
        ])
    }

    #[test]
    fn a_frame_names_and_moves_entities_and_an_older_one_is_ignored() {
        let mut mirror = WorldMirror::default();
        assert!(mirror.apply(&frame(2, vec![named(1, "dog")], vec![at(1, 1.0)])));
        assert!(!mirror.apply(&frame(1, vec![], vec![at(1, 9.0)])));
        assert_eq!(x(&mirror, "dog"), 1.0);
        assert_eq!(mirror.time(), 0.002);
    }

    #[test]
    fn a_snapshot_names_what_it_missed_and_never_moves_an_entity_back() {
        let mut mirror = WorldMirror::default();
        // Joined late: the dog moved in frame 5, but its name went out in frame 1.
        mirror.apply(&frame(5, vec![], vec![at(1, 5.0)]));
        mirror
            .load_snapshot(&snapshot(3, vec![(1, "dog", 3.0), (2, "cat", 3.0)]))
            .unwrap();
        assert_eq!(x(&mirror, "dog"), 5.0, "frame 5 is newer than the snapshot");
        assert_eq!(x(&mirror, "cat"), 3.0);
        assert_eq!(mirror.frame, 5);
        mirror
            .load_snapshot(&snapshot(7, vec![(1, "dog", 7.0)]))
            .unwrap();
        assert_eq!(x(&mirror, "dog"), 7.0);
        assert_eq!(mirror.frame, 7);
    }
}
