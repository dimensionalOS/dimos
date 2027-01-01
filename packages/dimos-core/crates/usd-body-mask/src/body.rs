// Copyright 2026-2027 Dimensional Inc.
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

//! A body kept posed from a stream of joint states, for masking clouds taken at any instant.

use std::collections::{HashMap, VecDeque};

use super::{Body, Error, Mode, PointCloud, PosedBody, Transform};

type Positions = HashMap<String, f64>;

/// Joint positions over time: each state's stamp (s) and its named positions.
#[derive(Debug, Clone)]
pub struct JointHistory {
    states: VecDeque<(f64, Positions)>,
    keep_s: f64,
}

/// The state at or before an instant, and the one after it with how far along the instant is.
struct Bracket<'a> {
    before: &'a Positions,
    after: Option<(&'a Positions, f64)>,
}

impl Bracket<'_> {
    /// One joint's interpolated position; a joint only one side has takes that side's.
    fn position(&self, joint: &str) -> Option<f64> {
        let a = self.before.get(joint).copied();
        let Some((after, along)) = self.after else {
            return a;
        };
        match (a, after.get(joint).copied()) {
            (Some(a), Some(b)) => Some(a + (b - a) * along),
            (a, b) => a.or(b),
        }
    }
}

impl JointHistory {
    /// Keeps states back to `keep_s` before the newest one (the newest is always kept).
    pub fn new(keep_s: f64) -> JointHistory {
        JointHistory {
            states: VecDeque::new(),
            keep_s: if keep_s >= 0.0 { keep_s } else { 0.0 },
        }
    }

    /// Adds a state; false (and nothing kept) for a non-finite stamp or no finite position.
    pub fn push(&mut self, stamp: f64, positions: impl IntoIterator<Item = (String, f64)>) -> bool {
        if !stamp.is_finite() {
            return false;
        }
        let positions: Positions = positions
            .into_iter()
            .filter(|(_, q)| q.is_finite())
            .collect();
        if positions.is_empty() {
            return false;
        }
        // states arrive in order; a late one is placed where it belongs
        let at = self.states.partition_point(|(t, _)| *t <= stamp);
        self.states.insert(at, (stamp, positions));
        let newest = self.states.back().map_or(stamp, |(t, _)| *t);
        while self.states.len() > 1
            && self
                .states
                .front()
                .is_some_and(|(t, _)| *t < newest - self.keep_s)
        {
            self.states.pop_front();
        }
        true
    }

    pub fn len(&self) -> usize {
        self.states.len()
    }

    pub fn is_empty(&self) -> bool {
        self.states.is_empty()
    }

    /// Interpolated between the states around `stamp`, else the nearest end; None with no state.
    fn bracket(&self, stamp: f64) -> Option<Bracket<'_>> {
        let after = self.states.partition_point(|(t, _)| *t < stamp);
        let next = self.states.get(after);
        let Some((t0, q0)) = after.checked_sub(1).and_then(|i| self.states.get(i)) else {
            return next.or(self.states.back()).map(|(_, q)| Bracket {
                before: q,
                after: None,
            });
        };
        let Some((t1, q1)) = next else {
            return Some(Bracket {
                before: q0,
                after: None,
            });
        };
        if *t1 <= *t0 {
            return Some(Bracket {
                before: q1,
                after: None,
            });
        }
        let along = ((stamp - t0) / (t1 - t0)).clamp(0.0, 1.0);
        Some(Bracket {
            before: q0,
            after: Some((q1, along)),
        })
    }

    /// Positions at `stamp`: interpolated between the states around it, else the nearest end (a robot that only republishes a fixed pose now and then is still posed); None with no state at all.
    pub fn at(&self, stamp: f64) -> Option<HashMap<String, f64>> {
        let bracket = self.bracket(stamp)?;
        let mut names: Vec<&String> = bracket.before.keys().collect();
        if let Some((after, _)) = bracket.after {
            names.extend(after.keys().filter(|k| !bracket.before.contains_key(*k)));
        }
        Some(
            names
                .into_iter()
                .filter_map(|n| Some((n.clone(), bracket.position(n)?)))
                .collect(),
        )
    }
}

/// A body masked in one frame (the clouds'), posed at the joint state of each cloud's instant.
#[derive(Debug, Clone)]
pub struct BodyMask {
    body: Body,
    root_from_frame: Transform,
    joints: JointHistory,
}

impl BodyMask {
    /// `root_from_frame`: the clouds' frame in the USD's root body (identity when they are in the root).
    pub fn new(body: Body, root_from_frame: Transform, keep_s: f64) -> BodyMask {
        BodyMask {
            body,
            root_from_frame,
            joints: JointHistory::new(keep_s),
        }
    }

    pub fn body(&self) -> &Body {
        &self.body
    }

    pub fn joints(&self) -> &JointHistory {
        &self.joints
    }

    pub fn push_joint_state(
        &mut self,
        stamp: f64,
        positions: impl IntoIterator<Item = (String, f64)>,
    ) -> bool {
        self.joints.push(stamp, positions)
    }

    /// The body at `stamp` in the clouds' frame. A body that needs joints is posed only once a joint state has arrived; one that needs none is posed at once.
    pub fn posed(&self, stamp: f64) -> Result<PosedBody, Error> {
        match self.joints.bracket(stamp) {
            Some(bracket) => self
                .body
                .pose(|joint| bracket.position(joint), &self.root_from_frame),
            None if self.body.needed_joints().next().is_some() => {
                Err(Error::MissingJoint("(no joint state yet)".into()))
            }
            None => self.body.pose(|_| None, &self.root_from_frame),
        }
    }

    /// One flag per point (in the clouds' frame at `stamp`), true where it is on the body.
    pub fn on_body(&self, stamp: f64, points: &[[f64; 3]]) -> Result<Vec<bool>, Error> {
        Ok(self.posed(stamp)?.mask(points, |p| *p))
    }

    /// One label per point (in the clouds' frame at `stamp`): k on `label_names()[k - 1]`, 0 off the body.
    pub fn labels(&self, stamp: f64, points: &[[f64; 3]]) -> Result<Vec<u32>, Error> {
        Ok(self.posed(stamp)?.labels(points, |p| *p))
    }

    /// [`super::mask_cloud`] with the body posed at `stamp`.
    pub fn mask_cloud(
        &self,
        stamp: f64,
        cloud: &PointCloud,
        mode: Mode,
    ) -> Result<PointCloud, Error> {
        super::mask_cloud(&self.posed(stamp)?, cloud, mode)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn state(q: f64) -> Vec<(String, f64)> {
        vec![("hip".to_string(), q)]
    }

    #[test]
    fn history_interpolates_between_states_and_holds_the_ends() {
        let mut h = JointHistory::new(10.0);
        assert!(h.at(0.0).is_none());
        assert!(h.push(1.0, state(0.0)));
        assert!(h.push(2.0, state(1.0)));
        assert_eq!(h.at(1.5).unwrap()["hip"], 0.5);
        assert_eq!(h.at(9.0).unwrap()["hip"], 1.0);
        assert_eq!(h.at(0.0).unwrap()["hip"], 0.0);
    }

    #[test]
    fn history_prunes_but_keeps_the_newest_and_refuses_junk() {
        let mut h = JointHistory::new(1.0);
        for t in 0..10 {
            h.push(t as f64, state(t as f64));
        }
        assert_eq!(h.len(), 2);
        assert!(!h.push(f64::NAN, state(0.0)));
        assert!(!h.push(11.0, state(f64::INFINITY)));
        h.push(8.5, state(100.0));
        assert_eq!(h.at(8.5).unwrap()["hip"], 100.0);
    }
}
