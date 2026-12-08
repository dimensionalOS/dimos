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

//! Where the arm joints are now, read back from the joint edges an estimator (JointEstimator) publishes on tf: each edge undone into its joint's angle, then carried linearly from its last two samples to now.

use std::time::{SystemTime, UNIX_EPOCH};

use dimos_module::nalgebra::{Isometry3, Quaternion, Translation3, Unit, UnitQuaternion, Vector3};
use dimos_module::Tf;
use serde::{Deserialize, Serialize};

/// One arm joint as the USD places it: the edge parent -> child is `origin` then a turn about `axis` (child frame) by its angle.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TfJoint {
    pub parent: String,
    pub child: String,
    pub xyz: [f64; 3],
    /// x, y, z, w.
    pub quat: [f64; 4],
    pub axis: [f64; 3],
}

impl TfJoint {
    fn origin(&self) -> Isometry3<f64> {
        let [x, y, z, w] = self.quat;
        Isometry3::from_parts(
            Translation3::from(Vector3::from(self.xyz)),
            UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z)),
        )
    }

    /// The angle (rad) that turns this joint's origin into `edge`.
    pub fn angle(&self, edge: &Isometry3<f64>) -> f64 {
        let turn = (self.origin().inverse() * edge).rotation;
        turn.scaled_axis()
            .dot(&Unit::new_normalize(Vector3::from(self.axis)))
    }
}

/// The arm joints' angles now, if every joint's newest sample is recent enough.
pub trait Estimate: Send {
    fn angles(&mut self) -> Option<Vec<f64>>;
}

/// No estimator: every command goes by the encoders.
pub struct Encoders;

impl Estimate for Encoders {
    fn angles(&mut self) -> Option<Vec<f64>> {
        None
    }
}

/// A joint's two newest samples (stamp s, angle rad), newest last.
#[derive(Debug, Clone, Copy, Default)]
struct Samples {
    older: Option<(f64, f64)>,
    newer: Option<(f64, f64)>,
}

impl Samples {
    fn push(&mut self, stamp: f64, angle: f64) {
        if self.newer.is_some_and(|(newest, _)| stamp <= newest) {
            return;
        }
        self.older = self.newer;
        self.newer = Some((stamp, angle));
    }

    /// The angle at `now`, carried along the line through the two newest samples; None once the newest is older than `tolerance_s`.
    fn at(&self, now: f64, tolerance_s: f64) -> Option<f64> {
        let (t1, a1) = self.newer?;
        if now - t1 > tolerance_s {
            return None;
        }
        Some(match self.older {
            Some((t0, a0)) if t1 > t0 => a1 + (a1 - a0) / (t1 - t0) * (now - t1),
            _ => a1,
        })
    }
}

/// The arm joints read back from tf.
pub struct TfAngles {
    tf: Tf,
    joints: Vec<TfJoint>,
    samples: Vec<Samples>,
    tolerance_s: f64,
}

impl TfAngles {
    pub fn new(tf: Tf, joints: Vec<TfJoint>, tolerance_s: f64) -> TfAngles {
        let samples = vec![Samples::default(); joints.len()];
        TfAngles {
            tf,
            joints,
            samples,
            tolerance_s,
        }
    }
}

impl Estimate for TfAngles {
    fn angles(&mut self) -> Option<Vec<f64>> {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs_f64();
        let mut angles = Vec::with_capacity(self.joints.len());
        for (joint, samples) in self.joints.iter().zip(&mut self.samples) {
            if let Some(edge) = self.tf.get_latest(&joint.parent, &joint.child) {
                let pose =
                    Isometry3::from_parts(Translation3::from(edge.translation()), edge.rotation());
                samples.push(edge.ts, joint.angle(&pose));
            }
            angles.push(samples.at(now, self.tolerance_s)?);
        }
        Some(angles)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_edge_undoes_into_its_angle() {
        let joint = TfJoint {
            parent: "arm/link1".into(),
            child: "arm/xarm/link2".into(),
            xyz: [0.0, 0.0, 0.267],
            // -90 deg about x, as xArm's joint2 sits.
            quat: [
                -std::f64::consts::FRAC_1_SQRT_2,
                0.0,
                0.0,
                std::f64::consts::FRAC_1_SQRT_2,
            ],
            axis: [0.0, 0.0, 1.0],
        };
        for angle in [-2.0, -0.3, 0.0, 0.7, 2.9] {
            let edge = joint.origin() * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle);
            assert!((joint.angle(&edge) - angle).abs() < 1e-9, "{angle}");
        }
    }

    #[test]
    fn samples_carry_the_line_to_now_within_the_tolerance() {
        let mut samples = Samples::default();
        samples.push(10.0, 1.0);
        assert_eq!(samples.at(10.05, 0.1), Some(1.0));
        samples.push(10.1, 1.2);
        // 2 rad/s, 0.05 s on.
        assert!((samples.at(10.15, 0.1).unwrap() - 1.3).abs() < 1e-9);
        assert_eq!(samples.at(10.3, 0.1), None);
        // An old sample arriving late changes nothing.
        samples.push(10.05, 9.0);
        assert!((samples.at(10.15, 0.1).unwrap() - 1.3).abs() < 1e-9);
    }
}
