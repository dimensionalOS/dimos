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

//! `gsc_msgs.LocationConstraint` (packages/dimos-core/msgs/gsc_msgs/LocationConstraint.lcm), the landmark sighting GSC takes.

use std::io;

#[cfg(feature = "native")]
use dimos_module::lcm_msgs::gsc_msgs::LocationConstraint as Wire;

/// Sighting of `to_id` from `frame_id`, replaced by a later same `constraint_instance_id`; covariance 6x6 (rot, pos), <=0 = unknown.
#[derive(Clone, Debug, PartialEq)]
pub struct LocationConstraint {
    pub ts: f64,
    pub to_id: String,
    pub frame_id: String,
    pub constraint_instance_id: String,
    /// Position xyz, then the orientation quaternion xyzw (all zero = unknown).
    pub position: [f64; 3],
    pub orientation_xyzw: [f64; 4],
    pub covariance: [f64; 36],
    /// Prior chance the constraint is real, not an outlier; NaN = unset.
    pub inlier_probability: f64,
}

#[cfg(feature = "native")]
impl LocationConstraint {
    /// From its LCM bytes; a premap saved before the .lcm definition existed fails here, naming the change.
    pub fn decode(bytes: &[u8]) -> io::Result<Self> {
        let m = Wire::decode(bytes).map_err(|e| {
            io::Error::new(
                e.kind(),
                format!("not a gsc_msgs.LocationConstraint ({e}); a premap whose landmarks were saved before LocationConstraint became an LCM message must be saved again"),
            )
        })?;
        let (p, q) = (&m.pose.position, &m.pose.orientation);
        Ok(Self {
            ts: m.header.stamp.sec as f64 + m.header.stamp.nsec as f64 * 1e-9,
            to_id: m.to_id,
            frame_id: m.header.frame_id,
            constraint_instance_id: m.constraint_instance_id,
            position: [p.x, p.y, p.z],
            orientation_xyzw: [q.x, q.y, q.z, q.w],
            covariance: m.covariance,
            inlier_probability: if m.has_inlier_probability && m.inlier_probability > 0.0 {
                m.inlier_probability
            } else {
                f64::NAN
            },
        })
    }
}

#[cfg(all(test, feature = "native"))]
mod tests {
    use super::{LocationConstraint, Wire};

    /// As LCM bytes (map_id and kind empty), as a sender would.
    fn encode(constraint: &LocationConstraint) -> Vec<u8> {
        let mut m = Wire::default();
        let sec = constraint.ts.floor();
        m.header.stamp.sec = sec as i32;
        m.header.stamp.nsec = ((constraint.ts - sec) * 1e9).round().min(999_999_999.0) as i32;
        m.header.frame_id = constraint.frame_id.clone();
        m.to_id = constraint.to_id.clone();
        m.constraint_instance_id = constraint.constraint_instance_id.clone();
        [m.pose.position.x, m.pose.position.y, m.pose.position.z] = constraint.position;
        let [x, y, z, w] = constraint.orientation_xyzw;
        (
            m.pose.orientation.x,
            m.pose.orientation.y,
            m.pose.orientation.z,
            m.pose.orientation.w,
        ) = (x, y, z, w);
        m.covariance = constraint.covariance;
        m.has_inlier_probability = constraint.inlier_probability > 0.0;
        m.inlier_probability = if m.has_inlier_probability {
            constraint.inlier_probability
        } else {
            0.0
        };
        m.encode()
    }

    #[test]
    fn round_trips_and_refuses_the_old_hand_packed_layout() {
        let constraint = LocationConstraint {
            ts: 12.5,
            to_id: "apriltag/13".into(),
            frame_id: "base_link".into(),
            constraint_instance_id: "apriltag/13#4".into(),
            position: [0.0, 1.0, 2.0],
            orientation_xyzw: [3.0, 4.0, 5.0, 6.0],
            covariance: std::array::from_fn(|i| i as f64),
            inlier_probability: f64::NAN,
        };
        let decoded = LocationConstraint::decode(&encode(&constraint)).expect("decodes");
        assert_eq!(decoded.to_id, constraint.to_id);
        assert_eq!(
            (decoded.ts, decoded.position, decoded.covariance),
            (12.5, constraint.position, constraint.covariance)
        );
        assert!(decoded.inlier_probability.is_nan());
        let known = LocationConstraint {
            inlier_probability: 0.999,
            ..constraint.clone()
        };
        assert_eq!(
            LocationConstraint::decode(&encode(&known))
                .expect("decodes")
                .inlier_probability,
            0.999
        );
        // the layout premaps used before: ts, then length-prefixed text
        let mut old = 12.5f64.to_be_bytes().to_vec();
        old.extend(11u32.to_be_bytes());
        old.extend(b"apriltag/13");
        old.extend([0u8; 400]);
        let error = LocationConstraint::decode(&old).expect_err("old layout");
        assert!(error.to_string().contains("saved again"), "{error}");
    }
}
