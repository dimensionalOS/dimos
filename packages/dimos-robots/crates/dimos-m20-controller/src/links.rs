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

//! The M20's links on tf, posed from its USD's joints at each joint state: one parent -> child edge per link, named by prim.

use dimos_module::lcm_msgs::geometry_msgs::{Quaternion, Transform, TransformStamped, Vector3};
use dimos_module::lcm_msgs::sensor_msgs::JointState;
use dimos_module::lcm_msgs::std_msgs::Header;
use dimos_module::lcm_msgs::tf2_msgs::TFMessage;
use dimos_module::nalgebra::{Matrix3, Rotation3, UnitQuaternion};
use usd_point_mask::{Body, Options};

/// The USD's rigid bodies and, for each one under another, the link it hangs from (its nearest link ancestor).
pub struct Links {
    body: Body,
}

impl Links {
    pub fn from_usd(usda: &str) -> Result<Links, usd_point_mask::Error> {
        let body = Body::from_usd(
            usda,
            &Options {
                padding_m: 0.0,
                links: None,
            },
        )?;
        Ok(Links { body })
    }

    /// Every link's edge from its parent link at `state`'s joint positions (a joint it leaves out sits at zero).
    pub fn tf(&self, state: &JointState) -> Result<TFMessage, usd_point_mask::Error> {
        let position_of = |joint: &str| {
            state
                .name
                .iter()
                .position(|name| name == joint)
                .and_then(|i| state.position.get(i).copied())
                .or(Some(0.0))
        };
        let poses = self.body.link_poses(position_of)?;
        let mut transforms = Vec::with_capacity(poses.len());
        for (path, root_from_child) in &poses {
            let parent = poses
                .iter()
                .filter(|(other, _)| path.starts_with(&format!("{other}/")))
                .max_by_key(|(other, _)| other.len());
            let Some((parent_path, root_from_parent)) = parent else {
                continue;
            };
            let edge = root_from_parent.inverse().then(root_from_child);
            let rotation = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(
                Matrix3::from_row_slice(&edge.rotation.concat()),
            ));
            let [x, y, z] = edge.translation;
            transforms.push(TransformStamped {
                header: Header {
                    seq: 0,
                    stamp: state.header.stamp.clone(),
                    frame_id: frame_name(parent_path).to_string(),
                },
                child_frame_id: frame_name(path).to_string(),
                transform: Transform {
                    translation: Vector3 { x, y, z },
                    rotation: Quaternion {
                        x: rotation.i,
                        y: rotation.j,
                        z: rotation.k,
                        w: rotation.w,
                    },
                },
            });
        }
        Ok(TFMessage { transforms })
    }
}

/// A link's tf frame: its prim's name, as UrdfManager named a URDF link and viewers name a USD one.
fn frame_name(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m20() -> Option<Links> {
        let usda = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../python/dimos/robot/deeprobotics/m20/assets/m20.usda");
        Some(Links::from_usd(&std::fs::read_to_string(usda).ok()?).unwrap())
    }

    #[test]
    fn every_leg_link_hangs_from_its_parent_link() {
        let Some(links) = m20() else { return };
        let tf = links.tf(&JointState::default()).unwrap();
        let edges: Vec<(&str, &str)> = tf
            .transforms
            .iter()
            .map(|t| (t.header.frame_id.as_str(), t.child_frame_id.as_str()))
            .collect();
        assert_eq!(edges.len(), 16);
        for leg in ["fl", "fr", "hl", "hr"] {
            for (parent, child) in [
                ("base_link", "hipx"),
                ("hipx", "hipy"),
                ("hipy", "knee"),
                ("knee", "wheel"),
            ] {
                let parent = if parent == "base_link" {
                    parent.to_string()
                } else {
                    format!("{leg}_{parent}")
                };
                assert!(
                    edges.contains(&(parent.as_str(), format!("{leg}_{child}").as_str())),
                    "{leg}_{child}"
                );
            }
        }
    }

    #[test]
    fn a_knee_angle_turns_only_its_own_edge() {
        let Some(links) = m20() else { return };
        let at = |knee: f64| {
            let state = JointState {
                name: vec!["fl_knee_joint".into()],
                position: vec![knee],
                ..JointState::default()
            };
            links.tf(&state).unwrap().transforms
        };
        let (rest, bent) = (at(0.0), at(0.6));
        for (a, b) in rest.iter().zip(&bent) {
            let moved = a.transform.rotation.w != b.transform.rotation.w;
            assert_eq!(moved, b.child_frame_id == "fl_knee", "{}", b.child_frame_id);
        }
        let knee = |edges: &[TransformStamped]| {
            let q = &edges
                .iter()
                .find(|t| t.child_frame_id == "fl_knee")
                .unwrap()
                .transform
                .rotation;
            UnitQuaternion::from_quaternion(dimos_module::nalgebra::Quaternion::new(
                q.w, q.x, q.y, q.z,
            ))
        };
        // the edge turned by exactly the knee's 0.6 rad on top of its rest rotation
        assert!((knee(&rest).angle_to(&knee(&bent)) - 0.6).abs() < 1e-9);
    }
}
