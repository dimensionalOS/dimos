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

//! The SE(2) local planner crate. Deterministic (same inputs, bit-identical output,
//! no threads), budgeted for one core on a shared RK3588.
//! The algorithm is planner.rs.

#[cfg(feature = "module")]
dimos_module::messages!(
    dir = "../../../../packages/dimos-core/msgs",
    geometry_msgs::Point,
    geometry_msgs::Pose,
    geometry_msgs::PoseStamped,
    geometry_msgs::Quaternion,
    geometry_msgs::Twist,
    geometry_msgs::Vector3,
    nav_msgs::Path,
    sensor_msgs::PointCloud2,
    sensor_msgs::PointField,
    std_msgs::Header,
    std_msgs::Time
);

pub mod clearance;
pub mod emb;
pub mod geom;
pub mod planner;
pub mod stamps;

#[cfg(feature = "module")]
pub mod module;
