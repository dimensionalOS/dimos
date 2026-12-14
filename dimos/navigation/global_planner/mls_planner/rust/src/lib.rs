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

dimos_module::messages!(
    dir = "../../../../../packages/dimos-core/msgs",
    actionlib_msgs::GoalID,
    actionlib_msgs::GoalStatus,
    geometry_msgs::Point,
    geometry_msgs::Pose,
    geometry_msgs::PoseStamped,
    geometry_msgs::Quaternion,
    nav_msgs::Path,
    sensor_msgs::PointCloud2,
    sensor_msgs::PointField,
    std_msgs::Header,
    std_msgs::Time
);

mod adjacency;
mod bit_grid;
mod columns;
mod dijkstra;
pub mod edges;
mod goal_status;
pub mod mls_planner;
pub mod module;
mod nodes;
mod planner;
mod region_viz;
mod smoother;
mod surfaces;
pub mod voxel;
