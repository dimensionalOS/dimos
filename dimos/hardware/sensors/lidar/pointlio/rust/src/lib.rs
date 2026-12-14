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

// dimos glue around pointlio-core.
dimos_module::messages!(
    dir = "../../../../../../packages/dimos-core/msgs",
    geometry_msgs::Point,
    geometry_msgs::Pose,
    geometry_msgs::PoseWithCovariance,
    geometry_msgs::Quaternion,
    geometry_msgs::Twist,
    geometry_msgs::TwistWithCovariance,
    geometry_msgs::Vector3,
    nav_msgs::Odometry,
    sensor_msgs::Imu,
    sensor_msgs::PointCloud2,
    sensor_msgs::PointField,
    std_msgs::Header,
    std_msgs::Time
);

pub mod module;

// The Livox SDK2 wire format, shared with the other Mid-360 modules.
pub use livox_wire::{pcap, pipeline, wire};

// The estimator itself, for running Point-LIO offline over a recording (pinning dimos pins its rev).
pub use pointlio_core;
