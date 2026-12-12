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
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

dimos_module::messages!(
    dir = "../../../../messages",
    geometry_msgs::Quaternion,
    geometry_msgs::Twist,
    geometry_msgs::Vector3,
    sensor_msgs::Imu,
    sensor_msgs::JointState,
    std_msgs::Header,
    std_msgs::Int32,
    std_msgs::String,
    std_msgs::Time
);

pub mod crc;
pub mod dds;
pub mod high_level;
pub mod joints;
pub mod motion_switcher;
pub mod rpc;
pub mod state;
pub mod wire;
