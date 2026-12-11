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
    dir = "../../../../../messages",
    diagnostic_msgs::DiagnosticArray,
    diagnostic_msgs::DiagnosticStatus,
    diagnostic_msgs::KeyValue,
    geometry_msgs::Point,
    geometry_msgs::Pose,
    geometry_msgs::PoseWithCovariance,
    geometry_msgs::Quaternion,
    geometry_msgs::Transform,
    geometry_msgs::TransformStamped,
    geometry_msgs::Twist,
    geometry_msgs::TwistWithCovariance,
    geometry_msgs::Vector3,
    nav_msgs::Odometry,
    sensor_msgs::BatteryState,
    sensor_msgs::Imu,
    sensor_msgs::JointState,
    std_msgs::Bool,
    std_msgs::Float32,
    std_msgs::Header,
    std_msgs::Time,
    tf2_msgs::TFMessage
);

pub mod convert;
pub mod engine;
pub mod module;
