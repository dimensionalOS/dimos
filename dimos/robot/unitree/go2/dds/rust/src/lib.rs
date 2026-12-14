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

//! The Go2 over CycloneDDS, lifted out of go2web's `dimos-helper`: the DDS types and
//! topics, the sport verb table, the videohub RTP -> H.264 reassembly, and the module
//! that puts them on the dimos graph.

dimos_module::messages!(
    dir = "../../../../../../packages/dimos-core/msgs",
    builtin_interfaces::Time,
    control_msgs::DynamicJointState,
    control_msgs::InterfaceValue,
    foxglove_msgs::CompressedVideo,
    geometry_msgs::Point,
    geometry_msgs::Pose,
    geometry_msgs::PoseWithCovariance,
    geometry_msgs::Quaternion,
    geometry_msgs::Twist,
    geometry_msgs::TwistWithCovariance,
    geometry_msgs::Vector3,
    nav_msgs::Odometry,
    sensor_msgs::BatteryState,
    sensor_msgs::CameraInfo,
    sensor_msgs::CompressedImage,
    sensor_msgs::Imu,
    sensor_msgs::JointState,
    sensor_msgs::Joy,
    sensor_msgs::PointCloud2,
    sensor_msgs::PointField,
    std_msgs::Header,
    std_msgs::String,
    std_msgs::Time
);

pub mod clock;
pub mod dds;
pub mod h264;
pub mod module;
pub mod rtp;
