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

//! tag36h11 AprilTag detection and pose for dimos, with locus-core.

dimos_module::messages!(
    dir = "../../../../packages/dimos-core/msgs",
    builtin_interfaces::Time,
    foxglove_msgs::CompressedVideo,
    geometry_msgs::Point,
    geometry_msgs::Pose,
    geometry_msgs::PoseWithCovariance,
    geometry_msgs::Quaternion,
    geometry_msgs::Vector3,
    sensor_msgs::CameraInfo,
    sensor_msgs::Image,
    std_msgs::Header,
    std_msgs::Time,
    vision_msgs::BoundingBox3D,
    vision_msgs::Detection3D,
    vision_msgs::Detection3DArray,
    vision_msgs::ObjectHypothesis,
    vision_msgs::ObjectHypothesisWithPose
);

pub mod detect;
pub mod frames;
pub mod module;
pub mod tracking;
