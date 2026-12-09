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

/// dimos-module generates these (and what they include); everyone else re-exports them so they fit its APIs.
const DIMOS_MODULE_MESSAGES: &[&str] = &[
    "sensor_msgs.JointState",
    "sensor_msgs.PointCloud2",
    "std_msgs.String",
    "std_msgs.Time",
    "tf2_msgs.TFMessage",
];
