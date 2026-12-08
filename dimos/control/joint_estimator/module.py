# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Poses a robot's moving links on tf from its joint readings: it asks the hardware modules for their USDs, reads each moving joint (axis, placement, the joints that follow another), and publishes every ``joint_state`` as tf edges stamped with the reading's time, keeping only the newest reading waiting."""

from __future__ import annotations

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import IO, In, Out
from dimos.msgs.files.File import File
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


class JointEstimatorConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/control/joint_estimator/rust"
    executable: str = "result/bin/joint_estimator"
    build_command: str | None = "nix build -L path:."
    stdin_config: bool = True


class JointEstimator(NativeModule):
    config: JointEstimatorConfig

    joint_state: In[JointState]
    hardware_file_response: In[File]
    hardware_file_request: Out[String]
    tf: IO[TFMessage]
