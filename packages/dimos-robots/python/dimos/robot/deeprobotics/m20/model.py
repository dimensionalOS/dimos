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

"""The M20's model, from the vendor's MJCF."""

import mujoco

from dimos.robot.assets.mjcf import mjcf_to_urdf
from dimos.robot.deeprobotics.m20.assets.description import SparseDescriptionSource

_SDK = "src/M20_sdk_deploy"
_MJCF_DIR = f"{_SDK}/M20_description/m20_mjcf"
# The vendor's deploy repo: its MJCF (what the walking policy runs with), its meshes and the policy itself.
M20_SDK_SOURCE = SparseDescriptionSource(
    url="https://github.com/DeepRoboticsLab/sdk_deploy",
    ref="2367375f922f2a739f7b578849ae2affd4d8660d",
    sparse_paths=(
        f"{_MJCF_DIR}/mjcf/M20.xml",
        f"{_MJCF_DIR}/meshes/*.STL",
        f"{_SDK}/policy/policy.onnx",
    ),
)
M20_MJCF = M20_SDK_SOURCE / _MJCF_DIR / "mjcf" / "M20.xml"
M20_POLICY = M20_SDK_SOURCE / _SDK / "policy" / "policy.onnx"
# The URDF the sim's viewers show, derived from the MJCF it steps (the real robot's controller serves the USD).
M20_MODEL = mjcf_to_urdf(mujoco.MjSpec.from_file(str(M20_MJCF)))
