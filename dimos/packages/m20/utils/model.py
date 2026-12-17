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

# /// script
# dependencies = [
#     "dimos==0.0.17",
#     "filelock>=3.20,<4",
#     "GitPython>=3.1.45",
# ]
# ///
"""The M20's walking policy, from the vendor's deploy repo."""

from dimos.packages.m20.utils.description import SparseDescriptionSource

_SDK = "src/M20_sdk_deploy"
# The vendor's deploy repo, of which only the policy is fetched.
M20_SDK_SOURCE = SparseDescriptionSource(
    url="https://github.com/DeepRoboticsLab/sdk_deploy",
    ref="2367375f922f2a739f7b578849ae2affd4d8660d",
    sparse_paths=(f"{_SDK}/policy/policy.onnx",),
)
M20_POLICY = M20_SDK_SOURCE / _SDK / "policy" / "policy.onnx"
