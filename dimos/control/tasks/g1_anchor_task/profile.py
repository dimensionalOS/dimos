# Copyright 2025-2026 Dimensional Inc.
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

"""Identity of the published Anchor model and CPU MotionBricks planner."""

from __future__ import annotations

from pathlib import Path

from dimos.control.coordinator import TaskConfig
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES

MODEL_REPOSITORY = "ArchonRobotics/anchor"
MODEL_REVISION = "b63cbc26d96be4726896afafa8b116852252eca0"
MODEL_FILES = {
    "artifacts/policy/anchor_1_release_v0/encoder.onnx": "3b105f401e1674d60ebfde2a2cdcb3fad35f85afe3cfe3d69e1fb3ba87915852",
    "artifacts/policy/anchor_1_release_v0/decoder.onnx": "d3ef05af1cbb99e804fe14ef94cc8e8bc74809a5f83489eae41b7933fd079fec",
    "artifacts/policy/anchor_1_release_v0/observation_config.yaml": "4c6ea220cd12f7875149d324f2074a569aa738e77ce73c78ea4640bce678b229",
    "artifacts/policy/anchor_1_release_v0/g1_29dof_validated_v1.xml": "13b94775f97639f1e3056b70b44bb934077e7dec0c58164a8871cd8dee5a23c1",
    "artifacts/policy/anchor_1_release_v0/feedback_contract.json": "3c3b525a829f3ba3d399f2a3e140f30e8525aab9ba60c2f7ff9367ee53002157",
    "artifacts/artifacts/planner/motionbricks/mmm_v6_g1_fp32_trt103.onnx": "9fa863534fb3d84bec8ac67f9e016d6d71cbbff9398a8d48f7d82c1bc98c9204",
    "artifacts/artifacts/planner/motionbricks/mmm_v6_g1_fp32_trt103.onnx.tuning.json": "91959523e076817aa58a68a3ac7cc3896a895270d8f366c508ac03374a414614",
    "artifacts/artifacts/planner/motionbricks/mmm_v6_g1_fp32_trt103.onnx.locomotion.json": "faf386cfda47cee73f7c27dcc48010db8ec025350d9a93ba3b2798f3ce6d480d",
    "artifacts/artifacts/planner/motionbricks/mmm_v6_g1_fp32_trt103.onnx.targets.npy": "ea9820cbe27d04f5280af6799d2d5d976b748a347f9d02041244f52059ba43ff",
}

# SHA-256 over the release's 29 kp then 29 kd, little-endian float32 in G1 order.
PD_GAINS_SHA256 = "7289d48a83e4ffa37a11d95fb7a8608139a444e9591afe62acb1117c81238583"


def anchor_packing_task(runtime: Path) -> TaskConfig:
    return TaskConfig(
        name="anchor",
        type="g1_anchor_dex1",
        joint_names=list(G1_JOINT_NAMES),
        priority=50,
        auto_start=True,
        params=dict(simulation=True, runtime=str(runtime), variant="anchor_1_release_v0"),
    )
