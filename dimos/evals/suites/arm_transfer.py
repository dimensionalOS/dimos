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

"""Frozen fixed-arm generalization cases for the existing autoresearch bridge.

Use a separate configured transport bus from any interactive stack. No changes
are made to the generic evaluator, transport, coordinator or arm blueprint.
"""

from dimos.evals.environments.arm_transfer import ArmTransferEnvironment, grade_arm_transfer
from dimos.evals.types import EvalCase
from dimos.robot.manipulators.xarm.config import XARM7_SIM_PATH

# V1's two failing nominal poses penetrate the basket by 10 and 20 mm.
# Keep the first positive control and use new targets for both reserve cases.
SUITE = [
    EvalCase(
        id=f"xarm_transfer_v2_{split}_{index}",
        inputs="Pick the cylinder, move it to the declared target, open the gripper and retract.",
        environment=ArmTransferEnvironment(
            blueprint=["xarm-sim"],
            raw_bridge=True,
            raw_guide="Raw arm twist in world metres/second and radians/second; gripper0closed1open",
            scene=XARM7_SIM_PATH,
            target=target,
            tracked_bodies=("orange_cylinder",),
            launch_timeout_s=60,
            ready_streams=("coordinator_joint_state",),
            module_env={
                "MUJOCOSIMMODULE__ENABLE_COLOR": "false",
                "MUJOCOSIMMODULE__ENABLE_DEPTH": "false",
                "MUJOCOSIMMODULE__ENABLE_POINTCLOUD": "false",
            },
        ),
        grade=grade_arm_transfer,
        tags=frozenset({"xarm", split}),
        timeout_s=90,
    )
    for split, targets in (
        ("dev", ((0.54, 0.18, 0.15), (0.56, 0.29, 0.15))),
        ("heldout", ((0.55, 0.19, 0.15), (0.58, 0.26, 0.15))),
    )
    for index, target in enumerate(targets)
]
