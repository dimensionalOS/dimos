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

"""One xArm7 pick for a trained policy, in MuJoCo and on the real arm.

    dimos evals run dimos.evals.suites.xarm_policy --tags mujoco \
        --agent dimos.evals.agents.policy --set policy_path=<checkpoint> \
        --set 'joint_names=["arm/joint1", ..., "arm/joint7", "arm/drive_joint"]'

    XARMCONNECTION__IP=<arm ip> dimos evals run dimos.evals.suites.xarm_policy \
        --tags hardware --agent dimos.evals.agents.policy ... --set rollout_s=60

The camera is 640x480. For a checkpoint trained at another size, e.g. 848x480, add
``REALSENSECAMERA__WIDTH=848`` and ``--set image_width=848``.
"""

from dataclasses import replace
import os

from dimos.evals.contract import ActionSpace, EnvironmentContract, Requirements
from dimos.evals.embodiments import WRIST_CAMERA, XARM7
from dimos.evals.environments.hardware import HardwareEnvironment
from dimos.evals.environments.mujoco_sim import MujocoEnvironment
from dimos.evals.scorers import human, lifted
from dimos.evals.types import EvalCase, Suite
from dimos.utils.data import LfsPath

TASK = "pick up the orange cylinder"
ACCEPTS = (ActionSpace.JOINT_POSITION,)
HEIGHT, WIDTH = XARM7.cameras[WRIST_CAMERA]
# The real camera's size is an environment setting (see the module docstring).
REAL_XARM7 = replace(
    XARM7,
    cameras={
        WRIST_CAMERA: (
            int(os.environ.get("REALSENSECAMERA__HEIGHT", HEIGHT)),
            int(os.environ.get("REALSENSECAMERA__WIDTH", WIDTH)),
        )
    },
)

SUITE: Suite = [
    EvalCase(
        id="xarm_policy_pick_cylinder",
        inputs=TASK,
        environment=MujocoEnvironment(
            blueprint=["xarm-sim-policy"],
            scene=LfsPath("xarm7/scene.xml"),
            tracked_bodies=("orange_cylinder",),
            contract=EnvironmentContract(
                embodiment=XARM7,
                provides=XARM7.channels(),
                accepts=ACCEPTS,
                requires=Requirements(simulator="mujoco"),
            ),
        ),
        grade=lifted("orange_cylinder", by_m=0.05),
        timeout_s=120.0,
        tags=frozenset({"mujoco", "manipulation", "policy", "pick"}),
    ),
    EvalCase(
        id="xarm7_policy_pick_cylinder",
        inputs=TASK,
        environment=HardwareEnvironment(
            blueprint=["xarm-policy"],
            task=TASK,
            stop_rpc="LeRobotPolicyModule.stop_rollout",
            settle_on_joints=True,
            contract=EnvironmentContract(
                embodiment=REAL_XARM7, provides=REAL_XARM7.channels(), accepts=ACCEPTS
            ),
        ),
        grade=human(TASK),
        timeout_s=180.0,
        tags=frozenset({"hardware", "xarm7", "manipulation", "policy", "pick"}),
    ),
]
