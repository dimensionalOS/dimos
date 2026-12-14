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

Both cases give the same instruction to the same checkpoint, so the two scores compare sim
with hardware. Pick one with ``--tags``:

    dimos evals run dimos.evals.suites.xarm_policy --tags mujoco \
        --agent dimos.evals.agents.policy --set policy_path=<checkpoint> \
        --set 'joint_names=["arm/joint1", ..., "arm/joint7", "arm/drive_joint"]'

    XARMCONNECTION__IP=192.168.1.185 dimos evals run dimos.evals.suites.xarm_policy \
        --tags hardware --agent dimos.evals.agents.policy ... --set rollout_s=60

The instruction is the short task text the policy was trained with, not a prompt for an LLM
agent. Both stacks (``dimos.robot.manipulators.xarm.blueprints.policy``) drive
``arm/joint1`` .. ``arm/joint7`` and ``arm/drive_joint`` and give one 640x480 image. In sim
``lifted`` grades the cylinder; on hardware the operator puts an orange cylinder on the
table, confirms the scene, and says whether it was picked up.
"""

from dimos.evals.environments.hardware import HardwareEnvironment
from dimos.evals.environments.mujoco_sim import MujocoEnvironment
from dimos.evals.scorers import human, lifted
from dimos.evals.types import EvalCase, Suite
from dimos.utils.data import LfsPath

TASK = "pick up the orange cylinder"

SUITE: Suite = [
    EvalCase(
        id="xarm_policy_pick_cylinder",
        inputs=TASK,
        environment=MujocoEnvironment(
            blueprint=["xarm-sim-policy"],
            ready_streams=("color_image", "coordinator_joint_state"),
            scene=LfsPath("xarm7/scene.xml"),
            tracked_bodies=("orange_cylinder",),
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
            # No skills to halt with: the subject stops its rollout, and the arm holds still.
            stop_tool=None,
            settle_on_joints=True,
        ),
        grade=human(TASK),
        timeout_s=180.0,
        tags=frozenset({"hardware", "xarm7", "manipulation", "policy", "pick"}),
    ),
]
