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

"""xArm7 cylinder lift for a trained policy.

dimos evals run dimos.evals.suites.mujoco_xarm_policy --agent dimos.evals.agents.policy \
    --set policy_path=<checkpoint> --set 'joint_names=[...]'

The same scene and grader as ``mujoco_xarm_pick``. The instruction is the short task text
the policy was trained with, not a prompt for an LLM agent, and there is no raw bridge.
``xarm-sim-policy`` drives ``arm/joint1`` .. ``arm/joint7`` and ``arm/drive_joint``.
"""

from dimos.evals.environments.mujoco_sim import MujocoEnvironment
from dimos.evals.scorers import lifted
from dimos.evals.types import EvalCase, Suite
from dimos.utils.data import LfsPath

SUITE: Suite = [
    EvalCase(
        id="xarm_policy_pick_cylinder",
        inputs="pick up the orange cylinder",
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
]
