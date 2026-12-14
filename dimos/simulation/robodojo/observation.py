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

"""RoboDojo observations for the dual ARX X5 rig (``env_cfg_type: arx_x5``).

An observation holds ``vision/<camera>/color`` (480x640 RGB), ``state/<side>_arm_joint_state``
(6), ``state/<side>_ee_pose`` (link6, world ``[x, y, z, qw, qx, qy, qz]``),
``state/<side>_ee_joint_state`` (gripper, 0 closed .. 1 open), the instruction and, added by the
DimOS policy (``experimental/robodojo/policy/deploy.py``), ``additional_info/dimos`` with the
step count and step limit.
"""

from collections.abc import Mapping
from typing import Any

from dimos.msgs.agent_msgs.RobotTask import RobotTask
from dimos.robot.manipulators.arx_x5.cameras import X5_CAMERA_NAMES

#: The cameras a RoboDojo observation holds, in its ``vision``.
CAMERA_NAMES = X5_CAMERA_NAMES
#: The value ``get_action`` returns while no motion is running; the policy asks again without
#: stepping the simulator.
WAIT_SENTINEL: list[dict[str, str]] = [{"dimos": "wait"}]


def parse_task(obs: Mapping[str, Any]) -> RobotTask:
    """The task an observation carries; the connection adds the episode and its log folder."""
    status = (obs.get("additional_info") or {}).get("dimos") or {}
    extra = obs.get("extra_info") or {}
    limit = status.get("step_limit")
    return RobotTask(
        instruction=str(obs.get("instruction") or ""),
        detailed_instruction=str(extra.get("detailed_instruction") or ""),
        step_limit=int(limit) if limit is not None else None,
        task_name=status.get("task_name"),
    )
