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

"""Keyboard teleop blueprints for the xArm6, the xArm7 and the Lite 6.

They need dimos-teleop. The blueprints in teleop.py do not.
"""

from __future__ import annotations

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.robot.manipulators.xarm.blueprints.basic import (
    SIMULATED,
    xarm_coordinator,
    xarm_gripper_task,
    xarm_planning_model,
)
from dimos.robot.manipulators.xarm.blueprints.teleop import (
    XArmJogCoordinator,
    xarm_jog_task,
)
from dimos.robot.manipulators.xarm.config import XARM_ARMS, XArmType
from dimos.teleop.keyboard.keyboard_teleop_module import KeyboardTeleopModule


def _keyboard_teleop(arm: XArmType, *, gripper: bool = True) -> MetaBlueprint:
    """Jog an xArm's end from the keyboard and plan its motions; in MuJoCo under
    ``--simulation``. The Lite 6's gripper has no joint, so it is not driven."""
    dof = XARM_ARMS[arm][0]
    jog = xarm_jog_task(xarm_planning_model(arm, add_gripper=False), f"link{dof}", timeout=0.0)
    return autoconnect(
        KeyboardTeleopModule.blueprint(),
        xarm_coordinator(
            arm,
            cls=XArmJogCoordinator,
            tasks=[jog, xarm_gripper_task()] if gripper else [jog],
            gripper=gripper,
            simulated=SIMULATED and arm != "lite6",
        ),
        ManipulationModule.blueprint(
            gripper_tasks={"manipulator": "arm_gripper"} if gripper else {},
            model=xarm_planning_model(arm, add_gripper=True),
            visualization={"backend": "viser"},
        ),
    )


keyboard_teleop_xarm6 = autoconnect(_keyboard_teleop("xarm6"))
keyboard_teleop_xarm7 = autoconnect(_keyboard_teleop("xarm7"))
keyboard_teleop_lite6 = autoconnect(_keyboard_teleop("lite6", gripper=False))
