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

"""Home poses and the operator console shared by dual OpenYAM collection and rollout."""

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.manipulation.arm_home import ArmHomeModule
from dimos.robot.manipulators.dual_openyam.anvil import (
    ANVIL_OPENYAM_HOME,
    ANVIL_OPENYAM_HOME_VIA,
    ANVIL_OPENYAM_REST,
)
from dimos.robot.manipulators.dual_openyam.config import DUAL_OPENYAM_SIDES
from dimos.robot.manipulators.openyam.config import OPENYAM_MAX_JOINT_SPEEDS
from dimos.teleop.console.module import OperatorConsoleModule

# Names the file the saved homes are kept in, so a home saved while recording
# is the one the rollout moves to.
DUAL_OPENYAM_HOME_STATE = "dual_openyam"

# The Quest button that sends each arm home, and the grip that teleoperates it.
_HOME_BUTTONS = {"left": ("X", "LG"), "right": ("A", "RG")}


def dual_openyam_arm_home(*, quest_buttons: bool) -> MetaBlueprint:
    """Saved homes per arm and the console page that moves to them.

    Args:
        quest_buttons: Bind left X and right A to a planned move home. False
            when no headset drives the arms; the console page still moves them.
    """
    return autoconnect(
        ArmHomeModule.blueprint(
            robot=DUAL_OPENYAM_HOME_STATE,
            arms={
                f"{side}_manipulator": {
                    "home": ANVIL_OPENYAM_HOME,
                    "rest": ANVIL_OPENYAM_REST,
                    "via": ANVIL_OPENYAM_HOME_VIA,
                    "max_joint_speeds": list(OPENYAM_MAX_JOINT_SPEEDS),
                    **(
                        {"button": _HOME_BUTTONS[side][0], "grip": _HOME_BUTTONS[side][1]}
                        if quest_buttons
                        else {}
                    ),
                }
                for side in DUAL_OPENYAM_SIDES
            },
        ),
        OperatorConsoleModule.blueprint(),
    )
