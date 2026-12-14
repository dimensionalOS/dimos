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

"""Move the OpenYAM arm by hand and see where its grasp point is.

``run`` starts the arm in teach mode (zero stiffness, teaching damping, gravity
compensated, so it floats under a hand) and nothing else. ``watch``, in a second terminal,
prints the grasp point several times a second: where it is over the table (true angles,
with the arm's joint correction), how far from the base, and how the gripper points.

    python experimental/openyam_cell/teach_reach.py run --can-port can0
    python experimental/openyam_cell/teach_reach.py watch

Stopping ``run`` turns the motors off: hold the arm first.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

from dimos.control.coordinator import TaskConfig
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.porcelain.dimos import Dimos
from dimos.robot.manipulators.damiao.connection import zero_stiffness_joints
from dimos.robot.manipulators.damiao.damiao_blueprint import arm_declaration, arm_remaps
from dimos.robot.manipulators.openyam.blueprints.harness import (
    BASE_HEIGHT_M,
    JOINT_CORRECTION_FILE,
)
from dimos.robot.manipulators.openyam.blueprints.learning_collection import OPENYAM_TEACH_JOINTS
from dimos.robot.manipulators.openyam.config import OPENYAM
from dimos.robot.manipulators.openyam.connection import OpenYamConnection
from dimos.robot.manipulators.openyam.coordinator import OpenYamCoordinator

sys.path.insert(0, str(Path(__file__).parent))
import calibrate_cameras as cc


def teach_stack(can_port: str) -> Any:
    return autoconnect(
        OpenYamCoordinator.blueprint(
            instance_name="ControlCoordinator",
            connections=[arm_declaration(OpenYamConnection)],
            tasks=[
                TaskConfig(
                    name="teach_openyam",
                    type="hand_guiding",
                    joint_names=list(OPENYAM_TEACH_JOINTS),
                    priority=10,
                    auto_start=True,
                )
            ],
            zero_stiffness_joints=zero_stiffness_joints(OPENYAM, teach=True),
        ),
        OpenYamConnection.blueprint(
            **arm_declaration(OpenYamConnection).model_dump(), teach=True, can_port=can_port
        ),
    ).remappings(arm_remaps(OpenYamConnection, OpenYamCoordinator))


def watch() -> None:
    arm = cc.Arm(BASE_HEIGHT_M)
    offsets = np.zeros(6)
    if JOINT_CORRECTION_FILE.is_file():
        offsets = np.asarray(json.loads(JOINT_CORRECTION_FILE.read_text())["offset_rad"])
    app = Dimos.connect()
    names = [f"arm/yam_joint{i}" for i in range(1, 7)]
    while True:
        msg: JointState = app.peek_stream("joint_state", timeout=2.0)
        position = dict(zip(msg.name, msg.position, strict=False))
        q = np.array([position[n] for n in names]) + offsets
        tip = arm.tip(q)
        x, y, z = tip[:3, 3]
        approach = tip[:3, 0]
        pitch = math.degrees(math.asin(float(np.clip(-approach[2], -1, 1))))
        print(
            f"grasp point ({x:+.3f}, {y:+.3f}, {z:.3f}) m  {math.hypot(x, y):.2f} m from the "
            f"base  gripper pitch {pitch:3.0f} deg (90 = straight down)  "
            f"fingertips {z - 0.02 * math.sin(math.radians(pitch)):.3f} m up",
            flush=True,
        )
        time.sleep(0.3)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("command", choices=["run", "watch"])
    parser.add_argument("--can-port", default="can0")
    args = parser.parse_args()
    if args.command == "run":
        ModuleCoordinator.build(teach_stack(args.can_port)).loop()
    else:
        watch()


if __name__ == "__main__":
    main()
