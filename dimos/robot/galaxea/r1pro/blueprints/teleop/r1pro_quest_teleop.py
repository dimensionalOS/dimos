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

"""Headset teleop through the arm driver, with R1ProQuestTeleop driving the arms.

The same run as r1pro-quest-real: everything on the robot, arms and torso on the
r1pro-control driver's springs, grippers and base through HDAS.
"""

import math

import numpy as np

from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo_desktop import (
    _ARM_CEILING,
    _ARM_RATE,
    _TRACKING_SPEED,
    _model,
    _vision,
)
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo_inputs import _transports
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo_real import _profile, make_joylo_real
from dimos.robot.galaxea.r1pro.collection import HARDWARE_WRIST_SHAPE, r1pro_collection
from dimos.robot.galaxea.r1pro.joylo import UPPER
from dimos.robot.galaxea.r1pro.quest_teleop import R1ProQuestTeleop
from dimos.robot.galaxea.r1pro.teleop_coordinator import shared_teleop_tasks
from dimos.robot.galaxea.r1pro.webxr import R1ProWebXRJoystick
from dimos.robot.usd_manager import UsdManager

_SIDES = ("left", "right")


def quest_teleop_blueprint() -> Blueprint:
    """R1ProQuestTeleop on the coordinator's headset inputs, with the R1 Pro's arm geometry."""
    task = next(t for t in shared_teleop_tasks(dict.fromkeys(UPPER, 1.0)) if t.type == "teleop_ik")
    model = task.params["robot_model"].model
    joints = {joint.name: joint for joint in model.load().joints}
    # Shoulder point on joint 1's axis, closest to joint 2's origin.
    shoulder_offsets = {}
    for side in _SIDES:
        axis = np.asarray(joints[f"r1pro/{side}_arm_joint1"].axis)
        origin = np.asarray(joints[f"r1pro/{side}_arm_joint2"].origin_xyz)
        shoulder_offsets[side] = tuple(axis * float(axis @ origin) / float(axis @ axis))
    # Wrist centre on joint 7's axis, closest to joint 6's origin (in link 7).
    wrist_offsets = {}
    for side in _SIDES:
        joint7 = joints[f"r1pro/{side}_arm_joint7"]
        axis = np.asarray(joint7.axis)
        origin = np.linalg.inv(joint7.parent_from_child(0.0))[:3, 3]
        wrist_offsets[side] = tuple(axis * float(axis @ origin) / float(axis @ axis))
    # Each arm straight forward with a small bend, as the calibrated headset module's reach.
    reach = dict.fromkeys(UPPER, 0.0)
    for side in _SIDES:
        for index, angle in ((1, -math.pi / 2), (4, -0.35), (6, 0.35)):
            reach[f"r1pro/{side}_arm_joint{index}"] = angle
    return (
        R1ProQuestTeleop.blueprint(
            input_timeout_s=0.3,
            model=model,
            body_frame="torso_link4",
            tool_frames={side: f"{side}_gripper_link" for side in _SIDES},
            shoulder_frames={side: f"{side}_arm_link1" for side in _SIDES},
            wrist_frames={side: f"{side}_arm_link7" for side in _SIDES},
            shoulder_offsets=shoulder_offsets,
            wrist_offsets=wrist_offsets,
            reach_joints=reach,
            torso_link_lengths=_profile.torso_link_lengths,
        )
        .remappings(
            [
                (R1ProQuestTeleop, "left_controller_output", "left_cartesian_command"),
                (R1ProQuestTeleop, "right_controller_output", "right_cartesian_command"),
                (R1ProQuestTeleop, "left_gripper_command", "webxr_left_gripper"),
                (R1ProQuestTeleop, "right_gripper_command", "webxr_right_gripper"),
            ]
        )
        .transports(_transports)
    )


def _drive_blueprint() -> Blueprint:
    """The left stick and right stick sideways as chassis speed, scaled by the shared speeds.

    No clutch here: the coordinator passes the speed only while R1ProQuestTeleop says
    chassis control is on. Right stick up/down is the module's torso, so lift_rate goes nowhere.
    """
    return R1ProWebXRJoystick.blueprint(enable_button=None).remappings(
        [
            (R1ProWebXRJoystick, "base_twist", "webxr_twist_command"),
            (R1ProWebXRJoystick, "lift_rate", "unused_quest_lift_rate"),
        ]
    )


def make_quest_teleop(*, recording: bool = False) -> MetaBlueprint:
    """Headset-only R1 Pro teleop on the robot, arms on the r1pro-control driver.

    Args:
        recording: Add the recorder and episode monitor. The run then needs
            --recorder.recording (a new folder on the robot) and --episodes.task.
    """
    return autoconnect(
        autoconnect(
            *([r1pro_collection(wrist_shape=HARDWARE_WRIST_SHAPE)] if recording else []),
            make_joylo_real(
                publish_odom_tf=True,
                enable_wrist_color=True,
                webxr=True,
                teleop_source="webxr",
                impedance=True,
                arm_driver=True,
                arm_rate=_ARM_RATE,
                arm_ceiling=_ARM_CEILING,
                tracking_speed=_TRACKING_SPEED,
            ),
            quest_teleop_blueprint(),
            _drive_blueprint(),
            _vision,
        ).hosted(tags={"r1pro": True}),
        UsdManager.blueprint(model=_model, unchanged_tf_hz=15).hosted(local=True),
    ).global_config(viewer="none", transport="zenoh", n_workers=11)


r1pro_quest_teleop = autoconnect(make_quest_teleop())
r1pro_quest_teleop_collect = autoconnect(make_quest_teleop(recording=True))
