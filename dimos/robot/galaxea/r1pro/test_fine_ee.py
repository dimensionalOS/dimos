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

"""FineEE moves each tool as its Joy-Con asks, measured on the joint targets it returns."""

import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.robot.galaxea.r1pro.config import R1PRO_CONTROL_MODEL, R1PRO_HOME_POSE
from dimos.robot.galaxea.r1pro.fine_ee import ARM_JOINTS, FineEE, FineEEConfig
from dimos.robot.galaxea.r1pro.joylo import UPPER
from dimos.robot.galaxea.r1pro.teleop_coordinator import shared_teleop_tasks
from dimos.teleop.joycon.mapping import JoyConReading

HOME = {name: R1PRO_HOME_POSE[name.split("/")[-1]] for name in UPPER}
CONFIG = FineEEConfig()
FORWARD = np.array(CONFIG.forward)
# Full stick up (the stick's y is +1 down), held for two seconds of 0.01 s ticks.
UP, TICKS = (0.0, -1.0), 200


@pytest.fixture(scope="module")
def robot_model():
    tasks = shared_teleop_tasks(dict.fromkeys(UPPER, 1.0), command_model=R1PRO_CONTROL_MODEL)
    return next(task for task in tasks if task.type == "teleop_ik").params["robot_model"]


@pytest.fixture(scope="module")
def fine(robot_model):
    return FineEE(robot_model)


def drive(fine, left=JoyConReading(), right=JoyConReading(), frozen=(False, False), ticks=TICKS):
    """Begin at HOME, hold the Joy-Cons as given, and return the joint targets at the end."""
    fine.begin(HOME)
    joints = dict(HOME)
    for _ in range(ticks):
        joints.update(fine.step((left, right), (frozenset(), frozenset()), 0.01, frozen))
    return joints


def moved(robot_model, joints, side):
    """How a fingertip moved from HOME: offset (m) and rotation vector (rad), in its HOME axes."""

    def tip(angles):
        parents = {joint.child_link: joint for joint in robot_model.model.load().joints}
        link, pose = f"{side}_gripper_link", np.eye(4)
        while link in parents:
            joint = parents[link]
            pose = joint.parent_from_child(angles.get(joint.name, 0.0)) @ pose
            link = joint.parent_link
        return pose[:3, :3], pose[:3, :3] @ FORWARD * CONFIG.tip_offset_m + pose[:3, 3]

    (start, start_tip), (now, now_tip) = tip(HOME), tip(joints)
    return start.T @ (now_tip - start_tip), Rotation.from_matrix(start.T @ now).as_rotvec()


def test_with_r_held_the_stick_moves_the_tip_along_the_tool_axis_only(fine, robot_model):
    joints = drive(fine, right=JoyConReading(frozenset({"R"}), UP))
    offset, turn = moved(robot_model, joints, "right")
    along = offset @ FORWARD
    # 0.01 m/s for 2 s; the arm trails its target by a little.
    assert 0.016 < along <= 0.0201
    assert np.linalg.norm(offset - along * FORWARD) < 1e-4
    assert np.linalg.norm(turn) < math.radians(0.1)


def test_with_l_released_the_stick_tilts_the_tool_about_its_tip(fine, robot_model):
    joints = drive(fine, left=JoyConReading(stick=(1.0, 0.0)))
    offset, turn = moved(robot_model, joints, "left")
    # 5 deg/s for 2 s, toward the right of the wrist camera's image.
    assert 8 < math.degrees(np.linalg.norm(turn)) <= 10.05
    assert Rotation.from_rotvec(turn).apply(FORWARD) @ CONFIG.image_right > 0.1
    assert np.linalg.norm(offset) < 1e-4


def test_a_frozen_arm_keeps_its_targets_while_the_other_arm_moves(fine, robot_model):
    # With no input, the first targets are where the arms stand.
    assert drive(fine, ticks=1) == pytest.approx(HOME, abs=1e-9)
    joints = drive(
        fine,
        left=JoyConReading(frozenset({"L"}), UP),
        right=JoyConReading(frozenset({"R"}), UP),
        frozen=(True, False),
    )
    left = [name for name in ARM_JOINTS if "/left_" in name]
    assert [joints[n] for n in left] == pytest.approx([HOME[n] for n in left], abs=1e-6)
    assert moved(robot_model, joints, "right")[0] @ FORWARD > 0.016


def test_up_and_down_change_one_arms_step_size_and_a_click_moves_by_it(robot_model):
    # Its own FineEE: the step size outlives begin, so the shared one would carry it.
    fine = FineEE(robot_model)
    fine.begin(HOME)
    joints = dict(HOME)

    def press(label, held=frozenset()):
        """Press a right Joy-Con label, let the arm settle; return how far the tip went right, m."""
        before = moved(robot_model, joints, "right")[0] @ CONFIG.image_right
        reading = JoyConReading(held)
        joints.update(
            fine.step((JoyConReading(), reading), (frozenset(), frozenset({label})), 0.01)
        )
        for _ in range(100):
            joints.update(fine.step((JoyConReading(), reading), (frozenset(), frozenset()), 0.01))
        return moved(robot_model, joints, "right")[0] @ CONFIG.image_right - before

    press("X")  # bigger
    assert fine.scale == (1.0, 5.0)
    assert press("A", held={"R"}) == pytest.approx(0.005, abs=2e-4)
    for _ in range(3):  # smaller, past the smallest
        press("B")
    assert fine.scale == (1.0, 0.2)
    assert press("A", held={"R"}) == pytest.approx(0.0002, abs=2e-5)
