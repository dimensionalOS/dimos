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

"""Small control-boundary tests for the Office 2 tracking law."""

from dataclasses import replace

from delivery_motion import Follower, Pinch, Reach, Segment, View
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.body_reference import BodyTarget


def reference() -> BodyTarget:
    return BodyTarget(
        generation=2,
        execution_id="trial",
        drive=np.zeros(3),
        height=None,
        wrists=np.zeros((2, 3)),
        wrist_quat=np.array([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]),
        pitch=0.0,
        yaw=None,
        continuity_m_per_rad=0.065,
        openings=(1.0, 1.0),
        gravity=False,
        running=True,
    )


def pick() -> Segment:
    ticks = dict(
        over=0, lower=100, close=245, lift=300, move=400, release=630, retract=725, done=790
    )
    return Segment(0, 0, 800, 1, ticks, np.zeros((800, 2, 3)), np.zeros((800, 3)))


def test_quaternion_filter_preserves_unit_length_without_pitch_adjustment() -> None:
    nominal = reference()
    high = Rotation.from_euler("y", 0.8).as_quat(scalar_first=True)
    flipped = replace(nominal, wrist_quat=np.stack([high, -high]))
    recording: list[BodyTarget | None] = [nominal if i < 400 else flipped for i in range(800)]
    follower = Follower(pick(), recording, Reach(smooth_ticks=9))
    np.testing.assert_allclose(np.linalg.norm(follower.rotations, axis=1), 1.0, atol=1e-12)
    halfway = Rotation.from_quat(follower.rotations[400], scalar_first=True).as_rotvec()
    assert 0.4 < halfway[1] < 0.43


def test_single_hand_correction_uses_pelvis_frame_and_preserves_input() -> None:
    nominal = reference()
    follower = Follower(pick(), [nominal] * 800, Reach())
    turn = Rotation.from_euler("z", np.pi / 2).as_matrix()
    error = np.array([[0.1, 0.1, 0.1], [0.02, 0.0, 0.04]])
    command = follower.command(100, nominal, View(turn, error, np.zeros(3), np.eye(3)))
    assert command.wrists is not None
    np.testing.assert_allclose(
        command.wrists, [[0.0, 0.0, 0.0], [0.0, 0.02 * 0.45 * 0.13, 0.0]], atol=1e-12
    )
    np.testing.assert_array_equal(nominal.wrists, np.zeros((2, 3)))
    assert command.openings == nominal.openings


def test_insertion_tracks_the_moving_tote_not_the_pickup_location() -> None:
    nominal = reference()
    section = pick()
    section.placed[:, 0] = 0.08
    follower = Follower(section, [nominal] * 800, Reach())
    turn = Rotation.from_euler("z", np.pi / 2).as_matrix()
    view = View(np.eye(3), np.zeros((2, 3)), np.array([0.01, 0.08, 0.08]), turn)
    target = follower.command(510, nominal, view)
    assert target.wrists is not None
    np.testing.assert_allclose(
        target.wrists, [[0.0, 0.0, 0.0], [-0.01 * 0.45 * 0.13, 0.0, 0.0]], atol=1e-12
    )


def test_opposing_grips_rotate_with_the_rim() -> None:
    pose = reference()
    segment = Segment(
        6,
        0,
        30,
        None,
        dict(tote_lower=5, tote_close=50, tote_lift=60),
        np.tile([[-0.1, 0.0, 0.0], [0.1, 0.0, 0.0]], (30, 1, 1)),
        np.zeros((30, 3)),
    )
    turn = Rotation.from_euler("z", np.pi / 2).as_matrix()
    view = View(np.eye(3), np.zeros((2, 3)), np.zeros(3), turn)
    target = Follower(segment, [pose] * 30, Pinch()).command(10, pose, view)
    assert target.wrists is not None
    np.testing.assert_allclose(
        target.wrists, np.array([[0.0, -0.1, 0.0], [0.0, 0.1, 0.0]]) * 0.45 * 0.13, atol=1e-12
    )
