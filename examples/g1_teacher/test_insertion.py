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

"""Placement changes act on the held payload and leave pickup and release under skill control."""

from dataclasses import replace

from delivery_motion import PIVOT, Reach, View
from insertion import Insertion, Lower
import numpy as np
from scipy.spatial.transform import Rotation
from test_delivery_motion import pick, reference


def test_tilt_rotates_about_the_grasp_and_preserves_the_other_hand() -> None:
    nominal = reference()
    assert nominal.wrists is not None
    section = pick()
    section.ticks["set"] = 520
    shape = Insertion(0.055, -12.0)
    rotated = Lower(section, [nominal] * 800, Reach(), shape)
    plain = Lower(section, [nominal] * 800, Reach(), replace(shape, pitch_deg=0.0))
    view = View(np.eye(3), np.zeros((2, 3)), np.zeros(3), np.eye(3))
    for tick in (80, 550, 590, 790):
        a, b = (controller.command(tick, nominal, view) for controller in (rotated, plain))
        assert a.wrists is not None and b.wrists is not None
        assert a.wrist_quat is not None and b.wrist_quat is not None
        np.testing.assert_array_equal(a.wrists[0], nominal.wrists[0])
        assert a.openings == b.openings == nominal.openings
        ra = Rotation.from_quat(a.wrist_quat, scalar_first=True)
        rb = Rotation.from_quat(b.wrist_quat, scalar_first=True)
        np.testing.assert_allclose(
            a.wrists + ra.apply(PIVOT), b.wrists + rb.apply(PIVOT), atol=1e-12
        )
        angle = np.degrees((ra[1] * rb[1].inv()).magnitude())
        assert (angle > 5.0) if 500 < tick < 600 else (angle < 1e-10)


def test_pocket_height_is_relative_to_tote_and_feedback_holds_while_opening() -> None:
    nominal = reference()
    section = pick()
    section.ticks["set"] = 490
    servo = Lower(section, [nominal] * 800, Reach(), Insertion(0.045, 0.0))
    np.testing.assert_allclose(servo.placed[605], [0.085, 0.039, 0.045])
    view = View(np.eye(3), np.zeros((2, 3)), np.array([0.094, 0.039, 0.045]), np.eye(3))
    servo.command(605, nominal, view)
    previous = servo.aim.copy()
    assert previous[1, 0] < 0
    servo.command(650, nominal, replace(view, bottle_from_tote=np.array([0.0, 0.0, 0.0])))
    np.testing.assert_array_equal(servo.aim, previous)
    servo.command(745, nominal, view)
    np.testing.assert_array_equal(servo.aim, np.zeros((2, 3)))
