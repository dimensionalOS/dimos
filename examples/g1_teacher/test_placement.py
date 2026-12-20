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

"""Check the grip-to-base transform at the boundary between two physical skills."""

from __future__ import annotations

from dataclasses import replace

from delivery_motion import PIVOT, Follower, Reach
import numpy as np
from placement import InHand, Place, place_from, seats, upright
from scipy.spatial.transform import Rotation
from test_delivery_motion import pick, reference


def test_upright_uses_the_bottle_axis_and_handles_an_aligned_load() -> None:
    for axis in (np.array([0.0, 0.0, 1.0]), np.array([0.8, 0.0, 0.6]), np.array([0.0, -0.6, 0.8])):
        np.testing.assert_allclose(
            Rotation.from_rotvec(upright(axis)).apply(axis), [0.0, 0.0, 1.0], atol=1e-12
        )


def test_separate_placement_starts_at_the_measured_grasp_then_opens_only_its_hand() -> None:
    initial = replace(reference(), openings=(0.3, 0.0))
    section = pick()
    section.ticks.update(clear=715, set=540)
    approach = Follower(section, [initial] * 800, Reach())
    approach.correction[1, 2] = 0.022
    placement = place_from(approach, [initial] * 800, seats(0)[1])
    assert isinstance(placement, Place)
    assert place_from(approach, [initial] * 800, None) is approach
    R = Rotation.from_euler("z", 0.5).as_matrix()
    W = Rotation.from_euler("zy", [-0.3, 0.6]).as_matrix()
    g = np.array([0.22, -0.03, 0.18])
    state = InHand(
        R,
        np.array([[0.1, 0.2, 0.3], [0.0, 0.0, 0.1]]),
        np.array([0.08, -0.2, 0.18]),
        R,
        g,
        W,
        np.array([0.0, 0.0, 1.0]),
    )
    command = placement.command(placement.begin, initial, state)
    assert command.wrists is not None and command.wrist_quat is not None
    rotation = Rotation.from_quat(command.wrist_quat[1], scalar_first=True)
    np.testing.assert_allclose(command.wrists[1] + rotation.apply(PIVOT), R.T @ g, atol=1e-12)
    np.testing.assert_allclose(rotation.as_matrix(), R.T @ W, atol=1e-12)
    np.testing.assert_array_equal(command.wrists[0], np.zeros(3))
    assert command.execution_id != initial.execution_id
    assert command.openings == initial.openings
    assert approach.correction[1, 2] == 0.022
    assert placement.command(section.ticks["release"], initial, state).openings == (0.3, 0.75)
    assert placement.command(section.ticks["retract"], initial, state).openings == initial.openings
