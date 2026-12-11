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

"""World reference integration, lookahead and preservation of wrist targets."""

import importlib.util

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)

from dimos.control.holosoma.policy import KeypointPoses
from dimos.control.holosoma.reference import GlobalReference


@pytest.fixture
def reference():
    return GlobalReference(
        KeypointPoses(
            np.array(
                [
                    [0, 0, 0],
                    [0, 0, 0.3],
                    [0, -0.1, -0.7],
                    [0, 0.1, -0.7],
                    [0.3, 0.2, 0.1],
                    [0.3, -0.2, 0.1],
                ]
            ),
            np.tile([1.0, 0, 0, 0], (6, 1)),
        ),
        np.array([2.0, 3.0, 0.8]),
        Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True),
    )


def test_body_velocity_turn_and_lookahead_preserve_world_targets(reference):
    # A quarter-circle: start heading north, drive at 1 m/s and turn 1 rad/s.
    # Radius is 1 m; root moves west by 1 m and north by 1 m.
    command = np.array([1.0, 0.0, 1.0])
    initial_local = reference.local_positions.copy()
    reference.advance(command, np.pi / 2)
    np.testing.assert_allclose(reference.position, [1.0, 4.0, 0.8], atol=1e-14)
    np.testing.assert_allclose(reference.rotation.apply([1.0, 0, 0]), [-1.0, 0, 0], atol=1e-14)
    future = reference.window(command, [0, 2, 4, 6, 8])
    np.testing.assert_allclose(future.positions[0, 4], [0.7, 3.8, 0.9], atol=1e-14)
    reference.advance(command, 0.16)
    actual = reference.window(np.zeros(3), [0])
    np.testing.assert_allclose(future.positions[-1], actual.positions[0], atol=1e-14)
    np.testing.assert_allclose(future.orientations[-1], actual.orientations[0], atol=1e-14)
    np.testing.assert_array_equal(reference.local_positions, initial_local)


def test_stopping_drive_keeps_calibrated_wrists_and_prescribed_torso(reference):
    targets = np.array([[0.4, 0.2, 0.2], [0.4, -0.2, 0.2], [0.0, 0.0, 0.3]])
    orientations = Rotation.from_euler("z", [[0.1], [-0.1], [0]]).as_quat(scalar_first=True)
    reference.set_three_point(targets, orientations)
    moving = reference.window(np.array([0.2, 0, 0]), [0])
    reference.advance(np.zeros(3), 0.5)
    held = reference.window(np.zeros(3), [0, 2, 4, 6, 8])
    np.testing.assert_allclose(held.positions, np.repeat(moving.positions, 5, axis=0))
    np.testing.assert_allclose(held.orientations, np.repeat(moving.orientations, 5, axis=0))
    np.testing.assert_array_equal(reference.local_positions[[4, 5, 1]], targets)
