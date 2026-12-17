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

"""Sensor and physical outcome regressions free of robot assets."""

from grade import grade
import numpy as np
from observation import SIDE, Head
from scipy.spatial.transform import Rotation

from dimos.evals.environments.lib.packing_score import _Force


def test_one_depth_return_is_relative_to_the_measured_hand():
    head = Head(np.zeros(3), Rotation.identity(), np.array([100.0, 100.0, 1.0, 1.0]))
    z = np.zeros((3, 3), np.float32)
    z[1, 1] = 0.9
    # One return at 0.9 m is 100 mm above the plane in these synthetic axes.
    view = head.crop(z, np.zeros(3), Rotation.identity(), np.array([0.003, 0.0, 0.9]), 0.8)
    np.testing.assert_array_equal(np.argwhere(view), [[SIDE // 2 - 2, SIDE // 2]])
    np.testing.assert_allclose(view.max(), 0.1 / 0.18, atol=1.0e-6)


def test_one_sided_or_interrupted_contact_cannot_claim_a_pickup():
    phase = np.array(["lift"] * 25 + ["move"])
    n = 10 * len(phase)
    bottle = np.tile([0.0, 0.0, 0.92, 1.0, 0.0, 0.0, 0.0], (n, 1))
    outside = np.ones(n, dtype=bool)
    forces = np.zeros((n, _Force.COUNT))
    forces[:, _Force.BOTTLE] = 3.0
    forces[:, _Force.BOTTLE + 2] = 2.0
    assert not grade(phase, bottle, forces, 0.725, outside)["pickup"]
    forces[:, _Force.BOTTLE + 2] = 0.0
    forces[:, _Force.BOTTLE + 1] = 2.0
    assert grade(phase, bottle, forces, 0.725, outside)["pickup"]
    forces[127, _Force.BOTTLE + 1] = 0.0
    assert not grade(phase, bottle, forces, 0.725, outside)["pickup"]


def test_bottle_supported_by_table_or_tote_fails_even_with_two_contacts():
    phase = np.array(["lift"] * 25 + ["move"])
    n = 10 * len(phase)
    bottle = np.tile([0.0, 0.0, 0.92, 1.0, 0.0, 0.0, 0.0], (n, 1))
    forces = np.zeros((n, _Force.COUNT))
    forces[:, _Force.BOTTLE : _Force.BOTTLE + 2] = 5.0
    assert not grade(phase, bottle, forces, 0.725, np.zeros(n, dtype=bool))["pickup"]
    forces[:, _Force.BOTTLE_SOURCE] = 2.0
    assert not grade(phase, bottle, forces, 0.725, np.ones(n, dtype=bool))["pickup"]
