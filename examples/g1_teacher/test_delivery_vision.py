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

"""Check the self-contained geometric assumptions of the source tracker."""

from delivery_motion import Segment
from delivery_vision import GRID, camera, layout, rim, stance
import numpy as np
from scipy.spatial.transform import Rotation


def test_head_separates_location_from_membership_and_missing_observations() -> None:
    logits = np.full((10, 4, 5), -60, dtype=np.float32)
    logits[0, 1, 3] = 60
    logits[3, 2, 2] = 60
    logits[6:, 0, 1] = 60
    center = np.array([-0.31, 0.05])
    xy, p, corners = layout(logits, center)
    np.testing.assert_array_equal(p.argmax(axis=1), [0, 1, 2])
    np.testing.assert_allclose(GRID.pixels(xy[:2], center), [[12, 4], [8, 8]])
    np.testing.assert_allclose(GRID.pixels(corners, center), [[4, 0]] * 4, atol=1e-10)


def test_rim_uses_both_axes_and_recovers_metric_pose() -> None:
    R = Rotation.from_euler("z", 1.33).as_matrix()
    xy = np.array([0.2, -0.4])
    corners = np.array([[-0.15, -0.1], [0.15, -0.1], [0.15, 0.1], [-0.15, 0.1]]) @ R[:2, :2].T + xy
    center, basis = rim(corners)
    np.testing.assert_allclose(center, xy)
    np.testing.assert_allclose(basis, R, atol=1.0e-12)


def test_body_sway_cancels_with_fixed_contacts() -> None:
    pts = np.zeros((6, 3))
    pts[2:4, 1] = [-0.12, 0.12]
    pts[2:4, 2] = -0.76
    R = np.repeat(np.eye(3)[None], len(pts), axis=0)
    feet = np.array([[[-0.05, 0.0, -0.03], [0.12, 0.0, -0.03]]] * 2)
    root = stance(pts, R, feet)
    np.testing.assert_allclose(root, [-0.035, 0, 0.795])
    shift = np.array([0.03, -0.01, 0.021])
    np.testing.assert_allclose(stance(pts - shift, R, feet) - root, shift)


def test_only_the_active_hand_requests_a_traverse_image() -> None:
    e = dict(over=400, lower=620, move=1000, set=1200, release=1400, done=1600)
    for h, side in enumerate(("left", "right")):
        s = Segment(1, 400, 1600, h, e, np.empty((0, 2, 3)), np.empty((0, 3)))
        assert camera(1020, s) == "head"
        assert camera(1035, s) == side
        assert camera(1155, s) == side
        assert camera(1395, s) is None
