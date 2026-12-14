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

"""Straightening a wide lens and bringing the depth back: OpenCV only."""

from __future__ import annotations

import cv2
from depth_pro_2_runtime.lens import PATCH, straightening
import numpy as np
import pytest

K = [263.7, 0.0, 327.5, 0.0, 263.7, 233.5, 0.0, 0.0, 1.0]
#: A wide rational lens like OpenYAM's wrist camera.
WIDE = [0.33, 0.3, 0.0, 0.0, 0.014, 0.67, 0.4, 0.085]


def test_a_pinhole_is_left_as_it_is() -> None:
    lens = straightening(640, 480, K, [0.0] * 5, "plumb_bob", 1.5)
    image = np.zeros((480, 640, 3), np.uint8)
    assert lens.straighten(image) is image and lens.fx == 263.7 and lens.size == (640, 480)


def test_a_wide_lens_gets_a_larger_pinhole_canvas_with_its_focal_length() -> None:
    lens = straightening(640, 480, K, WIDE, "rational_polynomial", 1.5)
    assert lens.fx == pytest.approx(263.7)
    width, height = lens.size
    assert 640 < width <= 960 and 480 < height <= 720
    assert width % PATCH == 0 and height % PATCH == 0


def test_depth_comes_back_on_each_picture_pixel_s_own_ray() -> None:
    # Depth that grows across the straightened picture lands on the picture's pixels where
    # their undistorted rays fall: their straightened x.
    lens = straightening(640, 480, K, WIDE, "rational_polynomial", 1.5)
    width, height = lens.size
    depth = np.tile(np.arange(width, dtype=np.float32), (height, 1))
    back = lens.back(depth)
    pixels = np.array([[327.0, 233.0], [450.0, 300.0], [150.0, 120.0]])
    # Converged undistortion: the default few iterations miss by a pixel on a wide lens.
    criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-9)
    expected = cv2.undistortPointsIter(
        pixels.reshape(-1, 1, 2), np.reshape(K, (3, 3)), np.array(WIDE), None, lens.P, criteria
    ).reshape(-1, 2)[:, 0]
    got = back[pixels[:, 1].astype(int), pixels[:, 0].astype(int)]
    np.testing.assert_allclose(got, expected, atol=0.05)


def test_a_flat_depth_stays_flat_where_the_canvas_covers_the_picture() -> None:
    lens = straightening(640, 480, K, WIDE, "rational_polynomial", 1.5)
    width, height = lens.size
    back = lens.back(np.full((height, width), 1.5, np.float32))
    covered = back > 0
    assert covered[100:380, 100:540].all()
    np.testing.assert_allclose(back[covered], 1.5, atol=1e-5)
