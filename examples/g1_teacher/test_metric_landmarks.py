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

"""Geometry of calibrated RGB-D labels and decoded landmark maps."""

from metric_landmarks import Plane, coordinates
import numpy as np


def test_grid_round_trip_uses_column_then_row_for_image_labels() -> None:
    plane = Plane((8, 12), 0.005, 0.10)
    center = np.array([-0.53, 0.28])
    p = np.array([[-0.520, 0.275], [-0.535, 0.285]])
    pix = plane.pixels(p, center)
    np.testing.assert_allclose(pix, [[5, 6], [7, 3]])
    np.testing.assert_allclose(plane.points(pix, center), p)


def test_overhead_projects_the_color_and_height_of_a_measured_surface() -> None:
    plane = Plane((4, 4), 0.01, 0.10)
    camera = np.array([0.0, 0.0, 1.1])
    optical = np.diag([1.0, -1.0, -1.0])
    lens = np.array([100.0, 100.0, 2.0, 2.0])
    # At (X,Y)=(1,1) cm the optic sees col 3, row 1.
    rgb = np.zeros((5, 5, 3), dtype=np.uint8)
    rgb[1, 3] = [9, 17, 14]
    depth = np.full((5, 5), 1.1, dtype=np.float32)
    depth[1, 3] = 1.01
    depth[2, 2] = 0
    img = plane.project(rgb, depth, camera, optical, lens, np.zeros(2), 0.0)
    np.testing.assert_array_equal(img[3, 3], [9, 17, 14, 110])
    assert img[1, 1, 3] == 20
    assert img[2, 2, 3] == 0


def test_subpixel_coordinates_keep_independent_landmark_channels() -> None:
    z = np.full((2, 3, 5), -100.0, dtype=np.float32)
    z[0, 2, 0:2] = 0
    z[1, 1, 3] = 0
    np.testing.assert_allclose(coordinates(z, 4), [[2, 8], [12, 4]], atol=1e-6)
