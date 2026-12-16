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

import numpy as np
import pytest

from dimos.perception.survey.measure import crop, fit_arc, fit_plane, footprint


def test_crop_recovers_rotated_worktop_and_measured_plane():
    yaw = np.deg2rad(23)
    c, s = np.cos(yaw), np.sin(yaw)
    top = np.array([[1, 0.29], [-1, 0.29], [-1, -0.29], [1, -0.29]]) @ np.array([[c, s], [-s, c]])
    data = np.vstack([np.column_stack((top, np.full(4, 0.72))), [[0, 0, 1.03]]]).astype(np.float32)
    selection = crop(data, (-2, -2, 0.71), (2, 2, 0.73))
    surface = footprint(selection)
    assert surface.span == pytest.approx((2, 0.58))
    assert surface.center == pytest.approx((0.0, 0.0, 0.72), abs=1e-6)
    assert surface.yaw == pytest.approx(yaw)
    wall = fit_plane(selection[:, [2, 0, 1]])
    assert wall.center_m == pytest.approx((0.72, 0, 0))
    assert wall.normal == pytest.approx((1, 0, 0))
    assert wall.rms_m == pytest.approx(0)


def test_partial_arc_straddling_negative_axis_does_not_assume_a_diameter():
    theta = np.deg2rad(np.linspace(125, 215, 500))
    points = np.column_stack((2 + 1.23 * np.cos(theta), -1 + 1.23 * np.sin(theta), theta / 4))
    arc = fit_arc(points)
    assert arc.radius_m == pytest.approx(1.23)
    assert arc.sweep_rad == pytest.approx(np.pi / 2)
    assert arc.center_xy_m == pytest.approx((2, -1))
    assert arc.rms_m == pytest.approx(0)
    with pytest.raises(ValueError, match="non-collinear"):
        fit_arc(np.array([[1, 0, 1], [1, 1, 2], [1, 2, 3]], float))
