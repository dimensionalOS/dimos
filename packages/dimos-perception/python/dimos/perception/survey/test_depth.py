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

from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.perception.survey.depth import compare_depth, support_depth


def test_signed_error_and_coverage_are_separate() -> None:
    data = np.array([[0.5, 1.1, np.nan, 1, 0, 5]])
    render = np.array([[0.6, 1, 1, np.nan, 0, 0.5]])
    mask = np.array([[True, True, True, True, True, False]])
    r = compare_depth(data, render, mask, tolerance_m=0.05)
    assert r.pixels == 5 and r.paired == 2
    assert r.only_observed == r.only_rendered == r.neither == 1
    assert r.too_near == r.too_far == 1
    assert r.p95_absolute_m == pytest.approx(0.1)
    with pytest.raises(ValueError, match="overlapping"):
        compare_depth(data, render, np.zeros_like(mask), tolerance_m=0.05)
    with pytest.raises(ValueError, match="aligned"):
        compare_depth(data, render[:, 1:], mask, tolerance_m=0.05)


def test_rectified_axial_depth_does_not_use_slant_range() -> None:
    lens = CameraIntrinsics(width=5, height=3, fx=1, fy=1, cx=2, cy=1)
    cam = Registration(
        frame_id="room",
        optical_frame="eye",
        origin_m=(1, 0, 2),
        rotation_xyzw=(1, 0, 0, 0),
        depth_bias_m=0.01,
    )
    render = support_depth(lens, cam, x_m=(-0.5, 2.5), y_m=(-1.2, 1.2), height_m=1)
    assert np.allclose(render[:, 1:4], 1)
    assert np.isnan(render[:, [0, 4]]).all()
    behind = support_depth(lens, cam, x_m=(-0.5, 2.5), y_m=(-1.2, 1.2), height_m=3)
    assert np.isnan(behind).all()
