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

from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.stereo import stereo_depth, stereo_partner


def _camera(x: float, y: float, z: float = 0.0) -> CameraView:
    return CameraView(
        center=(x, y, z),
        camera_from_world=np.eye(3).tolist(),
        width=384,
        height=288,
        intrinsics=(240.0, 192.0, 144.0, 0.0),
    )


@pytest.mark.parametrize(("dx", "dy"), [(12, 0), (-12, 0), (0, 12), (0, -12)])
def test_metric_depth_for_textured_plane_and_either_camera_order(dx, dy):
    image = np.random.default_rng(42).integers(0, 256, (288, 384, 3), dtype=np.uint8)
    partner = np.roll(image, (-dy, -dx), axis=(0, 1))
    depth = stereo_depth(_camera(0, 0), _camera(dx / 120, dy / 120), image, partner)
    assert depth.shape == (288, 384)
    assert np.count_nonzero(depth) > depth.size * 0.25
    assert np.median(depth[depth > 0]) == pytest.approx(2.0, abs=0.01)


def test_pure_rotation_or_forward_motion_cannot_supply_a_stereo_partner():
    first = _camera(0, 0)
    candidates = {"same": first, "forward": _camera(0, 0, 0.2)}
    assert stereo_partner(first, candidates) is None
    assert stereo_partner(first, {**candidates, "side": _camera(0.1, 0)}) == "side"
    image = np.zeros((288, 384, 3), np.uint8)
    assert not stereo_depth(first, _camera(0.1, 0), image, image).any()
    with pytest.raises(ValueError, match="baseline"):
        stereo_depth(first, first, image, image)
