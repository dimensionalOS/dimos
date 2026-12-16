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

from dimos.perception.survey.appearance import Swatch, sample_surface, texture
from dimos.perception.survey.landmarks import CameraView


@pytest.fixture
def swatch():
    return Swatch(
        images=("a", "b"),
        origin=(-1, -1, 2),
        right=(2, 0, 0),
        down=(0, 2, 0),
        width=16,
        tolerance_m=0.01,
        min_coverage=0.8,
        remove_shading=False,
    )


def test_front_plane_does_not_take_occluders_or_missing_returns(swatch):
    lens = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(16, 8, 8, 0),
        width=16,
        height=16,
    )
    depth = np.full((16, 16), 2, dtype=np.float32)
    depth[0, :4] = [0, 1.98, 2.02, np.nan]
    mask = np.ones(depth.shape, bool)
    mask[0, 4] = False
    photo = np.arange(768, dtype=np.uint8).reshape((16, 16, 3))
    rgb, visible = sample_surface(swatch, lens, photo, mask, depth)
    mask[0, :4] = False
    np.testing.assert_array_equal(rgb, photo)
    np.testing.assert_array_equal(visible, mask)
    with pytest.raises(ValueError, match="behind"):
        sample_surface(swatch, lens.model_copy(update={"center": (0, 0, 3)}), photo, mask, depth)


def test_upstream_fill_never_counts_as_observed_or_copies_hidden_pixels(swatch):
    pytest.importorskip("aha3d.appearance.texture_guards")
    mask = np.ones((16, 16), bool)
    mask[7, 7] = False
    photo = np.full((16, 16, 3), 42, np.uint8)
    photo[7, 7] = 255
    hidden = (np.full_like(photo, 200), np.zeros_like(mask))
    rgb, evidence, report = texture(swatch, [(photo, mask), hidden])
    assert np.all(rgb == 42)
    assert evidence[7, 7] == 0
    assert 0.8 < report["coverage"] < 1
    with pytest.raises(ValueError, match="Insufficient"):
        texture(swatch, [hidden, hidden])
