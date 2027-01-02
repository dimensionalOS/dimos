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

from dimos.real2sim.survey.appearance import (
    Observation,
    Swatch,
    sample_surface,
    sample_surfaces,
    texture,
)
from dimos.real2sim.survey.landmarks import CameraView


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


def test_bilinear_samples_reject_partial_occluders_and_black_borders(swatch: Swatch) -> None:
    lens = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(16, 8.25, 8, 0),
        width=16,
        height=16,
    )
    depth = np.full((16, 16), 2, np.float32)
    depth[:, 4] = 1
    mask = np.ones(depth.shape, bool)
    mask[:, 8] = False
    photo = np.full((*depth.shape, 3), 88, np.uint8)
    _, visible = sample_surface(swatch, lens, photo, mask, depth)
    assert np.flatnonzero(~visible[0]).tolist() == [3, 4, 7, 8, 15]


def test_fill_never_counts_as_observed_or_copies_hidden_pixels(swatch):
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


def test_tile_reduces_wrap_seam_and_keeps_evidence(swatch):
    gradient = np.tile(np.arange(16, dtype=np.uint8)[None, :, None] * 8 + 40, (16, 1, 3))
    visible = np.ones(gradient.shape[:2], bool)
    sources = [(gradient, visible)] * 2
    tile, known, _ = texture(swatch.model_copy(update={"tile": True}), sources)
    assert np.abs(tile[:, 0].astype(float) - tile[:, -1]).mean() < 10
    assert np.all(known == 255)


def test_oblique_surface_uses_the_rendered_pixel_ray(swatch: Swatch) -> None:
    lens = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(30, 32, 32, 0),
        width=64,
        height=64,
    )
    surface = swatch.model_copy(
        update={
            "origin": (-0.7, -0.6, 1.4),
            "right": (1.4, 0, 0.9),
            "down": (0, 1.2, 0),
            "width": 48,
            "tolerance_m": 0.0005,
        }
    )
    # z = 1.85 + (0.9/1.4) * x in camera coordinates.
    u = (np.arange(64) + 0.5 - 32) / 30
    rendered = np.tile(1.85 / (1 - u * 0.9 / 1.4), (64, 1)).astype(np.float32)
    photo = np.ones((64, 64, 3), np.uint8)
    mask = np.ones((64, 64), bool)
    _, visible = sample_surface(surface, lens, photo, mask, rendered)
    assert visible.all()
    _, blocked = sample_surface(surface, lens, photo, mask, rendered - 0.03)
    assert not blocked.any()


def test_repeated_material_uses_only_observations_and_reports_actual_scale(swatch: Swatch) -> None:
    material = swatch.model_copy(update={"tile": True, "min_coverage": 0.4})
    visible = np.ones((16, 16), bool)
    visible[:4, :8] = False
    photo = np.full((16, 16, 3), 87, np.uint8)
    photo[~visible] = 255
    tile, mask, report = texture(material, [(photo, visible)] * 2)
    assert report["observed_crop_xywh"] == (0, 5, 16, 11)
    assert report["repeat_size_m"] == [2, 11 / 8]
    assert tile.shape == (11, 16, 3)
    assert np.all(tile == 87)
    assert mask.shape == visible.shape and np.all(mask[~visible] == 0)


def test_shared_views_are_captured_once_and_each_surface_keeps_its_own_image_order(
    swatch: Swatch,
) -> None:
    lens = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(16, 8, 8, 0),
        width=16,
        height=16,
    )
    visits: list[str] = []

    def observe(name: str) -> Observation:
        visits.append(name)
        return (
            lens,
            np.full((16, 16, 3), ord(name), np.uint8),
            np.ones((16, 16), bool),
            np.full((16, 16), 1 if name == "b" else 2, np.float32),
        )

    swatches = {
        "whole": swatch,
        "corner": swatch.model_copy(
            update={
                "images": ("c", "b", "a"),
                "right": (1.0, 0.0, 0.0),
                "down": (0.0, 1.0, 0.0),
                "width": 8,
            }
        ),
        "overlap": swatch.model_copy(update={"images": ("b", "c")}),
    }

    patches = dict(sample_surfaces(swatches, observe))

    assert visits == ["a", "b", "c"]
    assert list(patches) == list(swatches)
    for k, recipe in swatches.items():
        for source, (rgb, visible) in zip(recipe.images, patches[k], strict=True):
            assert rgb.shape == (recipe.width, recipe.width, 3)
            np.testing.assert_array_equal(rgb, ord(source))
            np.testing.assert_array_equal(visible, source != "b")
