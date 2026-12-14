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

"""The RGB-only lift on synthetic cameras: outlines drawn from known shapes are measured back."""

import numpy as np
import pytest

from dimos.perception.camera_view import CameraView
from dimos.perception.localize.hull import HullView, match_views, measure_hull, seen_view
from dimos.perception.localize.testing import (
    HEAD,
    TABLE_Z,
    WRIST,
    box_corners,
    look_at,
    outline,
    pinhole,
)


def round_outline(
    camera: CameraView,
    center: list[float],
    radius: float,
    height: float,
    top_radius: float | None = None,
) -> np.ndarray:
    angle = np.linspace(0, 2 * np.pi, 64, endpoint=False)
    rings = []
    for r, z in ((radius, TABLE_Z), (top_radius or radius, TABLE_Z + height)):
        ring = np.column_stack([center[0] + r * np.cos(angle), center[1] + r * np.sin(angle)])
        rings.append(np.column_stack([ring, np.full(64, z)]))
    return outline(camera, np.vstack(rings))


@pytest.mark.parametrize("yaw", [0.0, 30.0])
def test_a_box_is_measured_within_5_mm_from_two_views(yaw: float) -> None:
    size = [0.08, 0.05, 0.06]
    center = [0.05, 0.10, TABLE_Z + size[2] / 2]
    corners = box_corners(center, size, yaw)
    views = [HullView(camera, outline(camera, corners)) for camera in (HEAD, WRIST)]
    result = measure_hull(views, TABLE_Z)
    assert not result.single_view
    assert np.linalg.norm(result.center - center) < 0.005
    assert result.top_z == pytest.approx(TABLE_Z + size[2], abs=0.005)
    assert sorted(result.size[:2]) == pytest.approx(sorted(size[:2]), abs=0.006)
    assert result.gap_m is not None and result.gap_m < 0.01
    assert result.shape == "box"
    # The fitted box's corners span the object.
    assert result.outline.shape == (8, 3)
    np.testing.assert_allclose(result.outline.mean(axis=0), result.center, atol=1e-9)


def test_a_single_view_measurement_is_flagged() -> None:
    corners = box_corners([0.05, 0.10, TABLE_Z + 0.03], [0.08, 0.05, 0.06], 0.0)
    result = measure_hull([HullView(HEAD, outline(HEAD, corners))], TABLE_Z)
    assert result.single_view
    assert result.warnings
    assert abs(result.center[0] - 0.05) < 0.01  # sideways position is still good
    assert result.outline.shape == (8, 3)


def test_a_cylinder_is_recognised_and_measured() -> None:
    center = [-0.12, 0.05]
    views = [HullView(c, round_outline(c, center, 0.06, 0.05)) for c in (HEAD, WRIST)]
    result = measure_hull(views, TABLE_Z)
    assert result.shape == "round"
    assert np.linalg.norm(result.center[:2] - center) < 0.005
    assert result.size[0] == pytest.approx(0.12, abs=0.006)
    assert result.top_z == pytest.approx(TABLE_Z + 0.05, abs=0.005)


def test_pixels_hidden_by_the_arm_do_not_carve_the_object() -> None:
    size = [0.08, 0.05, 0.06]
    center = [0.05, 0.10, TABLE_Z + size[2] / 2]
    corners = box_corners(center, size, 0.0)
    views = []
    for camera in (HEAD, WRIST):
        mask = outline(camera, corners)
        _, cols = np.nonzero(mask)
        blind = np.zeros_like(mask)
        blind[:, : int(np.percentile(cols, 30))] = True  # an arm covers the left third
        views.append(HullView(camera, mask & ~blind, blind))
    result = measure_hull(views, TABLE_Z)
    assert np.linalg.norm(result.center - center) < 0.006


def test_a_bowl_is_measured_as_a_frustum() -> None:
    center = [0.05, 0.10]
    views = [
        HullView(c, round_outline(c, center, 0.03, 0.055, top_radius=0.058)) for c in (HEAD, WRIST)
    ]
    result = measure_hull(views, TABLE_Z)
    assert result.shape == "round"
    assert result.diameters is not None
    assert result.diameters[0] == pytest.approx(0.06, abs=0.008)
    assert result.diameters[1] == pytest.approx(0.116, abs=0.006)
    assert np.linalg.norm(result.center[:2] - center) < 0.004
    assert result.top_z == pytest.approx(TABLE_Z + 0.055, abs=0.005)


def test_steep_views_do_not_invent_height_and_say_so() -> None:
    center = [0.05, -0.11]
    above = CameraView(
        pinhole("above", 397.04), look_at([0.10, -0.20, 1.20], [0.05, -0.11, TABLE_Z])
    )
    views = [
        HullView(c, round_outline(c, center, 0.032, 0.05, top_radius=0.06)) for c in (HEAD, above)
    ]
    result = measure_hull(views, TABLE_Z)
    assert result.top_z < TABLE_Z + 0.10
    assert np.linalg.norm(result.center[:2] - center) < 0.008
    assert any("steep" in w for w in result.warnings)


def test_an_outline_that_is_mostly_arm_is_not_an_object() -> None:
    mask = np.zeros((480, 640), bool)
    mask[100:200, 100:200] = True
    blind = np.zeros_like(mask)
    blind[100:200, 100:160] = True
    assert seen_view(HEAD, mask, blind) is None
    blind[:] = False
    blind[100:200, 100:130] = True
    view = seen_view(HEAD, mask, blind)
    assert view is not None and view.blind is blind
    assert not (view.mask & blind).any()
    assert seen_view(HEAD, np.zeros_like(mask)) is None


def test_outlines_of_two_objects_are_matched_across_cameras() -> None:
    near = box_corners([0.05, 0.10, TABLE_Z + 0.03], [0.06, 0.06, 0.06], 0.0)
    far = box_corners([-0.15, 0.02, TABLE_Z + 0.03], [0.06, 0.06, 0.06], 0.0)
    views = [
        HullView(HEAD, outline(HEAD, near)),
        HullView(HEAD, outline(HEAD, far)),
        HullView(WRIST, outline(WRIST, far)),
        HullView(WRIST, outline(WRIST, near)),
    ]

    groups = match_views(views, first="cam_head")

    assert [[v.camera.name for v in group] for group in groups] == [
        ["cam_head", "cam_left_wrist"],
        ["cam_head", "cam_left_wrist"],
    ]
    assert groups[0][1] is views[3] and groups[1][1] is views[2]


PUCK = ([0.02, 0.06], 0.032, 0.006)  # centre, radius, height: an air hockey puck


def test_a_given_height_settles_a_single_view_and_beats_the_guess() -> None:
    center, radius, height = PUCK
    view = HullView(HEAD, round_outline(HEAD, center, radius, height))
    given = measure_hull([view], TABLE_Z, height=height)
    assert given.height_from == "given"
    assert given.top_z == pytest.approx(TABLE_Z + height)
    assert np.linalg.norm(given.center[:2] - center) < 0.005
    guess = measure_hull([view], TABLE_Z)
    # A flat puck is guessed about as tall as it is wide.
    assert guess.height_from == "guess" and guess.size[2] > 5 * height
    # A tall object's place rests on its height too (a mallet, 7.4 cm to its knob's top): the
    # half-height footprint is still about a centimetre off, against twice that guessed.
    mallet = HullView(HEAD, round_outline(HEAD, center, 0.047, 0.074, top_radius=0.015))
    placed = measure_hull([mallet], TABLE_Z, height=0.074)
    guessed = measure_hull([mallet], TABLE_Z)
    placed_off = np.linalg.norm(placed.center[:2] - center)
    assert placed_off < 0.015
    assert placed_off < np.linalg.norm(guessed.center[:2] - center)


def test_several_views_carve_their_own_height() -> None:
    corners = box_corners([0.05, 0.10, TABLE_Z + 0.03], [0.08, 0.05, 0.06], 0.0)
    views = [HullView(camera, outline(camera, corners)) for camera in (HEAD, WRIST)]
    result = measure_hull(views, TABLE_Z, height=0.5)
    assert result.height_from == "views"
    assert result.top_z == pytest.approx(TABLE_Z + 0.06, abs=0.005)
