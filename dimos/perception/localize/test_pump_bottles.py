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

"""Calibrated depth checks with an analytic bench, rim and variable number of pumps."""

import numpy as np
from numpy.typing import NDArray
import pytest

from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.localize.pump_bottles import (
    blue_rim_clearance,
    filter_depth,
    inventory,
    pump_tops,
)
from dimos.perception.localize.rim import RimTracker

BENCH = WorkSurface("bench", (-0.6, 0.6), (-0.6, 0.6), 0.75, ("+x",))
SIZE = (0.29, 0.19, 0.105)
LENS = CameraIntrinsics(width=640, height=480, fx=405, fy=405, cx=320, cy=240)


@pytest.mark.parametrize("x", [-0.185, 0.185])
def test_nearby_lip_is_excluded_from_the_bottle_shoulder_fit(x: float) -> None:
    _, depth, camera = observation(1, loose_x=x)
    seen = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)
    np.testing.assert_allclose(seen.loose, [(x, 0)], atol=0.003)


def observation(
    count: int, *, gap: float = 0, loose_width: float = 0.05, loose_x: float = 0.21
) -> tuple[Image, Image, Transform]:
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = (0.04, 0, 1.43)
    camera = Transform.from_matrix(pose, ts=2.0, frame_id="survey", child_frame_id="head")
    y, x = np.indices((480, 640))
    u, v = (x - 320) / 405, (240 - y) / 405
    z = 0.68 - gap - SIZE[2]
    dx, dy = abs(u * z + 0.04), abs(v * z)
    rim = (dx < 0.145) & (dy < 0.095) & ((dx > 0.133) | (dy > 0.083))
    depths = np.where(rim, z, 0.68)
    color = np.zeros((480, 640, 3), np.uint8)
    color[rim] = [25, 80, 155]
    for i, (a, b) in enumerate(
        [(loose_x, 0.0), (-0.06, 0.04), (0.0, 0.04), (0.06, 0.04), (-0.03, -0.04), (0.03, -0.04)][
            :count
        ]
    ):
        if not i:
            mask = (abs(u * 0.58 + 0.04 - a) < loose_width / 2) & (
                abs(v * 0.58 - b) < loose_width / 2
            )
            depths[mask] = 0.58
        crown = (abs(u * 0.51 + 0.04 - a) < 0.019) & (abs(v * 0.51 - b) < 0.010)
        depths[crown] = 0.51
    return (
        Image(color, ImageFormat.RGB, "head", 2.0),
        Image(depths.astype(np.float32), ImageFormat.DEPTH, "head", 2.0),
        camera,
    )


@pytest.mark.parametrize("count", [0, 1, 3, 6])
def test_counts_only_whats_visible(count: int) -> None:
    _, depth, camera = observation(count)
    found = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)
    assert len(found.packed) == max(0, count - 1)
    if count:
        np.testing.assert_allclose(found.loose, [(0.21, 0)], atol=0.002)
    else:
        assert found.loose == ()


def test_pump_top_alone_does_not_authorize_a_grasp() -> None:
    _, depth, camera = observation(1, loose_width=0.032)
    with pytest.raises(ValueError, match="square body"):
        inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)


def test_lift_estimate_requires_the_rim_and_synchronized_support() -> None:
    rgb, depth, camera = observation(0, gap=0.096)
    tracker = RimTracker(LENS, SIZE, [BENCH])
    reading = blue_rim_clearance(tracker, BENCH, rgb, depth, camera)
    np.testing.assert_allclose(reading.center, (0, 0), atol=0.002)
    assert reading.gap_m == pytest.approx(0.096, abs=0.002)
    rgb.data[:] = 0
    with pytest.raises(ValueError, match="visible blue rim"):
        blue_rim_clearance(tracker, BENCH, rgb, depth, camera)
    rgb.ts -= 0.04
    with pytest.raises(ValueError, match="synchronized"):
        blue_rim_clearance(tracker, BENCH, rgb, depth, camera)


def test_registered_depth_filter_preserves_holes_units_and_steps() -> None:
    raw = np.full((40, 60), 750, dtype=np.uint16)
    raw[:, 30:] = 955
    raw[20, 20] = 0
    raw[25, 25] += 4
    sensor = Image(raw, ImageFormat.DEPTH16, "head", 2.0)
    filtered = filter_depth(sensor)
    assert filtered.frame_id == "head" and filtered.ts == sensor.ts
    assert filtered.format == ImageFormat.DEPTH
    assert filtered.data[20, 20] == 0 and 0.750 <= filtered.data[25, 25] < 0.752
    np.testing.assert_allclose(filtered.data[20, 29:31], [0.750, 0.955], atol=1e-5)
    assert sensor.data[25, 25] == 754


def test_reacquire_pumps_with_depth_noise_and_missing_samples() -> None:
    _, raw, cam = observation(6)
    rng = np.random.default_rng(90791)
    z = (raw.data + rng.normal(0, 0.0026, raw.data.shape)).astype(np.float32)
    z[rng.random(z.shape) < 0.06] = 0
    depth = filter_depth(Image(z, ImageFormat.DEPTH, "head", 2.0))
    observed = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, cam)
    assert len(observed.packed) == 5
    np.testing.assert_allclose(observed.loose, [(0.21, 0)], atol=0.005)


def test_square_stock_at_both_widths_uses_the_shoulder_not_the_paddle() -> None:
    for size in (0.05, 0.07075):
        _, depth, camera = observation(6, loose_width=size)
        seen = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)
        assert len(seen.packed) == 5
        np.testing.assert_allclose(seen.loose, [(0.21, 0)], atol=0.002)


def test_touching_pump_levers_have_separate_measured_necks() -> None:
    def patch(x: float, z: float, size: float) -> NDArray[np.float32]:
        a, b = np.meshgrid(
            np.arange(-size, size, 0.002), np.arange(-0.010, 0.010, 0.002), indexing="ij"
        )
        return np.stack((a + x, b, np.full_like(b, BENCH.height + z)), axis=-1).astype(np.float32)

    necks = [patch(x, 0.154, 0.012) for x in (-0.032, 0.032)]
    heads = [patch(x, 0.172, 0.024) for x in (-0.025, 0.025)]
    assert len(pump_tops(np.concatenate(heads + necks), BENCH)) == 2
    assert not pump_tops(np.concatenate(necks), BENCH)
    assert not pump_tops(np.concatenate(heads), BENCH)


@pytest.mark.parametrize("pitch", [-12, 9])
def test_center_of_a_tilted_base_is_below_its_rim_along_the_normal(pitch: float) -> None:
    rgb, depth, camera = observation(0)
    gap = 0.095
    angle = np.deg2rad(pitch)
    c, s = np.cos(angle), np.sin(angle)
    y, x = np.indices(depth.data.shape)
    u, v = (x - LENS.cx) / LENS.fx, (LENS.cy - y) / LENS.fy
    # Intersect the actual optical rays with the inclined lip plane.
    z = (SIZE[2] - 0.04 * s - (0.68 - gap) * c) / (u * s - c)
    dx = np.abs((u * z + 0.04) * c - (0.68 - gap - z) * s)
    dy = np.abs(v * z)
    lip = (dx < 0.145) & (dy < 0.095) & ((dx > 0.133) | (dy > 0.083))
    depth.data[:] = np.where(lip, z, 0.68)
    rgb.data[:] = 0
    rgb.data[lip] = [25, 80, 155]
    tracker = RimTracker(LENS, SIZE, [BENCH])
    view = blue_rim_clearance(tracker, BENCH, rgb, depth, camera)
    np.testing.assert_allclose(view.center, (SIZE[2] * s, 0.0), atol=0.002)
    np.testing.assert_allclose(view.base_center, (0.0, 0.0), atol=0.002)
    assert view.gap_m == pytest.approx(gap, abs=0.002)

    # A missing patch of blue inside the lip must not reweight the height.
    rgb.data[lip & (u > 0.1) & (abs(v) < 0.1)] = 0
    second = blue_rim_clearance(tracker, BENCH, rgb, depth, camera)
    assert second.gap_m == pytest.approx(view.gap_m, abs=1e-6)
