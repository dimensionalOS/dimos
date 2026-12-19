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
from scipy.spatial.transform import Rotation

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
    count: int,
    *,
    gap: float = 0,
    loose_width: float = 0.05,
    loose_x: float = 0.21,
    yaw: float = 0.0,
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
            c, s = np.cos(yaw), np.sin(yaw)
            dx, dy = u * 0.58 + 0.04 - a, v * 0.58 - b
            mask = (abs(c * dx + s * dy) < loose_width / 2) & (
                abs(-s * dx + c * dy) < loose_width / 2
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


@pytest.mark.parametrize("partly_hidden", [False, True])
def test_inventory_measures_the_barrel_below_a_tapered_pump_shoulder(partly_hidden: bool) -> None:
    _, depth, camera = observation(1, loose_x=-0.21)
    # Add a second bottle on the opposite side. Intersect the actual
    # pinhole rays with a vertical 64 mm barrel, then draw its narrower
    # shoulder and asymmetric pump. Only the near arc of the wall is visible.
    y, x = np.indices(depth.data.shape)
    u, v = (x - LENS.cx) / LENS.fx, (LENS.cy - y) / LENS.fy
    barrel_x = 0.27 if partly_hidden else 0.21
    dx = barrel_x - camera.translation.x
    a = u**2 + v**2
    b = dx * u
    disc = b**2 - a * (dx**2 - 0.032**2)
    rays = (disc > 0) & (b > 0)
    hit = (b[rays] - np.sqrt(disc[rays])) / a[rays]
    depth.data[rays] = np.where((hit >= 0.586) & (hit < 0.68), hit, depth.data[rays])
    for z, radius in ((0.586, 0.032), (0.577, 0.027), (0.568, 0.020)):
        depth.data[(u * z - dx) ** 2 + (v * z) ** 2 <= radius**2] = z
    if partly_hidden:
        # A nearer bottle hides one side of the body, leaving a 41 mm chord
        # on the 64 mm barrel. Its pump head remains in view above the occluder.
        depth.data[(u > 0.2) & (v * 0.586 > 0.004)] = 0
    depth.data[(abs(u * 0.51 - dx - 0.010) < 0.019) & (abs(v * 0.51) < 0.010)] = 0.51

    view = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)
    measured = sorted(zip(view.loose, view.loose_widths, strict=True))
    np.testing.assert_allclose([xy for xy, _ in measured], [(-0.21, 0), (barrel_x, 0)], atol=0.002)
    np.testing.assert_allclose([width for _, width in measured], [0.050, 0.064], atol=0.002)


def test_adjacent_bottles_keep_separate_body_fits_after_a_bump() -> None:
    _, depth, camera = observation(0)
    # 76 mm centre separation. The left paddle extends towards its neighbour,
    # so assigning pixels by the paddle alone inflates the measured width.
    y, x = np.indices(depth.data.shape)
    u, v = (x - LENS.cx) / LENS.fx, (LENS.cy - y) / LENS.fy
    tracker = RimTracker(LENS, SIZE, [BENCH])
    spans = []
    dx = 0.21 - camera.translation.x
    for b, width, offset in ((-0.038, 0.057, 0.014), (0.038, 0.064, 0.009)):
        body = (abs(u * 0.58 - dx) < width / 2) & (abs(v * 0.58 - b) < width / 2)
        depth.data[body] = 0.58
        # The measured span runs between the outermost sampled pixel centres.
        rows = np.argwhere(body[:: tracker.stride, :: tracker.stride])
        spans.append(np.ptp(rows, axis=0).max() * tracker.stride * 0.58 / LENS.fx)
        depth.data[(u * 0.535 - dx) ** 2 + (v * 0.535 - b) ** 2 < 0.012**2] = 0.535
        depth.data[(abs(u * 0.51 - dx) < 0.010) & (abs(v * 0.51 - b - offset) < 0.019)] = 0.51

    seen = inventory(tracker, BENCH, depth, camera)
    order = np.argsort(np.asarray(seen.loose)[:, 1])
    np.testing.assert_allclose(
        np.asarray(seen.loose)[order], [(0.21, -0.038), (0.21, 0.038)], atol=0.002
    )
    np.testing.assert_allclose(np.asarray(seen.loose_widths)[order], spans, atol=1e-6)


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


def test_missing_rail_inside_the_image_is_not_a_cropped_tote() -> None:
    rgb, depth, camera = observation(0, gap=0.096)
    # Keep one full long rail with the two adjacent half rails. The opposite
    # side should be visible from overhead. The missing half is unexplained.
    rgb.data[: int(LENS.cy)] = 0
    with pytest.raises(ValueError, match="rim dimensions"):
        blue_rim_clearance(RimTracker(LENS, SIZE, [BENCH]), BENCH, rgb, depth, camera)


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


@pytest.mark.parametrize("paddle", [False, True])
def test_far_bottle_with_neck_at_image_edge_is_counted_once(paddle: bool) -> None:
    _, depth, camera = observation(0)
    # The shoulder and a strip of the neck are visible at the far end of
    # the bench. Only an inward-facing paddle reaches into the image.
    y, x = np.indices(depth.data.shape)
    u, v = (x - LENS.cx) / LENS.fx, (LENS.cy - y) / LENS.fy
    depth.data[(abs(u * 0.58) < 0.0285) & (abs(v * 0.58 - 0.305) < 0.0285)] = 0.58
    depth.data[(u * 0.532) ** 2 + (v * 0.532 - 0.305) ** 2 < 0.013**2] = 0.532
    if paddle:
        depth.data[(abs(u * 0.52 - 0.004) < 0.007) & (abs(v * 0.52 - 0.297) < 0.019)] = 0.52
    seen = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)
    assert not seen.packed
    np.testing.assert_allclose(seen.loose, [(0.04, 0.305)], atol=0.003)
    np.testing.assert_allclose(seen.loose_widths, [0.057], atol=0.004)


def test_partial_neck_at_image_edge_does_not_replace_a_body_measurement() -> None:
    _, depth, camera = observation(0)
    depth.data[:5, 310:330] = 0.54
    with pytest.raises(ValueError, match="shoulder is occluded"):
        inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)


@pytest.mark.parametrize("heading", [0.0, 0.8, -1.7])
def test_tilted_pump_is_measured_below_its_tip(heading: float) -> None:
    # A 40 mm paddle leaning with the bottle drops 12 mm from tip to stem.
    # A horizontal 5 mm slice sees only a short patch of the paddle.
    x, y = np.meshgrid(np.linspace(-0.02, 0.02, 21), np.linspace(-0.01, 0.01, 11))
    paddle = np.stack((x, y, 0.174 + 0.30 * x), axis=-1)
    paddle = (paddle @ Rotation.from_euler("z", heading).as_matrix().T).astype(np.float32)
    paddle += np.array([0.04, -0.07, BENCH.height], dtype=np.float32)

    np.testing.assert_allclose(pump_tops(paddle, BENCH), [(0.04, -0.07)], atol=0.001)
    assert not pump_tops(paddle[:, -10:], BENCH)


def test_inclined_collar_requires_visible_shoulder() -> None:
    x, y = np.meshgrid(np.linspace(-0.018, 0.018, 19), np.linspace(-0.008, 0.008, 9))
    collar = np.stack((x, y, BENCH.height + 0.149 + 0.70 * x), axis=-1).astype(np.float32)
    shoulder = np.stack((x * 1.6, y * 2.0, np.full_like(x, BENCH.height + 0.126)), axis=-1).astype(
        np.float32
    )
    assert not pump_tops(np.vstack([np.zeros_like(shoulder), collar]), BENCH)
    np.testing.assert_allclose(
        pump_tops(np.vstack([shoulder, collar]), BENCH), [(0, 0)], atol=0.002
    )


def test_overhanging_body_crossing_paddle_in_projection() -> None:
    x, y = np.meshgrid(np.linspace(-0.019, 0.019, 20), np.linspace(-0.009, 0.009, 10))
    paddle = np.stack((x, y, np.full_like(x, BENCH.height + 0.170)), axis=-1).astype(np.float32)
    wall = np.stack((x + 0.028, y, np.full_like(x, BENCH.height + 0.191)), axis=-1).astype(
        np.float32
    )
    assert not pump_tops(wall, BENCH)
    np.testing.assert_allclose(pump_tops(np.vstack([wall, paddle]), BENCH), [(0, 0)], atol=0.001)


def test_camera_cut_through_collar_requires_visible_shoulder() -> None:
    x, y = np.meshgrid(np.linspace(-0.017, 0.017, 19), np.linspace(0.006, -0.006, 9))
    collar = np.stack((x, y, BENCH.height + 0.155 + y * 0.75), axis=-1).astype(np.float32)
    shoulder = np.stack((1.7 * x, y, np.full_like(x, BENCH.height + 0.134)), axis=-1)
    clipped = np.vstack([collar, shoulder.astype(np.float32)])

    np.testing.assert_allclose(pump_tops(clipped, BENCH), [(0.0, 0.0)], atol=0.001)
    assert not pump_tops(collar, BENCH)
    assert not pump_tops(np.vstack([np.zeros_like(clipped[:1]), clipped]), BENCH)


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

    # The taller lever crosses the stem bisector by one row of ten pixels.
    # Its tip must not eclipse the lower neighbour's entire visible paddle.
    heads[0][:, :, 2] += 0.009
    heads[1][0, :, 2] += 0.009
    assert len(pump_tops(np.concatenate(heads + [neck[::2] for neck in necks]), BENCH)) == 2


@pytest.mark.parametrize("pitch", [-24, -18, -12, 9, 18, 24])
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


def test_oblique_view_of_loaded_tote_distinguishes_its_lip_from_the_lower_rail() -> None:
    rgb, depth, _ = observation(0)
    # Downward-looking head, tote tilted across both axes. Both rails are
    # blue, but the bottles and grippers obscure most of the far lip.
    pose = np.eye(4)
    pose[:3, :3] = (
        Rotation.from_euler("ZY", [6, 41], degrees=True)
        * Rotation.from_quat([0.5, -0.5, 0.5, -0.5], scalar_first=True)
    ).as_matrix()
    pose[:3, 3] = (-0.374, -0.061, 1.234)
    camera = Transform.from_matrix(pose, ts=2.0, frame_id="survey", child_frame_id="head")
    y, x = np.indices(depth.data.shape)
    rays = (
        np.stack(((x - LENS.cx) / LENS.fx, (y - LENS.cy) / LENS.fy, np.ones_like(x)), axis=-1)
        @ pose[:3, :3].T
    )
    rgb.data[:] = 0
    depth.data[:] = (BENCH.height - pose[2, 3]) / rays[..., 2]
    frame = Rotation.from_euler("YX", [16, 9], degrees=True).as_matrix()
    origin = (pose[:3, 3] - [0, 0, BENCH.height + 0.09]) @ frame
    direction = rays @ frame
    for height in (0.010, SIZE[2]):
        distance = (height - origin[2]) / direction[..., 2]
        across = origin[0] + distance * direction[..., 0]
        along = abs(origin[1] + distance * direction[..., 1])
        if height == SIZE[2]:
            visible = (abs(across) < 0.095) & (
                (across < -0.081) | ((along > 0.130) & ((across < -0.050) | (across > 0.081)))
            )
        else:
            visible = (across > -0.095) & (across < -0.076)
        visible &= along < 0.145
        depth.data[visible] = distance[visible]
        rgb.data[visible] = [25, 80, 155]

    tracker = RimTracker(LENS, SIZE, [BENCH])
    seen = blue_rim_clearance(tracker, BENCH, rgb, depth, camera)
    np.testing.assert_allclose(seen.base_center, (0, 0), atol=0.003)
    assert seen.gap_m == pytest.approx(0.09, abs=0.002)


def test_held_rim_plane_excludes_non_blue_gripper_faces_and_blue_floor() -> None:
    rgb, depth, camera = observation(0, gap=0.1)
    y, x = np.indices(depth.data.shape)
    u, v = (x - LENS.cx) / LENS.fx, (LENS.cy - y) / LENS.fy
    # A strip of the interior floor seen between bottles, well below the lip.
    floor = (abs(u * 0.59 + 0.04) < 0.108) & (abs(v * 0.59) < 0.012)
    depth.data[floor] = 0.59
    rgb.data[floor] = [25, 80, 155]
    # The hands obscure part of both short edges, at a different elevation.
    fingers = (abs(abs(u * 0.36 + 0.04) - 0.14) < 0.02) & (abs(v * 0.36) < 0.045)
    depth.data[fingers] = 0.36
    rgb.data[fingers] = [100, 100, 100]
    view = blue_rim_clearance(RimTracker(LENS, SIZE, [BENCH]), BENCH, rgb, depth, camera)
    np.testing.assert_allclose(view.base_center, (0.0, 0.0), atol=0.002)
    assert view.gap_m == pytest.approx(0.1, abs=0.002)


def test_bumped_bottle_keeps_its_center_and_exposes_a_graspable_face() -> None:
    _, depth, camera = observation(1, yaw=np.deg2rad(56))
    found = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)
    np.testing.assert_allclose(found.loose, [(0.21, 0)], atol=0.002)
    assert np.rad2deg(found.loose_yaws[0]) == pytest.approx(-34, abs=1.5)


@pytest.mark.parametrize("side", [-1, 1])
def test_neck_at_side_of_head_image_recovers_visible_body(side: int) -> None:
    _, depth, camera = observation(0)
    y, x = np.indices(depth.data.shape)
    u, v = side * (x - LENS.cx) / LENS.fx, (LENS.cy - y) / LENS.fy
    depth.data[(abs(u * 0.58 - 0.413) < 0.0285) & (abs(v * 0.58) < 0.0285)] = 0.58
    depth.data[(u * 0.532 - 0.413) ** 2 + (v * 0.532) ** 2 < 0.013**2] = 0.532
    seen = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)
    np.testing.assert_allclose(seen.loose, [(0.04 + side * 0.413, 0.0)], atol=0.003)
    assert seen.loose_pumps == (None,)


def test_sideways_bottle_adds_a_body_without_a_visible_paddle() -> None:
    _, depth, camera = observation(0)
    floor = (0.261, 0.1585)
    empty = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera, floor_m=floor)
    y, x = np.indices(depth.data.shape)
    u, v = (x - LENS.cx) / LENS.fx, (LENS.cy - y) / LENS.fy
    # A horizontal bottle lies low in the tote. A high background patch
    # projecting into the other pocket must not contribute to occupancy.
    depth.data[(abs(u * 0.61 + 0.10) < 0.046) & (abs(v * 0.61) < 0.030)] = 0.61
    depth.data[(abs(u * 0.23 - 0.020) < 0.030) & (abs(v * 0.23) < 0.030)] = 0.23
    loaded = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera, floor_m=floor)
    assert loaded.packed == ()
    assert loaded.added_body(empty)
    assert not loaded.added_body(loaded)
    np.testing.assert_allclose(
        loaded.occupied(((-0.06, 0.0), (0.06, 0.0))), [(-0.06, 0)], atol=0.004
    )


def test_receiver_separates_coplanar_contents_from_the_observed_blue_lip() -> None:
    rgb, depth, camera = observation(0)
    # The shoulders of the loaded bottles appear at lip height.
    depth.data[198:282, 218:360] = 0.68 - SIZE[2]
    view = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera, blue_rim_rgb=rgb)
    np.testing.assert_allclose(tuple(view.container.translation), [0, 0, BENCH.height], atol=0.003)
    assert view.surface_z == pytest.approx(BENCH.height, abs=0.001)
