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


"""Metric depth tests with analytic pinhole intersections, no renderer or robot state."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.localize.pump_bottles import blue_rim_clearance
from dimos.perception.localize.rim import RimTracker

BENCH = WorkSurface("bench", (-0.8, 0.8), (-0.6, 0.6), 0.73, ("+x",))
LENS = CameraIntrinsics(width=640, height=480, fx=410, fy=410, cx=320, cy=240)
SIZE = (0.30, 0.20, 0.15)


@pytest.mark.parametrize("yaw", [-91, -84])
def test_tilted_landing_with_far_rail_above_the_frame(yaw: int) -> None:
    # One short rail is behind the hand, the far rail above the camera.
    # The visible outline is an L. Its minimum-area box cuts diagonally
    # through the missing side, moving the inferred center off the desk.
    angle = np.deg2rad(64)
    c, s = np.cos(angle), np.sin(angle)
    pose = np.eye(4)
    pose[:3, :3] = [[0, -s, c], [-1, 0, 0], [0, -c, -s]]
    pose[:3, 3] = [-0.38, 0, BENCH.height + 0.465]
    camera = Transform.from_matrix(pose, frame_id="map", child_frame_id="head", ts=1.0)
    v, u = np.indices((LENS.height, LENS.width))
    rays = (
        np.stack(((u - LENS.cx) / LENS.fx, (v - LENS.cy) / LENS.fy, np.ones_like(u)), axis=-1)
        @ pose[:3, :3].T
    )
    base_m = (0.26, 0.16)
    turn = Rotation.from_euler("ZYX", [yaw, -8, -4], degrees=True).as_matrix()
    drop = abs(turn[2, :2]) @ np.array(base_m) / 2
    origin = (pose[:3, 3] - [0, 0, BENCH.height + drop]) @ turn
    directions = rays @ turn
    z = (SIZE[2] - origin[2]) / directions[..., 2]
    a = origin[0] + directions[..., 0] * z
    b = origin[1] + directions[..., 1] * z
    lip = (abs(a) < 0.15) & (abs(b) < 0.1) & ((a < -0.134) | (abs(b) > 0.085))
    desk = (BENCH.height - pose[2, 3]) / rays[..., 2]
    rgb = np.zeros((*lip.shape, 3), dtype=np.uint8)
    rgb[lip] = [25, 80, 155]

    reading = blue_rim_clearance(
        RimTracker(LENS, SIZE, [BENCH]),
        BENCH,
        Image(rgb, ImageFormat.RGB, "head", 1.0),
        Image(np.where(lip, z, desk).astype(np.float32), ImageFormat.DEPTH, "head", 1.0),
        camera,
        base_m=base_m,
    )

    np.testing.assert_allclose(reading.base_center, [0, 0], atol=0.003)
    assert reading.gap_m == pytest.approx(drop, abs=0.001)
    assert reading.gap_m - reading.base_drop_m == pytest.approx(0, abs=0.001)


def capture(
    stamp: float = 1.0,
    *,
    centers: tuple[float, ...] = (-0.10,),
    yaw: float = 0.08,
    height: float = 0.73,
    solid: bool = False,
    noise: bool = False,
) -> tuple[Image, Transform]:
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[:3, 3] = (0.02, 0, 1.44)
    camera = Transform.from_matrix(pose, ts=stamp, frame_id="map", child_frame_id="head")
    y, x = np.indices((LENS.height, LENS.width))
    distance = pose[2, 3] - height - SIZE[2]
    depth = np.full(x.shape, pose[2, 3] - BENCH.height, dtype=np.float32)
    for center in centers:
        u = (x - LENS.cx) / LENS.fx * distance + pose[0, 3] - center
        v = -(y - LENS.cy) / LENS.fy * distance - 0.04
        dx = abs(u * np.cos(yaw) + v * np.sin(yaw))
        dy = abs(v * np.cos(yaw) - u * np.sin(yaw))
        outside = (dx < 0.15) & (dy < 0.1)
        if not solid:
            outside &= (dx > 0.134) | (dy > 0.084)
        depth[outside] = distance
    if noise:
        rng = np.random.default_rng(42)
        depth += rng.normal(0, 0.0006, depth.shape)
        depth[rng.random(depth.shape) < 0.015] = 0
    return Image(depth, ImageFormat.DEPTH, "head", stamp), camera


@pytest.mark.parametrize("noise", [True, False])
def test_locates_a_moved_rim_from_depth_and_measures_support(noise: bool) -> None:
    tracker = RimTracker(LENS, SIZE, [BENCH])
    for i, x in enumerate((-0.10, -0.087, -0.070)):
        pose, support = tracker.observe(*capture(1 + i / 30, centers=(x,), noise=noise))
        np.testing.assert_allclose(tuple(pose.translation), [x, 0.04, 0.73], atol=0.003)
        assert pose.frame_id == "map" and pose.ts == 1 + i / 30
        assert support == pytest.approx(0.73, abs=0.001)
        assert abs(Rotation.from_quat(tuple(pose.rotation)).as_euler("xyz")[2] - 0.08) < 0.02


def test_level_rim_is_separate_from_a_touching_depth_silhouette() -> None:
    tracker = RimTracker(LENS, SIZE, [BENCH])
    image, camera = capture(centers=(0.0,), yaw=0)
    # A shoulder 10 mm below the rim merges with it in the wide height slice.
    image.data[190:235, 414:458] = 0.57
    pose, support = tracker.observe(image, camera)
    np.testing.assert_allclose(tuple(pose.translation), [0.0, 0.04, 0.73], atol=0.003)
    assert support == pytest.approx(BENCH.height, abs=0.001)


def test_rejects_occlusion_ambiguous_instances_and_solid_tops() -> None:
    tracker = RimTracker(LENS, SIZE, [BENCH])
    with pytest.raises(ValueError, match="found 2"):
        tracker.observe(*capture(centers=(-0.20, 0.20)))
    with pytest.raises(ValueError, match="filled"):
        tracker.observe(*capture(solid=True))
    tracker.observe(*capture())
    with pytest.raises(ValueError):
        tracker.observe(*capture(1.03, centers=()))
    pose, _ = tracker.observe(*capture(1.5, centers=(-0.28,)))
    assert pose.translation.x == pytest.approx(-0.28, abs=0.002)


def test_wrong_camera_or_time_cannot_refresh_an_older_detection() -> None:
    tracker = RimTracker(LENS, SIZE, [BENCH])
    image, camera = capture()
    tracker.observe(image, camera)
    with pytest.raises(ValueError, match="increase"):
        tracker.observe(image, camera)
    with pytest.raises(ValueError, match="capture"):
        tracker.observe(capture(1.1)[0], camera)
    image.frame_id = "wrist"
    with pytest.raises(ValueError, match="optical"):
        tracker.observe(image, camera)
    assert tracker.stamp == 1.0


def test_front_face_constrains_a_cropped_rim_but_cannot_replace_it() -> None:
    tracker = RimTracker(LENS, SIZE, [BENCH])
    camera = np.eye(4)
    camera[:3, 3] = (0.54, 0, BENCH.height + 0.53)
    camera[:3, :3] = np.array([[0, 0.6, -0.8], [1, 0, 0], [0, -0.8, -0.6]])
    v, u = np.indices((LENS.height, LENS.width))
    rays = (
        np.stack(((u - LENS.cx) / LENS.fx, (v - LENS.cy) / LENS.fy, np.ones_like(v)), axis=-1)
        @ camera[:3, :3].T
    )
    # Analytic intersections with the worktop, open rim and near vertical wall.
    end = -0.53 / rays[..., 2]
    rim = -0.38 / rays[..., 2]
    x = 0.54 + rays[..., 0] * rim
    y = rays[..., 1] * rim
    border = np.maximum(abs(x) - 0.15, abs(y) - 0.10)
    visible = (border < 0) & (border > -0.015)
    wall = -0.39 / rays[..., 0]
    face = (abs(rays[..., 1] * wall) < 0.10) & (wall < end) & (wall > rim)
    for i, crop in enumerate((-0.16, 0.085, 0.16)):
        z = np.where(visible & (x > crop), rim, np.where(face, wall, end))
        depth = Image(z.astype(np.float32), ImageFormat.DEPTH, "head", 1 + i / 30)
        pose = Transform.from_matrix(camera, ts=depth.ts, frame_id="map", child_frame_id="head")
        if crop > 0.15:
            with pytest.raises(ValueError):
                tracker.observe(depth, pose)
            continue
        result, surface = tracker.observe(depth, pose)
        np.testing.assert_allclose(tuple(result.translation), (0, 0, BENCH.height), atol=0.003)
        assert surface == pytest.approx(BENCH.height, abs=0.001)


def test_bottle_crossing_both_rails_preserves_measurable_open_rim() -> None:
    tracker = RimTracker(LENS, SIZE, [BENCH])
    image, camera = capture(centers=(0.0,), yaw=0)
    # A pump lying across the tote occludes the middle of both rails.
    image.data[110:310, 287:323] = 0.51
    pose, support = tracker.observe(image, camera)
    np.testing.assert_allclose(tuple(pose.translation), [0.0, 0.04, 0.73], atol=0.003)
    assert support == pytest.approx(BENCH.height, abs=0.001)
