# Copyright 2025-2026 Dimensional Inc.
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

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.object_map.placement import place_box, remove_floor

BOX = (270.0, 190.0, 370.0, 290.0)


@pytest.fixture
def camera_info():
    return CameraInfo(
        width=640,
        height=480,
        K=[500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0],
    )


@pytest.fixture
def world_to_optical():
    """Camera 1 m up, facing x."""
    return Transform(
        translation=Vector3(0.0, 0.0, 1.0),
        rotation=Quaternion(-0.5, 0.5, -0.5, 0.5),
        frame_id="world",
        child_frame_id="camera_optical",
    ).inverse()


def patch(x, y=0.0, z=1.0):
    """Flat grid of points facing the camera."""
    offsets = np.linspace(-0.1, 0.1, 5)
    return np.array([(x, y + dy, z + dz) for dy in offsets for dz in offsets])


def cloud(*parts):
    return PointCloud2.from_numpy(np.vstack(parts), frame_id="world", timestamp=1.0)


def test_picks_object_in_front_of_wall(camera_info, world_to_optical):
    scene = cloud(patch(3.0), patch(5.0), patch(5.1))

    points = place_box(BOX, scene, camera_info, world_to_optical)

    np.testing.assert_allclose(np.unique(points[:, 0]), [3.0], atol=1e-5)
    np.testing.assert_allclose(np.median(points, axis=0), [3.0, 0.0, 1.0], atol=1e-5)


def test_ignores_stray_points_before_object(camera_info, world_to_optical):
    scene = cloud(patch(1.5)[:2], patch(3.0))

    points = place_box(BOX, scene, camera_info, world_to_optical)

    np.testing.assert_allclose(np.unique(points[:, 0]), [3.0], atol=1e-5)
    np.testing.assert_allclose(np.median(points, axis=0), [3.0, 0.0, 1.0], atol=1e-5)


def test_one_stray_point_is_not_a_surface(camera_info, world_to_optical):
    scene = cloud(patch(1.5)[12:13], patch(3.0)[:8])

    points = place_box(BOX, scene, camera_info, world_to_optical)

    np.testing.assert_allclose(np.unique(points[:, 0]), [3.0], atol=1e-5)


def test_ignores_points_outside_box(camera_info, world_to_optical):
    scene = cloud(patch(2.0, y=1.0), patch(3.0))

    points = place_box(BOX, scene, camera_info, world_to_optical)

    np.testing.assert_allclose(np.unique(points[:, 0]), [3.0], atol=1e-5)
    np.testing.assert_allclose(np.median(points, axis=0), [3.0, 0.0, 1.0], atol=1e-5)


def test_remove_floor_follows_a_slope():
    x, y = np.meshgrid(np.arange(0.0, 6.0, 0.1), np.arange(-1.0, 1.0, 0.1))
    slope = np.column_stack((x.ravel(), y.ravel(), -0.15 * x.ravel()))
    plant = patch(5.0, z=-0.3)

    above = remove_floor(np.vstack((slope, plant)))

    np.testing.assert_allclose(above, plant)


def test_no_lidar_in_box_gives_no_position(camera_info, world_to_optical):
    scene = cloud(patch(3.0, y=1.5))

    assert place_box(BOX, scene, camera_info, world_to_optical) is None


def test_scattered_points_give_no_position(camera_info, world_to_optical):
    # Eight points, each 0.3 m further away.
    scene = cloud(*(patch(2.0 + 0.3 * step)[12:13] for step in range(8)))

    assert place_box(BOX, scene, camera_info, world_to_optical) is None
