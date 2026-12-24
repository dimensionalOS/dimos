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

from pathlib import Path

import numpy as np
import pytest

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.lidar import Rig, project_returns, read_lidar, visible_returns


def test_sweeping_sensor_uses_per_return_time_and_extrinsic(tmp_path: Path) -> None:
    pytest.importorskip("dimos.registry.mapping", reason="deskew requires dimos-mapping")
    recording = tmp_path / "sweep.db"
    scan = PointCloud2.from_numpy(
        np.tile([1, 0, 0], (4, 1)).astype(np.float32),
        frame_id="scanner",
        timestamp=10,
        offset_times=np.array([0, 500000000, 1000000000, 1200000000], dtype=np.uint32),
    )
    with SqliteStore(path=recording) as store:
        store.stream("raw", PointCloud2).append(scan, ts=19)
        for i in (0, 1):
            pose = Pose(position=Vector3(0, 2 * i, 0), orientation=Quaternion(0, 0, i, 1 - i))
            odom = Odometry(ts=10.25 + i, frame_id="odom", child_frame_id="sensor", pose=pose)
            store.stream("sensor_odom", Odometry).append(odom, ts=21 + i)
    rig = Rig(
        scans="raw",
        poses="sensor_odom",
        translation_m=(0, 1, 0),
        rotation_xyzw=(0, 0, 1, 1),
        clock_offset_s=0.25,
    )
    points, info = read_lidar(recording, rig=rig)
    np.testing.assert_allclose(points, [[0, 2, 0], [-2, 1, 0], [0, 0, 0]], atol=1e-6)
    assert info["outside_pose_interval"] == 1
    assert info["timing"] == ["offset_ns"]
    assert (info["frame"], info["pose_child"], info["scanner"]) == ("odom", "sensor", "scanner")
    with pytest.raises(ValueError, match="clock"):
        read_lidar(recording, rig=rig.model_copy(update={"clock_offset_s": 12.0}))


def test_rectified_visibility_keeps_nearest_axial_return_without_filling_holes() -> None:
    view = CameraView(
        center=(2, 1, 0),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(4, 2.5, 1.5, 0.2),
        width=5,
        height=3,
    )
    xyz = np.array([[3, 1, 2], [4, 1, 4], [2, 1, -1], [1, 1, 1], [2, 1, 8]], dtype=np.float32)
    expected = np.zeros((3, 5), dtype=np.float32)
    expected[1, 2] = 8
    expected[1, 4] = 2
    np.testing.assert_array_equal(project_returns(view, xyz), expected)


def test_array_and_ply_are_in_metres(tmp_path: Path) -> None:
    xyz = np.array([[1, 2, 3], [4, 5, 6]], dtype=np.float32)
    np.save(tmp_path / "room.npy", xyz)
    path = tmp_path / "room.ply"
    path.write_text(
        "ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\n"
        "property float z\nend_header\n1 2 3\n4 5 6\n"
    )
    np.testing.assert_array_equal(read_lidar(tmp_path / "room.npy")[0], xyz)
    np.testing.assert_array_equal(read_lidar(path)[0], xyz)


def test_visibility_mask_removes_back_layer_without_filling_nearby_holes() -> None:
    raw = np.zeros((8, 8), np.float32)
    raw[3, 3:6] = [1, 1.01, 4]
    raw[3, 7] = 4
    expected = raw.copy()
    expected[3, 5] = 0
    masked = visible_returns(raw, 2, 0.02)
    np.testing.assert_array_equal(masked, expected)
    assert raw[3, 5] == 4
    assert np.all((masked == 0) | (masked == raw))
