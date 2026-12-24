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
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.survey.capture import inspect_walk


@pytest.mark.parametrize("bad", ["", "clock", "missing", "frame", "still"])
def test_capture_timing_and_frames(tmp_path: Path, bad: str) -> None:
    pytest.importorskip(
        "dimos.registry.mapping", reason="recording inspection requires dimos-mapping"
    )
    path = tmp_path / "walk.db"
    points = np.array([[0, 0, 0], [1, 2, 3]], dtype=np.float32)
    with SqliteStore(path=path) as s:
        for i in range(5):
            t = 100.0 + 0.1 * i
            raw = PointCloud2.from_numpy(points, frame_id="lio", timestamp=t)
            s.stream("lidar_raw", PointCloud2).append(raw, ts=t)
            if bad != "missing":
                s.stream("imu_raw", Imu).append(Imu(ts=t + 20 * (bad == "clock")), ts=t)
            pose = Pose(position=Vector3(0.0 if bad == "still" else i * 0.2, 0.0, 0.0))
            s.stream("odometry", Odometry).append(
                Odometry(ts=t, frame_id="odom", child_frame_id="lio", pose=pose), ts=t
            )
            if i % 2 == 0:
                cloud = PointCloud2.from_numpy(
                    points, frame_id="elsewhere" if bad == "frame" else "odom", timestamp=t
                )
                s.stream("global_map", PointCloud2).append(cloud, ts=t)
    if bad:
        with pytest.raises(
            ValueError,
            match={
                "missing": "Missing imu_raw",
                "clock": "No shared",
                "frame": "odometry frame",
                "still": "No horizontal",
            }[bad],
        ):
            inspect_walk(path)
    else:
        report = inspect_walk(path, max_gap_s=0.11)
        assert report.streams["global_map"].mean_hz == pytest.approx(5)
        assert report.horizontal_span_m == pytest.approx(0.8)
        assert report.overlap_s == pytest.approx(0.4)
        assert report.map_extent_m == (1, 2, 3)
        with pytest.raises(ValueError, match="gap"):
            inspect_walk(path, max_gap_s=0.09)


def test_remapped_lio_sensor_stream_is_distinct_from_body_odometry(tmp_path: Path) -> None:
    pytest.importorskip(
        "dimos.registry.mapping", reason="recording inspection requires dimos-mapping"
    )
    path = tmp_path / "walk.db"
    points = np.array([[0, 0, 0], [1, 2, 3]], dtype=np.float32)
    with SqliteStore(path=path) as store:
        for i in range(3):
            t = 100.0 + i / 10
            for name, frame in (("lidar_raw", "lio_imu"), ("global_map", "odom")):
                cloud = PointCloud2.from_numpy(points, frame_id=frame, timestamp=t)
                store.stream(name, PointCloud2).append(cloud, ts=t)
            store.stream("imu_raw", Imu).append(Imu(ts=t), ts=t)
            for name, frame, dx in (
                ("lio_sensor_odometry", "lio_imu", 0.2),
                ("odom", "base_link", 0.1),
            ):
                pose = Pose(position=Vector3(i * dx, 0.0, 0.0))
                msg = Odometry(ts=t, frame_id="odom", child_frame_id=frame, pose=pose)
                store.stream(name, Odometry).append(msg, ts=t)

    report = inspect_walk(path, odometry_stream="lio_sensor_odometry")
    assert report.horizontal_span_m == pytest.approx(0.4)
    assert report.streams["odometry"].source == "lio_sensor_odometry"
    assert report.streams["odometry"].count == 3
    assert report.map_end_lag_s == 0
