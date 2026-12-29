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

import math
from pathlib import Path

import numpy as np
import pytest

from dimos.m20_sim2.video.record import load_clouds, path_event, write_cloud
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.Path import Path as NavPath
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


def test_clouds_written_by_the_recorder_read_back_whole(tmp_path: Path) -> None:
    path = tmp_path / "run.events.clouds"
    sent = {
        "local_map": PointCloud2.from_numpy(
            np.arange(12, dtype=np.float32).reshape(4, 3), frame_id="map", timestamp=1.5
        ),
        "ground_support": PointCloud2.from_numpy(
            np.zeros((0, 3), dtype=np.float32), frame_id="world", timestamp=2.0
        ),
    }
    with path.open("wb") as file:
        for wall, (kind, cloud) in enumerate(sent.items()):
            write_cloud(file, kind, cloud, float(wall))
        # A recording stopped mid-write leaves a torn record, which is dropped.
        file.write(b"\x10\x00\x00\x00{")
    got = load_clouds(path)
    assert [(r["kind"], r["frame"], r["ts"], r["wall"], r["n"]) for r in got] == [
        ("local_map", "map", 1.5, 0.0, 4),
        ("ground_support", "world", 2.0, 1.0, 0),
    ]
    for record, cloud in zip(got, sent.values(), strict=True):
        np.testing.assert_array_equal(record["points"], cloud.points_f32())


def test_a_plan_whose_poses_have_no_heading_is_logged_with_null_yaws() -> None:
    plan = NavPath(
        frame_id="world",
        poses=[
            PoseStamped(position=[1.0, 2.0, 0.5], orientation=[0.0, 0.0, 0.0, 0.0]),
            PoseStamped(position=[1.5, 2.0, 0.5], orientation=[0.0, 0.0, 0.7071068, 0.7071068]),
        ],
    )
    logged = path_event("global", plan)
    assert logged["xyz"] == [[1.0, 2.0, 0.5], [1.5, 2.0, 0.5]]
    assert logged["yaw"] == [None, pytest.approx(math.pi / 2)]
