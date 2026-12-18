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
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.unitree.go2.loop_closure.eval import _eval_recording

# TODO(PY311): drop; the mapping extra has no gtsam-extended wheels on py3.10 Linux.
pytest.importorskip("gtsam")


def test_eval_lidar_only_recording_has_zero_marker_spread(tmp_path: Path) -> None:
    recording = tmp_path / "lidar.db"
    points = np.random.default_rng(0).uniform(-1, 1, size=(500, 3)).astype(np.float32)
    with SqliteStore(path=recording) as store:
        store.stream("lidar", PointCloud2).append(
            PointCloud2.from_numpy(points), ts=1.0, pose=(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        )
    original = recording.read_bytes()

    elapsed, spread = _eval_recording(
        str(recording.with_suffix("")),
        marker_size=0.1,
        marker_max_speed=0.5,
        marker_max_rot_rate=50.0,
        marker_quality_window=0.1,
        marker_smoothing=7.5,
    )

    assert elapsed >= 0.0
    assert spread == 0.0
    assert recording.read_bytes() == original
