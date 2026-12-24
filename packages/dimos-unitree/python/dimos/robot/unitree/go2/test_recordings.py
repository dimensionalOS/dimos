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

"""Go2 recordings read with the replay tools of core."""

from itertools import islice
from pathlib import Path
import pickle

import pytest

from dimos.memory.replay_module import recorded_rerun_config
from dimos.robot.unitree.type.odometry import Odometry
from dimos.utils.testing.legacy_pickle import LegacyPickleStore


def test_recorded_rerun_config_from_run_dir(tmp_path: Path) -> None:
    pytest.importorskip(
        "dimos.registry.visualization", reason="dimos-visualization is not installed"
    )
    db = tmp_path / "20260910-135235-unitree-go2" / "memory.db"
    cfg = recorded_rerun_config(str(db))
    assert "world/robot_body" in cfg["static"]
    assert callable(cfg["blueprint"])  # the live layout, so replay looks like the live run


def test_old_recordings_load_classes_from_the_deleted_unitree_webrtc_path(tmp_path: Path) -> None:
    # Protocol 2 names classes as "module\nname" text, so the old path can be swapped in.
    odometry = Odometry(position=[1.0, 2.0, 3.0], orientation=[0.0, 0.0, 0.0, 1.0], ts=1.0)
    old = pickle.dumps((1.0, odometry), protocol=2).replace(
        b"dimos.robot.unitree.type.odometry", b"dimos.robot.unitree_webrtc.type.odometry"
    )
    assert b"unitree_webrtc" in old
    (tmp_path / "000.pickle").write_bytes(old)
    store = LegacyPickleStore[Odometry](tmp_path)

    assert store.load_one(0) == (1.0, odometry)
    assert list(store.iterate_ts()) == [(1.0, odometry)]
    assert list(islice(store.iterate_ts(loop=True), 2)) == [(1.0, odometry)] * 2
