# Copyright 2026-2027 Dimensional Inc.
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

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from dimos.mapping.relocalization.utils import map_cloud_stream, stream_key
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.deeprobotics.m20.sim2.scenes import aic_premap
from dimos.robot.deeprobotics.m20.sim2.scenes.aic_locations import Location
from dimos.robot.deeprobotics.m20.sim2.scenes.aic_premap import (
    AIC_MAP_NAME,
    MappingConfig,
    map_scene,
    write_premap,
)

POINTS = np.array([[0.0, 0.0, 0.0], [1.0, 2.0, 3.0]], dtype=np.float32)
CHARGER = {"charger": Location(1.0, 2.0, 0.0, 90.0)}


class _GroundPlaneCaster:
    """A flat ground at z=0: every downward ray hits it at its origin's height, everything else misses."""

    def cast(self, origins: np.ndarray, directions: np.ndarray, exclude_body: str | None = None):
        distance = np.where(directions[:, 2] < 0, origins[:, 2] / -directions[:, 2], -1.0)
        return distance, np.zeros_like(directions)


def test_writing_a_premap_replaces_only_the_database_and_its_sidecars(tmp_path: Path) -> None:
    out = tmp_path / "loop.db"
    out.write_bytes(b"old map")
    (tmp_path / "loop.db-wal").write_bytes(b"old wal")
    (tmp_path / "loop.db.backup").write_bytes(b"backup")
    (tmp_path / "loop.db.old").write_bytes(b"old")
    write_premap(out, POINTS, CHARGER)
    assert (tmp_path / "loop.db.backup").read_bytes() == b"backup"
    assert (tmp_path / "loop.db.old").read_bytes() == b"old"
    assert not (tmp_path / "loop.db-wal").exists()
    assert not [path for path in tmp_path.iterdir() if "building" in path.name]
    with SqliteStore(path=out, read_only=True) as store:
        cloud = store.stream(stream_key(map_cloud_stream(AIC_MAP_NAME)), PointCloud2).first().data
        assert len(cloud.as_numpy()[0]) == len(POINTS)


def test_a_failed_premap_write_keeps_the_last_good_map(tmp_path: Path, monkeypatch) -> None:
    out = tmp_path / "loop.db"
    out.write_bytes(b"last good map")

    def fail(*_: object) -> None:
        raise RuntimeError("the write failed")

    monkeypatch.setattr(aic_premap, "named_pose", fail)
    with pytest.raises(RuntimeError):
        write_premap(out, POINTS, CHARGER)
    assert out.read_bytes() == b"last good map"


def test_a_premap_written_while_another_is_being_written_leaves_both_whole(
    tmp_path: Path, monkeypatch
) -> None:
    out = tmp_path / "loop.db"
    real_named_pose = aic_premap.named_pose
    nested: list[bool] = []

    def write_another_meanwhile(*args: object):
        if not nested:
            nested.append(True)
            write_premap(out, POINTS[:1], CHARGER)
        return real_named_pose(*args)

    monkeypatch.setattr(aic_premap, "named_pose", write_another_meanwhile)
    write_premap(out, POINTS, CHARGER)
    assert not [path for path in tmp_path.iterdir() if "building" in path.name]
    with SqliteStore(path=out, read_only=True) as store:
        cloud = store.stream(stream_key(map_cloud_stream(AIC_MAP_NAME)), PointCloud2).first().data
        assert len(cloud.as_numpy()[0]) == len(POINTS)


def test_the_premap_casts_over_the_airys_sight_straight_down_to_straight_up() -> None:
    # Each Airy lies on its side, its spin axis along the body's x, so its fan reaches from below to above the body.
    low, high = aic_premap.airy_elevation_deg()
    assert low == pytest.approx(-high)
    assert 89.0 < high < 90.0


def test_ray_subsample_casts_fewer_directions_but_still_finds_the_ground() -> None:
    viewpoints = np.array([[0.0, 0.0, 1.0]])
    full = map_scene(_GroundPlaneCaster(), viewpoints, MappingConfig(voxel_m=1.0))
    coarse = map_scene(
        _GroundPlaneCaster(), viewpoints, MappingConfig(voxel_m=1.0, ray_subsample=4)
    )
    # Every elevation but straight down misses a flat ground, so both still hit the one voxel under the viewpoint.
    assert len(full) >= 1
    assert len(coarse) >= 1
    assert len(coarse) <= len(full)


def test_a_process_pool_needs_a_scene_to_let_each_worker_load_its_own_caster() -> None:
    viewpoints = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 1.0]])
    with pytest.raises(ValueError, match="scene"):
        map_scene(_GroundPlaneCaster(), viewpoints, MappingConfig(), workers=2)
