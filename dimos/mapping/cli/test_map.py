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

from collections.abc import Iterator
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from pytest_mock import MockerFixture
import rerun as rr
from rerun.experimental import RrdReader
import typer
from typer.testing import CliRunner

from dimos.mapping.cli.map import main
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.go2.loop_closure.premap import Premap
from dimos.perception.fiducial.test_helpers import (
    camera_info,
    synthetic_marker_image,
    world_T_optical,
)


@pytest.fixture
def map_app() -> Iterator[typer.Typer]:
    app = typer.Typer()
    app.command()(main)
    try:
        yield app
    finally:
        rr.rerun_shutdown()


@pytest.mark.parametrize("pgo_option", ["--pgo", "--full-pgo", "--export-cloud"])
def test_map_pgo_finishes_when_window_contains_no_lidar(
    tmp_path: Path, map_app: typer.Typer, mocker: MockerFixture, pgo_option: str
) -> None:
    source = tmp_path / "source.db"
    output = tmp_path / "map.rrd"
    with SqliteStore(path=str(source)) as store:
        cloud = PointCloud2.from_numpy(
            np.array([[1.0, 2.0, 3.0]]), frame_id="world", timestamp=100.0
        )
        for ts in (100.0, 101.0, 102.0):
            store.stream("lidar", PointCloud2).append(
                cloud, ts=ts, pose=Transform(translation=Vector3(ts, 0.0, 0.0))
            )
        # Keep the CLI's source store under this test's resource ownership.
        mocker.patch("dimos.memory.cli.dataset.open_store", return_value=store)

        result = CliRunner().invoke(
            map_app,
            [
                str(source),
                "--out",
                str(output),
                "--seek",
                "0.25",
                "--duration",
                "0.1",
                "--device",
                "CPU:0",
                "--block-count",
                "16",
                "--no-gui",
                pgo_option,
            ],
        )

    assert result.exit_code == 0, result.output
    assert f"wrote {output}" in result.output
    RrdReader(output).store()  # The empty recording must still be finalized.


@pytest.mark.parametrize(
    ("sensor", "entity"),
    [
        ("lidar", "/world/raw_map/pointcloud"),
        ("color_image", "/world/raw_map/markers/fill"),
    ],
)
def test_map_with_markers_from_one_sensor(
    tmp_path: Path, map_app: typer.Typer, mocker: MockerFixture, sensor: str, entity: str
) -> None:
    source, output = tmp_path / "recording.db", tmp_path / "map.rrd"
    with SqliteStore(path=source) as store:
        if sensor == "lidar":
            cloud = PointCloud2.from_numpy(
                np.array([[1.0, 2.0, 3.0]]), frame_id="world", timestamp=10.0
            )
            store.stream(sensor, PointCloud2).append(cloud, ts=10.0, pose=world_T_optical())
        else:
            store.stream(sensor, Image).append(
                synthetic_marker_image(), ts=10.0, pose=world_T_optical()
            )
    original = source.read_bytes()
    mocker.patch(
        "dimos.robot.unitree.go2.connection._camera_info_static", return_value=camera_info()
    )

    result = CliRunner().invoke(
        map_app,
        [
            str(source),
            "--out",
            str(output),
            "--markers",
            "--marker-max-speed",
            "0",
            "--marker-smoothing",
            "0",
            "--device",
            "CPU:0",
            "--block-count",
            "16",
            "--no-gui",
        ],
    )

    assert result.exit_code == 0, result.output
    assert entity in RrdReader(output).stream().collect().schema().entity_paths()
    assert source.read_bytes() == original


@pytest.mark.parametrize("frame", ["world", "sensor"])
def test_map_exports_identify_compatible_blueprints(
    tmp_path: Path,
    map_app: typer.Typer,
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
    frame: str,
) -> None:
    pytest.importorskip("gtsam")  # no Python 3.10 wheel on Linux
    monkeypatch.chdir(tmp_path)
    source = tmp_path / "source.db"
    with SqliteStore(path=source) as store:
        cloud = PointCloud2.from_numpy(
            np.random.default_rng(0).normal(size=(100, 3)).astype(np.float32),
            frame_id=frame,
            timestamp=100.0,
        )
        pose = Transform(
            translation=Vector3(10.0, 0.0, 0.0), frame_id="world", child_frame_id="sensor", ts=100.0
        )
        if frame == "sensor":
            store.stream("tf", TFMessage).append(TFMessage(pose), ts=100.0)
        store.stream("lidar", PointCloud2).append(
            cloud, ts=100.0, pose=pose if frame == "world" else None
        )
        mocker.patch("dimos.memory.cli.dataset.open_store", return_value=store)
        result = CliRunner().invoke(
            map_app,
            [
                str(source),
                "--export",
                "--export-cloud",
                "--device",
                "CPU:0",
                "--block-count",
                "16",
                "--no-gui",
            ],
        )

    assert result.exit_code == 0, result.output
    assert "run relocalize-mid360 --map-file source_map.db" in result.output
    assert "run unitree-go2 --map-file source.map.db" in result.output
    graph = Premap.load(tmp_path / "source.map.db")
    assert len(graph) == 1
    assert graph.poses[0, 0, 3] == pytest.approx(10.0)
    with SqliteStore(path=tmp_path / "source_map.db", read_only=True) as store:
        assert store.list_streams() == ["map_v1_cloud"]
        exported = store.stream("map_v1_cloud", PointCloud2).first().data
    expected_x = 10.0 if frame == "sensor" else 0.0
    for placed in (graph.cloud(), exported):
        assert placed.points_f32()[:, 0].mean() == pytest.approx(expected_x, abs=1.0)


@pytest.mark.parametrize("frame", ["world", "sensor"])
def test_map_pgo_requires_usable_poses(tmp_path: Path, map_app: typer.Typer, frame: str) -> None:
    pytest.importorskip("gtsam")
    source = tmp_path / "source.db"
    with SqliteStore(path=source) as store:
        cloud = PointCloud2.from_numpy(np.array([[1.0, 2.0, 3.0]]), frame_id=frame, timestamp=10.0)
        if frame == "sensor":
            pose = Transform(
                translation=Vector3(2.0, 0.0, 0.0), frame_id="world", child_frame_id=frame, ts=9.6
            )
            store.stream("tf", TFMessage).append(TFMessage(pose), ts=9.6)
        store.stream("lidar", PointCloud2).append(cloud, ts=10.0)

    result = CliRunner().invoke(
        map_app, [str(source), "--pgo", "--tf-tolerance", "0.1", "--no-gui"]
    )

    assert result.exit_code == 2
    if frame == "sensor":
        assert "TF" in result.output
        assert "pose-fill" not in result.output
    else:
        assert "pose-fill" in result.output


@pytest.mark.parametrize("pgo_tol", ["0", "0.3"])
def test_map_keeps_world_frame_clouds_recorded_without_poses(
    tmp_path: Path, map_app: typer.Typer, pgo_tol: str
) -> None:
    source, output = tmp_path / "recording.db", tmp_path / "map.rrd"
    # `--record` attaches no per-frame pose, yet its world-frame clouds are
    # already registered. Only a stored pose puts a frame on the path; a
    # placeholder pose keeps its frame out, as PGO leaves it out.
    scans = [
        (0.025, None),
        (1.025, None),
        (2.025, Transform(translation=Vector3(5.0, 0.0, 0.0))),
        (3.025, Transform()),
    ]
    with SqliteStore(path=source) as store:
        for ts, (x, pose) in enumerate(scans, start=10):
            cloud = PointCloud2.from_numpy(
                np.array([[x, 0.025, 0.025]]), frame_id="world", timestamp=float(ts)
            )
            store.stream("lidar", PointCloud2).append(cloud, ts=float(ts), pose=pose)

    result = CliRunner().invoke(
        map_app,
        [
            str(source),
            "--out",
            str(output),
            "--pgo-tol",
            pgo_tol,
            "--device",
            "CPU:0",
            "--block-count",
            "16",
            "--no-gui",
        ],
    )

    assert result.exit_code == 0, result.output

    def logged(entity: str, component: str) -> list[Any]:
        chunks = RrdReader(output).stream().filter(content=entity, components=component)
        return [row for chunk in chunks for row in chunk.to_record_batch()[component].to_pylist()]

    (points,) = logged("/world/raw_map/pointcloud", "Points3D:positions")
    np.testing.assert_allclose(
        sorted(points),
        [[0.025, 0.025, 0.025], [1.025, 0.025, 0.025], [2.025, 0.025, 0.025]],
        atol=1e-6,
    )
    (strips,) = logged("/world/raw_map/path", "LineStrips3D:strips")
    assert strips == [[[5.0, 0.0, 0.0]]]
