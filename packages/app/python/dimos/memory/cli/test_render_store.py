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


"""`dimos mem render` on stores, which needs the viewer and colours meshes with mapping.

The tests use those two packages together, so the file belongs to the application.
"""

from pathlib import Path

import numpy as np
from pytest_mock import MockerFixture
import rerun as rr
from rerun.experimental import RrdReader
from typer.testing import CliRunner

from dimos.memory.cli.app import mem_app
from dimos.memory.cli.render import render_store
from dimos.memory.cli.test_render import _image, _info, _tf
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.shape_msgs.TriangleMesh import TriangleMesh
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.spec import NO_HEADING


def test_render_store_logs_no_heading_goal_with_valid_rotation(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    log = mocker.spy(rr, "log")
    goal = PoseStamped(position=(1.0, 2.0, 0.0), orientation=NO_HEADING)
    with MemoryStore() as store:
        store.stream("goal", PoseStamped).append(goal, ts=1.0)
        render_store(store, out=str(tmp_path / "goal.rrd"), no_gui=True)

    transforms = [call.args[1] for call in log.call_args_list if call.args[0] == "goal"]
    assert len(transforms) == 1
    transform = transforms[0]
    assert isinstance(transform, rr.Transform3D)
    assert transform.translation.as_arrow_array().to_pylist() == [[1.0, 2.0, 0.0]]
    assert transform.quaternion.as_arrow_array().to_pylist() == [[0.0, 0.0, 0.0, 1.0]]
    assert goal.orientation.to_tuple() == NO_HEADING


def _written(rrd: str) -> bool:
    return Path(rrd).is_file() and Path(rrd).stat().st_size > 0


def test_render_store_logs_pinhole_on_image_entity(tmp_path, capsys, uninstall) -> None:  # type: ignore[no-untyped-def]
    uninstall("dimos-visualization", "dimos.visualization.rerun.bridge")
    with MemoryStore() as store:
        store.stream("camera_info", CameraInfo).append(_info("camera_optical"), ts=90.0)
        images = store.stream("color_image", Image)
        images.append(_image("camera_optical"), ts=100.0)
        images.append(_image("camera_optical"), ts=100.5)
        store.stream("tf", TFMessage).append(_tf("camera_optical", 101.0), ts=101.0)
        out = render_store(store, out=str(tmp_path / "a.rrd"), no_gui=True)

    text = capsys.readouterr().out
    # Logged at the frame's first tf (+1.0 s from t0=100), not at the stale info ts (90).
    assert "color_image: pinhole from camera_info (frame 'camera_optical' at +1.00s)" in text
    assert not any(ln.strip().startswith("camera_info") for ln in text.splitlines())
    assert _written(out)


def test_render_store_pinhole_waits_for_its_own_frame(tmp_path, capsys) -> None:  # type: ignore[no-untyped-def]
    with MemoryStore() as store:
        store.stream("camera_info", CameraInfo).append(_info("camera_optical"), ts=100.0)
        store.stream("color_image", Image).append(_image("camera_optical"), ts=100.0)
        tf = store.stream("tf", TFMessage)
        tf.append(_tf("mid360_link", 101.0), ts=101.0)  # unrelated static edge first
        tf.append(_tf("base_link", 102.0), ts=102.0)
        tf.append(_tf("camera_optical", 103.0), ts=103.0)
        render_store(store, out=str(tmp_path / "b.rrd"), no_gui=True)
    assert "frame 'camera_optical' at +3.00s" in capsys.readouterr().out


def test_render_store_static_pinhole_without_tf(tmp_path, capsys) -> None:  # type: ignore[no-untyped-def]
    with MemoryStore() as store:
        store.stream("camera_info", CameraInfo).append(_info("camera_optical"), ts=100.0)
        store.stream("color_image", Image).append(_image("camera_optical"), ts=100.0)
        out = render_store(store, out=str(tmp_path / "c.rrd"), no_gui=True)
    assert "static: no tf" in capsys.readouterr().out
    assert _written(out)


def test_render_store_skips_pinhole_when_frame_never_in_tf(tmp_path, capsys) -> None:  # type: ignore[no-untyped-def]
    with MemoryStore() as store:
        store.stream("camera_info", CameraInfo).append(_info("camera_optical"), ts=100.0)
        store.stream("color_image", Image).append(_image("camera_optical"), ts=100.0)
        store.stream("tf", TFMessage).append(_tf("base_link", 101.0), ts=101.0)
        render_store(store, out=str(tmp_path / "d.rrd"), no_gui=True)
    assert "never appears in tf" in capsys.readouterr().out


def test_render_store_skips_pinhole_outside_window(tmp_path, capsys) -> None:  # type: ignore[no-untyped-def]
    with MemoryStore() as store:
        store.stream("camera_info", CameraInfo).append(_info("camera_optical"), ts=100.0)
        store.stream("color_image", Image).append(_image("camera_optical"), ts=100.0)
        store.stream("tf", TFMessage).append(_tf("camera_optical", 120.0), ts=120.0)
        render_store(store, out=str(tmp_path / "e.rrd"), no_gui=True, seconds=5.0)
    assert "first appears after the window" in capsys.readouterr().out


def _depth_frames(rrd: Path) -> dict[float, int]:
    """Timeline offset (s) -> pixel value of each depth frame in a finished .rrd."""
    frames: dict[float, int] = {}
    for chunk in RrdReader(rrd).stream():
        batch = chunk.to_record_batch()
        if "DepthImage:buffer" not in batch.schema.names:
            continue
        stamps = batch.column("time").to_numpy().astype(np.int64).tolist()
        for ns, buffer in zip(stamps, batch.column("DepthImage:buffer").to_pylist(), strict=True):
            frames[ns / 1e9] = int(np.frombuffer(bytes(buffer[0]), dtype=np.uint16)[0])
    return frames


def test_rerun_seconds_keeps_in_window_frames_stored_out_of_order(tmp_path: Path) -> None:
    source, out = tmp_path / "delayed.db", tmp_path / "clip.rrd"
    # Stored order is arrival order. Frames at +0.9921875 s, the +1.0 s endpoint and one
    # stamped before the first all arrive after +1.0078125 s, which is outside the window.
    arrivals = [0.0, 0.75, 1.0078125, 0.9921875, 1.0, -0.25, 1.25]
    with SqliteStore(path=str(source)) as store:
        depth = store.stream("depth", Image, codec=LcmCodec(Image))
        for i, offset in enumerate(arrivals):
            pixels = np.full((3, 4), 1000 + i, dtype=np.uint16)
            depth.append(Image.from_numpy(pixels, format=ImageFormat.DEPTH16), ts=100.0 + offset)

    result = CliRunner().invoke(
        mem_app, ["rerun", str(source), "--seconds", "1", "--no-gui", "--out", str(out)]
    )

    assert result.exit_code == 0, result.output
    assert _depth_frames(out) == {-0.25: 1005, 0.0: 1000, 0.75: 1001, 0.9921875: 1003, 1.0: 1004}


def test_render_store_nothing_renderable(tmp_path, capsys) -> None:  # type: ignore[no-untyped-def]
    with MemoryStore() as store:
        store.stream("raw", bytes).append(b"x", ts=1.0)
        render_store(store, out=str(tmp_path / "f.rrd"), no_gui=True)
    assert "nothing renderable" in capsys.readouterr().out


def test_render_store_attaches_entities_to_their_frame(tmp_path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    logged: list[tuple[str, object]] = []
    real_log = rr.log
    monkeypatch.setattr(
        rr, "log", lambda path, *a, **k: (logged.append((path, a[0])), real_log(path, *a, **k))
    )
    with MemoryStore() as store:
        lidar = store.stream("lidar", PointCloud2)
        for ts in (1.0, 2.0):
            lidar.append(
                PointCloud2.from_numpy(np.zeros((3, 3), np.float32), frame_id="utlidar_lidar"),
                ts=ts,
            )
        store.stream("tf", TFMessage).append(_tf("utlidar_lidar", 1.0), ts=1.0)
        render_store(store, out=str(tmp_path / "c.rrd"), no_gui=True)

    attaches = [a for p, a in logged if p == "lidar" and isinstance(a, rr.Transform3D)]
    assert len(attaches) == 1  # once per frame, not per message
    assert any(
        p.endswith("/world/utlidar_lidar") or p.endswith("utlidar_lidar")
        for p, _ in logged
        if p != "lidar"
    )


def test_render_store_themes_a_mesh_after_another_payload(tmp_path, mocker):
    log = mocker.spy(rr, "log")
    verts = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 1]], np.float32)
    with MemoryStore() as store:
        mixed = store.stream("mixed", object)
        mixed.append(PoseStamped(), ts=1.0)
        mixed.append(TriangleMesh(verts, np.array([[0, 1, 2]])), ts=2.0)
        render_store(store, out=str(tmp_path / "d.rrd"), no_gui=True)

    paths = [call.args[0] for call in log.call_args_list]
    assert paths.count("world/mesh/0_0_0") == 2  # geometry + turbo colours


def test_render_store_draws_meshes_without_mapping(tmp_path, mocker, capsys, uninstall):
    uninstall("dimos-mapping", "dimos.mapping.experimental.mesh")
    log = mocker.spy(rr, "log")
    verts = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 1]], np.float32)
    faces = np.array([[0, 1, 2]])
    with MemoryStore() as store:
        meshes = store.stream("mesh", TriangleMesh)
        meshes.append(TriangleMesh(verts, faces), ts=1.0)
        meshes.append(TriangleMesh(verts, faces, key=(1, 0, 0)), ts=2.0)
        out = render_store(store, out=str(tmp_path / "e.rrd"), no_gui=True)

    # One entity per chunk and no turbo colours. rerun_init() logs the root.
    paths = [call.args[0] for call in log.call_args_list]
    assert [path for path in paths if path != "/"] == ["world/mesh/0_0_0", "world/mesh/1_0_0"]
    assert capsys.readouterr().out.count("colours by height need dimos-mapping") == 1
    assert _written(out)
