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
import subprocess
from types import SimpleNamespace

import numpy as np
from pytest_mock import MockerFixture
import rerun as rr
from rerun.experimental import RrdReader
from typer.testing import CliRunner

from dimos.memory.cli.app import mem_app
from dimos.memory.cli.render import (
    _frame_first_seen,
    _open_viewer,
    _pair_camera_infos,
    render_store,
)
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.shape_msgs.TriangleMesh import TriangleMesh
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.spec import NO_HEADING


def test_open_viewer_detaches_from_terminal(mocker: MockerFixture) -> None:
    mocker.patch("dimos.memory.cli.render.find_executable", return_value="/venv/bin/rerun")
    launch = mocker.patch.object(subprocess, "Popen")

    _open_viewer("recording with spaces.rrd")

    launch.assert_called_once_with(
        ["/venv/bin/rerun", "recording with spaces.rrd"],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )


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


def _entry(name: str, data: object) -> tuple:  # type: ignore[type-arg]
    return (name, SimpleNamespace(), SimpleNamespace(data=data))


def _info(frame_id: str) -> CameraInfo:
    return CameraInfo.from_intrinsics(
        fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480, frame_id=frame_id
    )


def _image(frame_id: str) -> Image:
    return Image(data=np.zeros((4, 4, 3), dtype=np.uint8), frame_id=frame_id)


def test_pairs_by_frame_id() -> None:
    renderable = [
        _entry("camera_info", _info("camera_optical")),
        _entry("color_image", _image("camera_optical")),
        _entry("lidar", SimpleNamespace()),
    ]
    pinholes, paired = _pair_camera_infos(renderable)
    assert set(pinholes) == {"color_image"}
    info, frame = pinholes["color_image"]
    assert info.frame_id == "camera_optical"
    assert frame == "camera_optical"
    assert paired == {"camera_info"}


def test_falls_back_to_single_pair_on_frame_mismatch() -> None:
    renderable = [
        _entry("camera_info", _info("camera_optical")),
        _entry("color_image", _image("other_frame")),
    ]
    pinholes, paired = _pair_camera_infos(renderable)
    assert set(pinholes) == {"color_image"}
    _, frame = pinholes["color_image"]
    assert frame == "other_frame"
    assert paired == {"camera_info"}


def test_unmatched_info_stays_unpaired() -> None:
    renderable = [
        _entry("front_info", _info("front_optical")),
        _entry("rear_info", _info("rear_optical")),
        _entry("front_image", _image("front_optical")),
    ]
    pinholes, paired = _pair_camera_infos(renderable)
    assert set(pinholes) == {"front_image"}
    assert paired == {"front_info"}


def test_one_info_many_images_matches_all_same_frame() -> None:
    renderable = [
        _entry("camera_info", _info("camera_optical")),
        _entry("color_image", _image("camera_optical")),
        _entry("depth_image", _image("camera_optical")),
    ]
    pinholes, paired = _pair_camera_infos(renderable)
    assert set(pinholes) == {"color_image", "depth_image"}
    assert paired == {"camera_info"}


def test_no_infos() -> None:
    renderable = [_entry("color_image", _image("camera_optical"))]
    pinholes, paired = _pair_camera_infos(renderable)
    assert pinholes == {}
    assert paired == set()


def _tf(child: str, ts: float) -> TFMessage:
    return TFMessage(
        Transform(
            translation=Vector3(1.0, 0.0, 0.0),
            rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
            frame_id="world",
            child_frame_id=child,
            ts=ts,
        )
    )


def _written(rrd: str) -> bool:
    return Path(rrd).is_file() and Path(rrd).stat().st_size > 0


def test_render_store_logs_pinhole_on_image_entity(tmp_path, capsys) -> None:  # type: ignore[no-untyped-def]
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


def test_frame_first_seen_takes_first_ts_per_frame() -> None:
    with MemoryStore() as store:
        tf = store.stream("tf", TFMessage)
        tf.append(_tf("a", 5.0), ts=5.0)
        tf.append(_tf("b", 6.0), ts=6.0)
        tf.append(_tf("a", 7.0), ts=7.0)
        seen = _frame_first_seen([("tf", tf, tf.first())], {"a", "b"})
    assert seen == {"a": 5.0, "b": 6.0}


def test_render_store_attaches_entities_to_their_frame(tmp_path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    import rerun as rr

    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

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


def test_render_store_themes_meshes(tmp_path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    import rerun as rr

    from dimos.msgs.shape_msgs.TriangleMesh import TriangleMesh

    logged: list[tuple[str, object]] = []
    real_log = rr.log
    monkeypatch.setattr(
        rr, "log", lambda path, *a, **k: (logged.append((path, a[0])), real_log(path, *a, **k))
    )
    verts = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 1]], np.float32)
    with MemoryStore() as store:
        store.stream("mesh", TriangleMesh).append(
            TriangleMesh(verts, np.array([[0, 1, 2]])), ts=1.0
        )
        render_store(store, out=str(tmp_path / "d.rrd"), no_gui=True)

    paths = [p for p, _ in logged]
    assert "mesh" not in paths
    assert sum(p.startswith("world/mesh/") for p in paths) == 2  # geometry + turbo colours


def test_render_store_draws_meshes_without_mapping(tmp_path, monkeypatch, capsys, uninstall):
    uninstall("dimos-mapping", "dimos.mapping.experimental.mesh")
    logged: list[str] = []
    real_log = rr.log
    monkeypatch.setattr(
        rr, "log", lambda path, *a, **k: (logged.append(path), real_log(path, *a, **k))
    )
    verts = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 1]], np.float32)
    faces = np.array([[0, 1, 2]])
    with MemoryStore() as store:
        meshes = store.stream("mesh", TriangleMesh)
        meshes.append(TriangleMesh(verts, faces), ts=1.0)
        meshes.append(TriangleMesh(verts, faces, key=(1, 0, 0)), ts=2.0)
        out = render_store(store, out=str(tmp_path / "e.rrd"), no_gui=True)

    # One entity per chunk and no turbo colours. rerun_init() logs the root.
    assert [path for path in logged if path != "/"] == ["mesh/0_0_0", "mesh/1_0_0"]
    assert "colours by height need dimos-mapping" in capsys.readouterr().out
    assert _written(out)
