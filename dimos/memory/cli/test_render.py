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
import pytest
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
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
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


def _seek(source: Path, out: Path, start: str, *options: str, error: str = "") -> str:
    args = ["rerun", str(source), "--seek", start, *options, "--no-gui", "--out", str(out)]
    result = CliRunner().invoke(mem_app, args)
    assert result.exit_code == (2 if error else 0), result.output
    if error:
        assert error in result.output, result.output
    return result.output


def _times(out: Path, entity: str, component: str) -> list[float]:
    chunks = RrdReader(out).stream().filter(content=entity, components=component)
    return sorted(
        ns / 1e9
        for chunk in chunks
        for ns in chunk.to_record_batch()["time"].to_numpy().astype(np.int64)
    )


@pytest.mark.parametrize("origin", [0.0, 4.2, 100.0, 1_780_000_000.0])
def test_rerun_adjacent_seeks_partition_observations(
    memory_store: MemoryStore, tmp_path: Path, mocker: MockerFixture, origin: float
) -> None:
    poses = memory_store.stream("poses", PoseStamped)
    # Use x as an ID so both observations on the shared boundary are distinguishable.
    boundary = origin + 0.6
    timestamps = (
        origin,
        origin + 0.4,
        np.nextafter(boundary, -np.inf),
        boundary,
        boundary,
        np.nextafter(boundary, np.inf),
        origin + 0.8,
        origin + 0.9,
    )
    for i, ts in enumerate(timestamps):
        poses.append(PoseStamped(position=(i, 0.0, 0.0)), ts=ts)

    mocker.patch("dimos.visualization.rerun.init.rerun_init")
    mocker.patch.object(rr, "save")
    mocker.patch.object(rr, "rerun_shutdown")
    set_time = mocker.patch.object(rr, "set_time")
    log = mocker.patch.object(rr, "log")
    viewer = mocker.patch("dimos.memory.cli.render._open_viewer")

    def clip(seek: float, seconds: float | None) -> list[float]:
        log.reset_mock()
        set_time.reset_mock()
        render_store(
            memory_store, out=str(tmp_path / "clip.rrd"), seek=seek, seconds=seconds, no_gui=True
        )
        assert set_time.call_args_list[0].kwargs["duration"] == 0.0
        return [
            call.args[1].translation.as_arrow_array().to_pylist()[0][0]
            for call in log.call_args_list
        ]

    left, right = clip(0.4, 0.2), clip(0.6, 0.2)
    assert left + right == clip(0.4, 0.4) == [1, 2, 3, 4, 5]
    assert left == [1, 2]
    assert clip(0.0, None) == list(range(len(timestamps)))
    viewer.assert_not_called()


def test_rerun_seek_warns_once_per_video_cut_midstream(tmp_path: Path) -> None:
    source, out = tmp_path / "cameras.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        for name, start in (("front", 10.0), ("rear", 11.0), ("wrist", 12.0)):
            video = store.stream(name, CompressedVideo)
            for ts in (12.25, 12.5, start):  # earliest packet arrives last
                video.append(CompressedVideo(b"packet", ts=ts), ts=ts)

    output = _seek(source, out, "2", "--seconds", "1")
    warnings = [line for line in output.splitlines() if "keyframe" in line]
    assert len(warnings) == 2, output
    for name in ("front", "rear"):
        assert any(name in line and "--seek" in line and "--seconds" in line for line in warnings)
        assert _times(out, f"/{name}", "VideoStream:sample") == [0.25, 0.5]


def test_rerun_seek_uses_recording_publish_times(tmp_path: Path) -> None:
    writer = pytest.importorskip("mcap.writer").Writer
    source, out = tmp_path / "late.mcap", tmp_path / "depth.rrd"
    with source.open("wb") as file:
        recording = writer(file)
        recording.start(profile="dimos")
        clock = {"dimos.observation_time": "publish_time"}
        raw = recording.register_channel("raw", "", 0, metadata=clock)
        depth = recording.register_channel(
            "dimos/depth/sensor_msgs.Image", "lcm", 0, metadata=clock
        )
        # Even an unrenderable stream can set the origin, including a late arrival.
        recording.add_message(raw, 20 * 10**9, b"a", 12 * 10**9)
        recording.add_message(raw, 21 * 10**9, b"b", 10 * 10**9)
        for i, ts in enumerate([10.5, 13.0, 11.25, 12.0]):
            pixels = np.full((3, 4), 100 + i, dtype=np.uint16)
            image = Image.from_numpy(pixels, format=ImageFormat.DEPTH16, ts=ts)
            recording.add_message(depth, (22 + i) * 10**9, image.lcm_encode(), int(ts * 1e9))
        recording.finish()

    _seek(source, out, "1", "--seconds", "2")
    assert _depth_frames(out) == {0.25: 102, 1.0: 103}


def test_rerun_seek_keeps_epoch_tf_at_its_edge_time(tmp_path: Path) -> None:
    writer = pytest.importorskip("mcap.writer").Writer
    source, out = tmp_path / "epoch.mcap", tmp_path / "camera.rrd"
    start = 1_780_000_000
    # MCAP divides integer ns by 1e9. LCM decodes sec + nsec / 1e9, one float step later.
    bundle = TFMessage(_tf("eye", start + 0.25)[0], _tf("future", start + 1.0)[0])
    with source.open("wb") as file:
        recording = writer(file)
        recording.start(profile="dimos")
        clock = {"dimos.observation_time": "publish_time"}

        def add(name: str, message: CameraInfo | Image | TFMessage, ns: int) -> None:
            topic = f"dimos/{name}/{message.msg_name}"
            channel = recording.register_channel(topic, "lcm", 0, metadata=clock)
            recording.add_message(
                channel, (start + 1) * 10**9, message.lcm_encode(), start * 10**9 + ns
            )

        image = _image("eye")
        image.ts = start + 0.125
        add("info", _info("eye").with_ts(start), 0)
        add("camera", image, 125_000_000)
        add("tf", bundle, 250_000_000)
        recording.finish()

    _seek(source, out, "0", "--seconds", "1")
    assert _times(out, "/tf_links/eye", "Transform3D:translation") == [0.25]
    assert _times(out, "/camera", "Pinhole:parent_frame") == [0.25]
    assert not _times(out, "/tf_links/future", "Transform3D:translation")

    before = tmp_path / "before.rrd"
    _seek(source, before, "0", "--seconds", "0.25")
    assert not _times(before, "/tf_links/eye", "Transform3D:translation")
    assert not _times(before, "/camera", "Pinhole:parent_frame")


@pytest.mark.parametrize("prior", [False, True])
@pytest.mark.parametrize("other_camera", [False, True])
def test_rerun_seek_keeps_unpaired_calibration(
    tmp_path: Path, prior: bool, other_camera: bool
) -> None:
    source, out = tmp_path / "calibration.db", tmp_path / "calibration.rrd"
    with SqliteStore(path=source) as store:
        store.stream("origin", int).append(0, ts=10.0)
        info = store.stream("left_info", CameraInfo)
        if prior:
            info.append(_info("left"), ts=10.0)
        info.append(_info("left"), ts=12.5)
        store.stream("left", Image).append(_image("left"), ts=14.0)
        if other_camera:
            store.stream("right", Image).append(_image("right"), ts=12.25)

    _seek(source, out, "2", "--seconds", "1")
    assert _times(out, "/left_info", "Pinhole:image_from_camera") == [0.5]


@pytest.mark.parametrize(("first", "expected"), [(10.0, 0.0), (12.375, 0.375)])
def test_rerun_seek_keeps_shared_frame_calibration(
    tmp_path: Path, first: float, expected: float
) -> None:
    source = tmp_path / "aligned.db"
    with SqliteStore(path=source) as store:
        store.stream("origin", int).append(0, ts=10.0)
        store.stream("camera_info", CameraInfo).append(_info("eye"), ts=first)
        store.stream("depth_camera_info", CameraInfo).append(_info("eye"), ts=12.75)
        store.stream("tf", TFMessage).append(_tf("eye", 10.125), ts=10.125)
        pixels = np.full((3, 4), 424, dtype=np.uint16)
        image = Image.from_numpy(pixels, format=ImageFormat.DEPTH16, frame_id="eye", ts=12.25)
        store.stream("depth", Image, codec=LcmCodec(Image)).append(image, ts=12.25)

    for duration in ("0.5", "1"):
        out = tmp_path / f"{duration}.rrd"
        _seek(source, out, "2", "--seconds", duration)
        assert _depth_frames(out) == {0.25: 424}
        assert _times(out, "/depth", "Pinhole:parent_frame") == [expected]


@pytest.mark.parametrize("bundle_ts", [11.875, 12.0])
def test_rerun_seek_keeps_camera_context_without_backdating_tf(
    tmp_path: Path, bundle_ts: float
) -> None:
    source, out = tmp_path / "cameras.db", tmp_path / "cameras.rrd"
    with SqliteStore(path=source) as store:
        for name in ("front", "rear"):
            store.stream(f"{name}_info", CameraInfo).append(_info(name), ts=10.0)
            store.stream(name, Image).append(_image(name), ts=12.5)
        store.stream("tf_static", TFMessage).append(_tf("front", 11.0), ts=11.0)
        tf = store.stream("tf", TFMessage)
        for ts in (14.0, 13.0, 12.75):
            tf.append(_tf("rear", ts), ts=ts)
        # A late bundle can straddle the start and contain an edge past the end.
        bundle = TFMessage(_tf("base", bundle_ts)[0], _tf("rear", 15.0)[0], _tf("rear", 12.25)[0])
        tf.append(bundle, ts=bundle_ts)

    _seek(source, out, "2", "--seconds", "2")

    assert _times(out, "/front", "Pinhole:parent_frame") == [0.0]
    assert _times(out, "/tf_links/front", "Transform3D:translation") == [0.0]
    assert _times(out, "/tf_links/base", "Transform3D:translation") == [0.0]
    assert _times(out, "/rear", "Pinhole:parent_frame") == [0.25]
    assert _times(out, "/tf_links/rear", "Transform3D:translation") == [0.25, 0.75, 1.0]


@pytest.mark.parametrize(
    ("start", "seconds", "error"),
    [
        ("-1", "1", "finite and non-negative"),
        ("nan", "1", "finite and non-negative"),
        ("0", "0", "must be positive"),
        ("0", "inf", "finite and non-negative"),
        ("1", "1", "No renderable observations"),
    ],
)
def test_rerun_rejects_invalid_or_empty_windows(
    tmp_path: Path, start: str, seconds: str, error: str
) -> None:
    source, out = tmp_path / "recording.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        store.stream("tf", TFMessage).append(_tf("cam", 10.0), ts=10.0)
        store.stream("info", CameraInfo).append(_info("cam"), ts=10.0)
        store.stream("image", Image).append(_image("cam"), ts=12.0)

    _seek(source, out, start, "--seconds", seconds, error=error)
    assert not out.exists()


def test_rerun_protects_input_even_through_an_alias(tmp_path: Path) -> None:
    source, out = tmp_path / "recording.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        store.stream("image", Image).append(_image("cam"), ts=12.0)
    original = source.read_bytes()
    out.hardlink_to(source)
    _seek(source, out, "0", error="must differ from the source")
    assert source.read_bytes() == original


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
