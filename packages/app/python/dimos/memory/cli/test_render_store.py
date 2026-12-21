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


"""`dimos mem render` on stores, which needs the viewer and colours meshes with mapping.

The tests use those two packages together, so the file belongs to the application.
"""

from contextlib import closing
import errno
import gc
import os
from pathlib import Path
import resource
import sqlite3
import struct
import tempfile
from types import SimpleNamespace
from unicodedata import normalize

import numpy as np
import pytest
from pytest_mock import MockerFixture
import rerun as rr
from rerun.experimental import RrdReader
from typer.testing import CliRunner

from dimos.memory.blobstore.file import FileBlobStore
from dimos.memory.blobstore.memory import MemoryBlobStore
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.cli.app import mem_app
from dimos.memory.cli.render import RenderError, render_store
from dimos.memory.cli.test_render import _image, _info, _tf
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.store.mcap import McapStore
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.raw.sensor_msgs.Image import Image as WireImage
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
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


def _run_cli(source: Path, out: str | Path | None, *options: str, error: str = "") -> str:
    out_args = [] if out is None else ["--out", str(out)]
    result = CliRunner().invoke(mem_app, ["rerun", str(source), *options, "--no-gui", *out_args])
    assert result.exit_code == (2 if error else 0), result.output
    if error:
        assert error in result.output and "wrote " not in result.output, result.output
    return result.output


def _seek(source: Path, out: Path, start: str, *options: str, error: str = "") -> str:
    return _run_cli(source, out, "--seek", start, *options, error=error)


def _times(out: Path, entity: str, component: str) -> list[float]:
    chunks = RrdReader(out).stream().filter(content=entity, components=component)
    return sorted(
        ns / 1e9
        for chunk in chunks
        for ns in chunk.to_record_batch()["time"].to_numpy().astype(np.int64)
    )


def _depth_image(value: int) -> Image:
    return Image.from_numpy(np.full((3, 4), value, dtype=np.uint16), format=ImageFormat.DEPTH16)


def _pinholes(
    out: Path, entity: str
) -> list[tuple[list[list[str]], str | list[float], list[float], list[list[float]]]]:
    result: list[tuple[list[list[str]], str | list[float], list[float], list[list[float]]]] = []
    for chunk in RrdReader(out).stream().filter(content=entity):
        batch = chunk.to_record_batch()
        if "Pinhole:image_from_camera" not in batch.schema.names:
            continue
        stamps: str | list[float] = (
            "static"
            if "time" not in batch.schema.names
            else [ns / 1e9 for ns in batch["time"].to_numpy().astype(np.int64)]
        )
        result.append(
            (
                batch["Pinhole:parent_frame"].to_pylist(),
                stamps,
                batch["Pinhole:image_from_camera"].to_pylist()[0][0],
                batch["Pinhole:resolution"].to_pylist()[0],
            )
        )
    return result


def _encoded_blobs(out: Path, entity: str) -> list[tuple[float, bytes]]:
    blobs: list[tuple[float, bytes]] = []
    for chunk in RrdReader(out).stream().filter(content=entity, components="EncodedImage:blob"):
        batch = chunk.to_record_batch()
        stamps = batch["time"].to_numpy().astype(np.int64).tolist()
        for ns, raw in zip(stamps, batch["EncodedImage:blob"].to_pylist(), strict=True):
            blobs.append((ns / 1e9, bytes(raw[0])))
    return sorted(blobs)


def _write_mcap(
    path: Path,
    rows: list[tuple[str, CameraInfo | CompressedImage | Image | TFMessage, int]],
    *,
    indexed: bool = True,
    clock: dict[str, str] | None = None,
) -> None:
    writer = pytest.importorskip("mcap.writer")
    indexes = writer.IndexType.ALL if indexed else writer.IndexType.NONE
    with path.open("wb") as handle:
        recording = writer.Writer(handle, index_types=indexes)
        recording.start(profile="dimos")
        channels: dict[str, int] = {}
        for name, message, stamp_ns in rows:
            if name not in channels:
                channels[name] = recording.register_channel(
                    f"dimos/{name}/{message.msg_name}", "lcm", 0, metadata=clock or {}
                )
            recording.add_message(channels[name], stamp_ns, message.lcm_encode(), stamp_ns)
        recording.finish()


@pytest.mark.parametrize("origin_ns", [0, 4_200_000_000])
def test_rerun_adjacent_seeks_partition_publish_times(tmp_path: Path, origin_ns: int) -> None:
    writer = pytest.importorskip("mcap.writer").Writer
    source = tmp_path / "late.mcap"
    with source.open("wb") as file:
        recording = writer(file)
        recording.start(profile="dimos")
        clock = {"dimos.observation_time": "publish_time"}
        raw = recording.register_channel("raw", "", 0, metadata=clock)
        depth = recording.register_channel(
            "dimos/depth/sensor_msgs.Image", "lcm", 0, metadata=clock
        )
        # A late, unrenderable observation sets the origin. The shared boundary
        # arrives before both frames in the first clip.
        recording.add_message(raw, 20 * 10**9, b"a", origin_ns + 10**9)
        recording.add_message(raw, 21 * 10**9, b"b", origin_ns)
        for index, offset_ms in enumerate([300, 600, 500, 400, 700]):
            pixels = np.full((3, 4), offset_ms, dtype=np.uint16)
            image = Image.from_numpy(pixels, format=ImageFormat.DEPTH16)
            stamp = origin_ns + offset_ms * 10**6
            recording.add_message(depth, (22 + index) * 10**9, image.lcm_encode(), stamp)
        recording.finish()

    left, right = tmp_path / "left.rrd", tmp_path / "right.rrd"
    _seek(source, left, "0.4", "--seconds", "0.2")
    _seek(source, right, "0.6")
    assert _depth_frames(left) == {0.0: 400, 0.1: 500}
    assert _depth_frames(right) == {0.0: 600, 0.1: 700}


@pytest.mark.parametrize(
    ("origin_ns", "cut_ms", "indexed"),
    [
        (1_780_000_000_000_500_000, 100, True),
        # These starts round to the same float, but their 100 ms cuts do not.
        (1_780_000_000_005_859_375, 100, True),
        (1_780_000_000_005_859_400, 100, True),
        (1_780_000_000_005_859_375, 100, False),
    ],
)
def test_rerun_seek_keeps_first_frame_with_its_tf(
    tmp_path: Path, origin_ns: int, cut_ms: int, indexed: bool
) -> None:
    source, out = tmp_path / "camera.mcap", tmp_path / "clip.rrd"
    # Rounding epoch nanoseconds before division can move just the image before
    # the cut, leaving its transform on the other side at the header timestamp.
    cut_ns = origin_ns + cut_ms * 10**6
    stamp = cut_ns / 10**9
    pixels = np.full((3, 4), cut_ms, dtype=np.uint16)
    image = Image.from_numpy(pixels, format=ImageFormat.DEPTH16, frame_id="eye", ts=stamp)
    clock = {"dimos.observation_time": "publish_time"} if indexed else None
    _write_mcap(
        source,
        [
            ("info", _info("eye").with_ts(origin_ns / 10**9), origin_ns),
            ("tf", _tf("eye", stamp), cut_ns),
            ("depth", image, cut_ns),
        ],
        indexed=indexed,
        clock=clock,
    )

    before = tmp_path / "before.rrd"
    _seek(source, before, "0", "--seconds", str(cut_ms / 1000))
    _seek(source, out, str(cut_ms / 1000), "--seconds", "0.025")
    assert _depth_frames(before) == {}
    assert _times(before, "/tf_links/eye", "Transform3D:translation") == []
    assert _depth_frames(out) == {0.0: cut_ms}
    assert _times(out, "/tf_links/eye", "Transform3D:translation") == [0.0]
    assert _times(out, "/depth", "Pinhole:parent_frame") == [0.0]


@pytest.mark.parametrize(
    ("encoding", "damaged"),
    [
        ("cdr", b"damaged"),
        ("cdr", b""),
        ("jpeg", b"damaged"),
        ("compressed", b"damaged"),
        ("compressed", b""),
    ],
)
def test_rerun_seek_skips_a_damaged_first_image(
    tmp_path: Path, encoding: str, damaged: bytes
) -> None:
    writer = pytest.importorskip("mcap.writer").Writer
    source, out = tmp_path / "video.mcap", tmp_path / "clip.rrd"
    image = WireImage.lcm_decode(_image("eye").lcm_jpeg_encode())
    jpeg = image.data
    with source.open("wb") as file:
        recording = writer(file)
        recording.start(profile="ros2" if encoding == "cdr" else "dimos")
        topic = {
            "cdr": "rt/frontvideo",
            "jpeg": "dimos/color_image/sensor_msgs.Image",
            "compressed": "dimos/color_image/sensor_msgs.CompressedImage",
        }[encoding]
        mcap_encoding = "lcm" if encoding == "compressed" else encoding
        channel = recording.register_channel(topic, mcap_encoding, 0)
        for second, payload in [(10, jpeg), (11, damaged), (12, jpeg)]:
            # The CDR decoder returns None on a bad JPEG. Native decoders raise.
            if encoding == "cdr":
                header = struct.pack(
                    "<iII4sI8sI", second, 0, 4, b"eye\0", 5, b"jpeg\0", len(payload)
                )
                packet = b"\0\1\0\0" + header + payload
            elif encoding == "compressed":
                packet = CompressedImage(
                    data=payload, format="jpeg", frame_id="eye", ts=float(second)
                ).lcm_encode()
            else:
                image.data = payload
                image.data_length = len(payload)
                packet = image.lcm_encode()
            recording.add_message(channel, second * 10**9, packet, second * 10**9)
        recording.finish()

    _seek(source, out, "1", "--seconds", "2")
    assert _times(out, "/color_image", "EncodedImage:blob") == [1.0]
    if encoding == "compressed":
        assert _encoded_blobs(out, "/color_image") == [(1.0, jpeg)]
        if damaged:
            # A damaged JPEG-only clip rejects even with prior TF, preserving prior output;
            # with in-window TF, TF renders without logging the bad JPEG or a pinhole.
            prior_bytes = out.read_bytes()
            for tf_ts in (None, 10.5, 11.5):
                bad_src = tmp_path / f"bad_{tf_ts}.db"
                with SqliteStore(path=bad_src) as store:
                    store.stream("info", CameraInfo).append(_info("eye").with_ts(10.0), ts=10.0)
                    store.stream("color_image", CompressedImage).append(
                        CompressedImage(data=damaged, format="jpeg", frame_id="eye", ts=11.0),
                        ts=11.0,
                    )
                    if tf_ts is not None:
                        store.stream("tf", TFMessage).append(_tf("eye", tf_ts), ts=tf_ts)
                if tf_ts == 11.5:
                    tf_out = tmp_path / "bad_with_tf.rrd"
                    _seek(bad_src, tf_out, "1", "--seconds", "1")
                    assert _encoded_blobs(tf_out, "/color_image") == []
                    assert _pinholes(tf_out, "/color_image") == []
                    assert _times(tf_out, "/tf_links/eye", "Transform3D:translation") == [0.5]
                else:
                    _seek(bad_src, out, "1", "--seconds", "1", error="No renderable observations")
                    assert out.read_bytes() == prior_bytes


@pytest.mark.parametrize(
    ("damage", "noseek_times", "seek_times"),
    [
        ("corrupt", [0.0, 2.0], [1.0, 3.0]),
        ("missing_first", [-0.5, 0.0, 0.5], [1.0, 1.5, 2.0]),
    ],
)
def test_rerun_seek_recovers_eager_images_without_changing_the_reader(
    tmp_path: Path, damage: str, noseek_times: list[float], seek_times: list[float]
) -> None:
    source = tmp_path / "camera.db"
    stamps = (10.0, 11.0, 12.0, 13.0) if damage == "corrupt" else (10.0, 11.5, 11.0, 12.0)
    with SqliteStore(path=source) as store:
        images = store.stream("image", Image, eager_blobs=True)
        rows = [images.append(_image("eye"), ts=stamp) for stamp in stamps]
    with closing(sqlite3.connect(source)) as conn, conn:
        if damage == "corrupt":
            # A bad JPEG at the origin and another after discovery must both leave a gap.
            broken = WireImage.lcm_decode(_image("eye").lcm_jpeg_encode())
            broken.data = b"damaged"
            broken.data_length = len(broken.data)
            conn.execute(
                "UPDATE image_blob SET data = ? WHERE id IN (?, ?)",
                (broken.lcm_encode(), rows[0].id, rows[2].id),
            )
        else:
            conn.execute("DELETE FROM image_blob WHERE id = ?", (rows[0].id,))

    noseek_out, seek_out = tmp_path / "full.rrd", tmp_path / "clip.rrd"
    with SqliteStore(path=source, read_only=True) as store:
        render_store(store, out=str(noseek_out), no_gui=True)
        try:
            raise RuntimeError("unrelated caller error")
        except RuntimeError:
            render_store(store, out=str(seek_out), seek=0.0, no_gui=True)
        if damage == "corrupt":
            with pytest.raises(ValueError):
                store.stream("image").first()  # The caller's stream is still eager.
        else:
            assert store.stream("image").first().ts == 11.5
    assert _times(noseek_out, "/image", "EncodedImage:blob") == noseek_times
    assert _times(seek_out, "/image", "EncodedImage:blob") == seek_times


class _KeyErrorCodec:
    def encode(self, value: Image) -> bytes:
        return value.lcm_jpeg_encode()

    def decode(self, data: bytes) -> Image:
        raise KeyError("unexpected_codec_key")


@pytest.mark.filterwarnings("error::pytest.PytestUnraisableExceptionWarning")
def test_rerun_rejects_unreadable_image_blob_table_and_codec_key_error(tmp_path: Path) -> None:
    source, out = tmp_path / "broken.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        images = store.stream("image", Image, eager_blobs=True)
        images.append(_image("eye"), ts=10.0)
        images.append(_image("eye"), ts=11.0)
    with closing(sqlite3.connect(source)) as conn, conn:
        conn.execute("DROP TABLE image_blob")

    with (
        pytest.raises(sqlite3.OperationalError),
        SqliteStore(path=source, read_only=True) as store,
    ):
        render_store(store, out=str(out), seek=0.0, no_gui=True)
    gc.collect()
    assert not out.exists()

    with MemoryStore() as store:
        stream = store.stream("image", Image, blob_store=MemoryBlobStore(), codec=_KeyErrorCodec())
        stream.append(_image("eye"), ts=10.0)
        with pytest.raises(KeyError, match="unexpected_codec_key"):
            render_store(store, out=str(out), no_gui=True)
    assert not out.exists()


@pytest.mark.filterwarnings("error::pytest.PytestUnraisableExceptionWarning")
@pytest.mark.parametrize(
    ("kind", "external"),
    [("pose", False), ("pose", True), ("tf", False), ("tf", True)],
)
def test_rerun_seek_keeps_clock_when_first_eager_state_blob_is_missing(
    tmp_path: Path, kind: str, external: bool
) -> None:
    source = tmp_path / "state.db"
    config = {"blob_store": FileBlobStore(root=str(tmp_path / "blobs"))} if external else {}
    with SqliteStore(path=source) as store:
        if kind == "pose":
            stream = store.stream("pose", PoseStamped, eager_blobs=True, **config)
            first = stream.append(PoseStamped(position=(10.0, 0.0, 0.0), ts=10.0), ts=10.0)
            stream.append(PoseStamped(position=(14.0, 0.0, 0.0), ts=14.0), ts=14.0)
        else:
            stream = store.stream("tf", TFMessage, eager_blobs=True, **config)
            first = stream.append(_tf("eye", 10.0), ts=10.0)
            stream.append(_tf("eye", 14.0), ts=14.0)
        images = store.stream("image", Image, eager_blobs=True, **config)
        missing_image = images.append(_image("eye"), ts=12.0)
        images.append(_image("eye"), ts=13.0)

    if external:
        (tmp_path / "blobs" / kind / f"{first.id}.bin").unlink()
        (tmp_path / "blobs" / "image" / f"{missing_image.id}.bin").unlink()
    else:
        with closing(sqlite3.connect(source)) as conn, conn:
            conn.execute(f"DELETE FROM {kind}_blob WHERE id = ?", (first.id,))
            conn.execute("DELETE FROM image_blob WHERE id = ?", (missing_image.id,))

    cut0, cut2 = tmp_path / "cut0.rrd", tmp_path / "cut2.rrd"
    with SqliteStore(path=source, read_only=True) as store:
        try:
            render_store(store, out=str(cut0), seek=0.0, seconds=1.0, no_gui=True)
        except KeyError:
            if kind == "pose":
                # Retrying past the missing pose inside its handler must still recover images.
                render_store(store, out=str(cut2), seek=2.0, seconds=2.0, no_gui=True)
            else:
                with pytest.raises(KeyError):
                    render_store(store, out=str(cut2), seek=2.0, seconds=2.0, no_gui=True)
        else:
            pytest.fail(f"Expected KeyError for missing {kind} blob at origin")
    gc.collect()
    assert not cut0.exists()

    if kind == "pose":
        assert _times(cut2, "/image", "EncodedImage:blob") == [1.0]
        assert _times(cut2, "/pose", "Transform3D:translation") == []
    else:
        assert not cut2.exists()


@pytest.mark.filterwarnings("error::pytest.PytestUnraisableExceptionWarning")
@pytest.mark.parametrize("seek", [None, 0.0])
def test_rerun_late_state_error_closes_writer_and_preserves_output(
    tmp_path: Path, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch, seek: float | None
) -> None:
    source = tmp_path / "late.db"
    with SqliteStore(path=source) as store:
        images = store.stream("image", Image, eager_blobs=True)
        tf = store.stream("tf", TFMessage, eager_blobs=True)
        for stamp in (10.0, 11.0, 12.0):
            images.append(_image("eye"), ts=stamp)
            row = tf.append(_tf("eye", stamp), ts=stamp)
            if stamp == 11.0:
                second_id = row.id

    fresh, existing = tmp_path / "fresh.rrd", tmp_path / "existing.rrd"
    with SqliteStore(path=source, read_only=True) as store:
        render_store(store, out=str(existing), no_gui=True)
    seed_bytes = existing.read_bytes()
    assert _times(existing, "/image", "EncodedImage:blob") == [0.0, 1.0, 2.0]

    shutdown = mocker.spy(rr, "rerun_shutdown")
    seek_args = ["--seek", "0"] if seek is not None else []

    def assert_preserved() -> None:
        assert not fresh.exists()
        assert existing.read_bytes() == seed_bytes
        assert _times(existing, "/image", "EncodedImage:blob") == [0.0, 1.0, 2.0]
        assert not list(tmp_path.glob(".rerun-*.tmp.rrd"))

    with monkeypatch.context() as disabled_env:
        disabled_env.setenv("RERUN", "off")
        for target in (fresh, existing):
            shutdown.reset_mock()
            _run_cli(source, target, *seek_args, error="disabled")
            assert shutdown.call_count == 1
    assert_preserved()

    with monkeypatch.context() as empty_save:
        empty_save.setattr(rr, "save", lambda *args, **kwargs: None)
        for target in (fresh, existing):
            shutdown.reset_mock()
            with pytest.raises(RenderError), SqliteStore(path=source, read_only=True) as store:
                render_store(store, out=str(target), seek=seek, no_gui=True)
            assert shutdown.call_count == 1
    assert_preserved()

    saved_limit = resource.getrlimit(resource.RLIMIT_FSIZE)
    short_limit = len(seed_bytes) - 512
    assert short_limit > 0
    for target in (fresh, existing):
        shutdown.reset_mock()
        try:
            resource.setrlimit(resource.RLIMIT_FSIZE, (short_limit, saved_limit[1]))
            _run_cli(source, target, *seek_args, error="did not finish")
        finally:
            resource.setrlimit(resource.RLIMIT_FSIZE, saved_limit)
        assert shutdown.call_count == 1
    assert_preserved()

    with closing(sqlite3.connect(source)) as conn, conn:
        conn.execute("DELETE FROM tf_blob WHERE id = ?", (second_id,))

    for target in (fresh, existing):
        shutdown.reset_mock()
        with (
            pytest.raises(KeyError),
            SqliteStore(path=source, read_only=True) as store,
        ):
            render_store(store, out=str(target), seek=seek, no_gui=True)
        gc.collect()
        assert shutdown.call_count == 1
        # A subsequent log must not revive or write into a failed export.
        rr.set_time("time", duration=9.0)
        rr.log("after_error", rr.Transform3D(translation=[9.0, 0.0, 0.0]))
        rr.rerun_shutdown()
    assert_preserved()


@pytest.mark.filterwarnings("error::pytest.PytestUnraisableExceptionWarning")
@pytest.mark.parametrize(
    ("message", "seek"), [(PoseStamped(ts=11.0), None), (_tf("eye", 11.0), 0.0)]
)
def test_rerun_rejects_corrupt_pose_or_tf(
    tmp_path: Path, message: PoseStamped | TFMessage, seek: float | None
) -> None:
    source, out = tmp_path / "state.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        store.stream("origin", bytes).append(b"start", ts=10.0)
        store.stream("depth", Image, codec=LcmCodec(Image)).append(_depth_image(42), ts=10.5)
        stream = store.stream("state", type(message))
        if isinstance(message, TFMessage):
            stream.append(TFMessage(), ts=10.0)
        first = stream.append(message, ts=11.0)
        stream.append(message, ts=12.0)
    with closing(sqlite3.connect(source)) as conn, conn:
        conn.execute("UPDATE state_blob SET data = ? WHERE id = ?", (b"bad-lcm", first.id))

    # A bounded clip with no pinhole does not inspect unrelated future TF errors.
    _seek(source, out, "0", "--seconds", "1")
    assert _depth_frames(out) == {0.5: 42}
    saved = out.read_bytes()

    with (
        pytest.raises(ValueError, match="Decode"),
        SqliteStore(path=source, read_only=True) as store,
    ):
        render_store(store, out=str(out), seek=seek, no_gui=True)
    gc.collect()
    assert out.read_bytes() == saved


def test_rerun_seek_keeps_camera_context_without_backdating_tf(tmp_path: Path) -> None:
    source, out = tmp_path / "cameras.db", tmp_path / "cameras.rrd"
    with SqliteStore(path=source) as store:
        for name in ("front", "rear"):
            store.stream(f"{name}_info", CameraInfo).append(_info(name), ts=10.0)
            store.stream(name, Image).append(_image(name), ts=12.5)
        store.stream("front", Image).append(_image("front"), ts=12.0)
        store.stream("aligned_info", CameraInfo).append(_info("front"), ts=12.75)
        store.stream("tf_static", TFMessage).append(_tf("front", 1.0), ts=11.0)
        tf = store.stream("tf", TFMessage)
        for stamp in (14.0, 13.0, 12.75):
            tf.append(_tf("rear", stamp), ts=stamp)
        # One row crosses both cuts. A pose at the start supersedes its prior value.
        bundle = TFMessage(_tf("base", 11.0)[0], _tf("rear", 14.0)[0], _tf("rear", 12.25)[0])
        tf.append(bundle, ts=11.875)
        tf.append(_tf("base", 12.0), ts=12.0)

    _seek(source, out, "2", "--seconds", "2")

    assert _times(out, "/front", "EncodedImage:blob") == [0.0, 0.5]
    assert _times(out, "/front", "Transform3D:parent_frame") == [0.0]
    assert _times(out, "/front", "Pinhole:parent_frame") == [0.0]
    assert _times(out, "/tf_links/front", "Transform3D:translation") == [0.0]
    assert _times(out, "/tf_links/base", "Transform3D:translation") == [0.0]
    assert _times(out, "/rear", "Pinhole:parent_frame") == [0.25]
    assert _times(out, "/tf_links/rear", "Transform3D:translation") == [0.25, 0.75, 1.0]


def test_rerun_seek_only_pairs_matching_calibration_when_an_image_is_absent(tmp_path: Path) -> None:
    source, out = tmp_path / "calibration.db", tmp_path / "calibration.rrd"
    with SqliteStore(path=source) as store:
        info = store.stream("left_info", CameraInfo)
        info.append(_info("left"), ts=10.0)
        info.append(_info("left"), ts=12.5)
        store.stream("left", Image).append(_image("left"), ts=14.0)
        store.stream("right", Image).append(_image("right"), ts=12.25)

    _seek(source, out, "2", "--seconds", "1")
    assert _times(out, "/left_info", "Pinhole:image_from_camera") == [0.5]


@pytest.mark.parametrize(
    ("origin_ns", "cut_ms"),
    [
        (4_200_000_000, 400),
        (1_780_000_000_005_859_375, 100),  # epoch + 3/512
        (1_780_000_000_000_976_563, 100),  # rounds to epoch + 1/1024 in SQLite
    ],
)
def test_rerun_seek_keeps_static_intrinsics_without_tf(
    tmp_path: Path, origin_ns: int, cut_ms: int
) -> None:
    source, out = tmp_path / "camera.db", tmp_path / "clip.rrd"
    cut = (origin_ns + cut_ms * 10**6) / 10**9
    with SqliteStore(path=source) as store:
        store.stream("info", CameraInfo).append(_info("eye"), ts=origin_ns / 10**9)
        store.stream("image", Image).append(_image("eye"), ts=cut)

    before = tmp_path / "before.rrd"
    seek = str(cut_ms / 1000)
    _seek(source, before, "0", "--seconds", seek)
    _seek(source, out, seek)
    assert _times(before, "/image", "EncodedImage:blob") == []
    assert _times(out, "/image", "EncodedImage:blob") == [0.0]
    assert _pinholes(out, "/image") == [
        (
            [["tf#/eye"]],
            "static",
            [500.0, 0.0, 0.0, 0.0, 500.0, 0.0, 320.0, 240.0, 1.0],
            [[640.0, 480.0]],
        )
    ]


@pytest.mark.parametrize("ext", ["db", "mcap"])
@pytest.mark.parametrize("compressed", [False, True], ids=["image", "compressed"])
def test_rerun_seek_handles_empty_tf_calibration(
    tmp_path: Path, ext: str, compressed: bool
) -> None:
    def write_recording(
        path: Path, rows: list[tuple[str, CameraInfo | CompressedImage | Image | TFMessage, float]]
    ) -> None:
        if ext == "db":
            with SqliteStore(path=path) as store:
                for name, payload, ts in rows:
                    store.stream(name, type(payload)).append(payload, ts=ts)
            return
        _write_mcap(path, [(name, payload, int(ts * 10**9)) for name, payload, ts in rows])

    cam_info = CameraInfo.from_intrinsics(
        fx=131.0, fy=134.0, cx=5.5, cy=4.25, width=12, height=10, frame_id="eye"
    ).with_ts(10.0)
    expected_matrix = [131.0, 0.0, 0.0, 0.0, 134.0, 0.0, 5.5, 4.25, 1.0]
    expected_res = [[12.0, 10.0]]
    raw_image = Image.from_numpy(
        np.full((10, 12, 3), 71, dtype=np.uint8), format=ImageFormat.RGB, frame_id="eye", ts=12.0
    )
    frame: CompressedImage | Image = (
        CompressedImage.from_image(raw_image) if compressed else raw_image
    )

    def expect(out: Path, img: list[float], pin: str | list[float] | None) -> None:
        assert _times(out, "/image", "EncodedImage:blob") == img
        if isinstance(frame, CompressedImage):
            assert _encoded_blobs(out, "/image") == [(t, frame.data) for t in img]
        expected_pin = [] if pin is None else [([["tf#/eye"]], pin, expected_matrix, expected_res)]
        assert _pinholes(out, "/image") == expected_pin

    base_rows: list[tuple[str, CameraInfo | CompressedImage | Image | TFMessage, float]] = [
        ("info", cam_info, 10.0),
        ("image", frame, 12.0),
    ]
    empty_src = tmp_path / f"empty.{ext}"
    write_recording(empty_src, [("tf", TFMessage(), 8.0), *base_rows])

    plain_out, seek0_out = tmp_path / "plain.rrd", tmp_path / "s0.rrd"
    _run_cli(empty_src, plain_out)
    _seek(empty_src, seek0_out, "0")
    _run_cli(empty_src, None, "--seek", "4", "--seconds", "1")
    # Empty TF sets the seek origin at 8 s without anchoring plain mode or suppressing pinhole.
    expect(plain_out, [0.0], "static")
    expect(seek0_out, [4.0], [2.0])
    expect(empty_src.with_suffix(".rrd"), [0.0], "static")

    # A later real transform still suppresses static fallback; a real origin anchors plain mode.
    later_src, real_src = tmp_path / f"later.{ext}", tmp_path / f"origin.{ext}"
    write_recording(
        later_src, [("tf", TFMessage(), 8.0), *base_rows, ("tf", _tf("eye", 15.0), 15.0)]
    )
    write_recording(real_src, [("tf", _tf("eye", 8.0), 8.0), *base_rows])
    later_cut, real_plain, real_cut = tmp_path / "lc.rrd", tmp_path / "rp.rrd", tmp_path / "rc.rrd"
    _seek(later_src, later_cut, "4", "--seconds", "1")
    _run_cli(real_src, real_plain)
    _seek(real_src, real_cut, "4", "--seconds", "1")
    expect(later_cut, [0.0], None)
    expect(real_plain, [4.0], [0.0])
    expect(real_cut, [0.0], [0.0])


def test_rerun_seek_warns_once_per_video_cut_midstream(tmp_path: Path) -> None:
    source, out = tmp_path / "cameras.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        for name, start in (("front", 10.0), ("rear", 11.0), ("wrist", 12.0)):
            video = store.stream(name, CompressedVideo)
            video.append(CompressedVideo(b"packet", format="unsupported", ts=12.0), ts=12.0)
            for ts in (12.25, 12.5, start):  # earliest packet arrives last
                video.append(CompressedVideo(b"packet", ts=ts), ts=ts)

    output = _seek(source, out, "2", "--seconds", "1")
    warnings = [line for line in output.splitlines() if "keyframe" in line]
    assert len(warnings) == 2, output
    for name in ("front", "rear"):
        assert any(name in line and "--seek" in line and "--seconds" in line for line in warnings)
        assert _times(out, f"/{name}", "VideoStream:sample") == [0.25, 0.5]


@pytest.mark.parametrize(
    ("start", "seconds", "error"),
    [
        ("-1", "1", "finite and non-negative"),
        ("nan", "1", "finite and non-negative"),
        ("0", "0", "must be positive"),
        ("0", "inf", "finite and non-negative"),
    ],
)
def test_rerun_validates_times_before_opening_source(
    tmp_path: Path, start: str, seconds: str, error: str
) -> None:
    out = tmp_path / "clip.rrd"
    _seek(tmp_path / "missing.db", out, start, "--seconds", seconds, error=error)
    assert not out.exists()


@pytest.mark.filterwarnings("error::pytest.PytestUnraisableExceptionWarning")
def test_rerun_rejects_window_with_only_prior_context(tmp_path: Path) -> None:
    source, out = tmp_path / "recording.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        store.stream("tf", TFMessage).append(_tf("cam", 10.0), ts=10.0)
        store.stream("z_info", CameraInfo).append(_info("cam"), ts=10.0)
        store.stream("image", Image).append(_image("cam"), ts=12.0)

    _seek(source, out, "1", "--seconds", "1", error="No renderable observations")
    gc.collect()  # A traceback must not keep the last stream's cursor past store close.
    assert not out.exists()


def test_rerun_protects_input_even_through_an_alias(tmp_path: Path) -> None:
    source, blobs, file_root = (
        tmp_path / "recording.db",
        tmp_path / "payloads.db",
        tmp_path / "blobs",
    )
    with (
        SqliteBlobStore(path=str(blobs)) as blob_store,
        FileBlobStore(root=str(file_root)) as file_store,
        SqliteStore(path=source) as store,
    ):
        store.stream("depth", Image, codec=LcmCodec(Image), blob_store=blob_store).append(
            _depth_image(40), ts=12.0
        )
        file_row = store.stream(
            "file_depth", Image, codec=LcmCodec(Image), blob_store=file_store
        ).append(_depth_image(80), ts=13.0)
    blob_file = file_root / "file_depth" / f"{file_row.id}.bin"
    original = (source.read_bytes(), blobs.read_bytes(), blob_file.read_bytes())

    db_link, blobs_link = tmp_path / "db_alias.rrd", tmp_path / "blobs_alias.rrd"
    db_link.hardlink_to(source)
    blobs_link.hardlink_to(blobs)
    file_dir_link = tmp_path / "blobs_dir_alias"
    file_dir_link.symlink_to(file_root)
    file_sym, file_hard, file_sym_hard = (
        tmp_path / "file_sym.rrd",
        tmp_path / "file_hard.rrd",
        tmp_path / "file_sym_hard.rrd",
    )
    file_sym.symlink_to(blob_file)
    file_hard.hardlink_to(blob_file)
    file_sym_hard.symlink_to(file_hard)

    for target in (
        db_link,
        blobs,
        blobs_link,
        blob_file,
        file_dir_link / "file_depth" / f"{file_row.id}.bin",
        file_sym,
        file_hard,
        file_sym_hard,
    ):
        _seek(source, target, "0", error="must differ from the source")
    _run_cli(source, blob_file, error="must differ from the source")
    assert (source.read_bytes(), blobs.read_bytes(), blob_file.read_bytes()) == original

    out_dir = tmp_path / "out"
    out_dir.mkdir()
    out_link = tmp_path / "recording.rrd"
    out_link.symlink_to(out_dir, target_is_directory=True)
    clip = out_link / "clip.rrd"
    _seek(source, clip, "0")
    assert _depth_frames(clip) == {0.0: 40, 1.0: 80}
    _seek(source, clip, "1")
    assert _depth_frames(clip) == {0.0: 80}
    assert out_link.is_symlink() and list(out_dir.iterdir()) == [out_dir / "clip.rrd"]

    external_dir = tmp_path / "external"
    external_dir.mkdir()
    external_payload = external_dir / "frame.bin"
    external_payload.write_bytes(original[2])
    external_link = tmp_path / "external_link"
    external_link.symlink_to(external_dir)
    blob_file.unlink()
    blob_file.symlink_to(Path("../..") / external_link.name / external_payload.name)

    for target in (external_payload, external_link / external_payload.name):
        _seek(source, target, "0", error="must differ from the source")
        _run_cli(source, target, error="must differ from the source")
    # Explicit or derived directory targets (including links) fail without losing access.
    _run_cli(source, None, "--seek", "0", error="directory")
    _run_cli(source, out_dir, error="directory")
    _run_cli(source, external_link, error="directory")

    # Invalid parent traversal and directory-only spellings never overwrite source or prior clips.
    clip_bytes = clip.read_bytes()
    blocked_dir = tmp_path / ("b" * 190)
    blocked_dir.mkdir()
    loop_dir = tmp_path / "self_loop"
    loop_dir.symlink_to(".", target_is_directory=True)
    file_sym_parent = out_dir / "file_parent_link"
    file_sym_parent.symlink_to(source)
    bad_targets = [
        f"{source}/../{source.name}",
        f"{source}/child.rrd",
        f"{out_dir / 'clip.rrd'}/../{out_dir.name}/../{source.name}",
        str(tmp_path / Path(*(["self_loop"] * 45)) / source.name),
        str(tmp_path / Path(*([blocked_dir.name, ".."] * 5)) / source.name),
        f"{file_sym_parent}/../clip.rrd",
        f"{clip}/",
        f"{clip}/.",
        f"{clip}/./.",
        f"{clip}/..",
    ]
    blocked_dir.chmod(0o600)
    try:
        bad_targets.append(f"{blocked_dir}/../{source.name}")
        for opts in ([], ["--seek", "0"]):
            for raw_target in bad_targets:
                res = CliRunner().invoke(
                    mem_app, ["rerun", str(source), *opts, "--no-gui", "--out", raw_target]
                )
                assert res.exit_code != 0 and "wrote " not in res.output, (raw_target, res.output)
    finally:
        blocked_dir.chmod(0o700)
    assert not list(tmp_path.rglob(".rerun-*.tmp.rrd"))
    assert clip.read_bytes() == clip_bytes and _depth_frames(clip) == {0.0: 80}
    assert source.read_bytes() == original[0] and external_payload.read_bytes() == original[2]
    assert out_link.is_symlink() and external_link.is_symlink()
    retry_safe = tmp_path / "retry_safe.rrd"
    _seek(source, retry_safe, "1")
    assert _depth_frames(retry_safe) == {0.0: 80}


def _fs_aliases(directory: Path, first: str, second: str) -> bool:
    probe_dir = directory / ".fs_probe"
    probe_dir.mkdir(exist_ok=True)
    sample = probe_dir / first
    sample.write_bytes(b"")
    try:
        return os.path.samestat(os.lstat(sample), os.lstat(probe_dir / second))
    except OSError:
        return False
    finally:
        sample.unlink(missing_ok=True)
        probe_dir.rmdir()


@pytest.mark.parametrize(
    ("variant", "implicit", "options"),
    [
        ("exact", False, []),
        ("exact", True, ["--seek", "1", "--seconds", "1"]),
        ("slot_dotdot", True, []),
        ("stream_gone", False, []),
        ("stream_link", False, ["--seek", "1", "--seconds", "1"]),
        ("stream_target", True, []),
        ("case", True, []),
        ("unicode", True, ["--seek", "1", "--seconds", "1"]),
        ("long_unicode", True, ["--seek", "1", "--seconds", "1"]),
        ("probe_error", True, ["--seek", "1", "--seconds", "1"]),
        ("readlink_error", True, []),
        ("readlink_error", False, ["--seek", "1", "--seconds", "1"]),
        ("unrelated_missing_ancestor", True, []),
    ],
)
def test_rerun_preserves_missing_file_slot_and_directories(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    variant: str,
    implicit: bool,
    options: list[str],
) -> None:
    stem = normalize("NFD", "café") if variant == "unicode" else "capture"
    source, target, file_root = (
        tmp_path / f"{stem}.db",
        tmp_path / f"{stem}.rrd",
        tmp_path / "frames",
    )
    stream_case = variant.startswith("stream_")
    with FileBlobStore(root=str(file_root)) as blobs, SqliteStore(path=source) as store:
        stream = store.stream("depth", Image, codec=LcmCodec(Image), blob_store=blobs)
        first = stream.append(_depth_image(42), ts=20.0)
        if stream_case:
            store.stream("ok", Image, codec=LcmCodec(Image)).append(_depth_image(73), ts=21.0)
            second_slot = None
        else:
            second = stream.append(_depth_image(73), ts=21.0)
            second_slot = file_root / "depth" / f"{second.id}.bin"

    stream_dir = file_root / "depth"
    first_slot = stream_dir / f"{first.id}.bin"
    expect_refuse = True
    expect_os_error = variant in ("probe_error", "readlink_error")
    cli_source = source
    deep_distinct: Path | None = None
    if stream_case:
        stream_dir.rename(tmp_path / "moved")
        if variant == "stream_target":
            stream_dir.symlink_to("../capture.rrd", target_is_directory=True)
        else:
            target = stream_dir
            if variant == "stream_link":
                stream_dir.symlink_to("../lost", target_is_directory=True)
    elif variant == "long_unicode":
        first_slot.unlink()
        nfc, nfd = normalize("NFC", "café.rrd"), normalize("NFD", "café.rrd")
        parent = tmp_path / "deep"
        if os.pathconf(tmp_path, "PC_PATH_MAX") == 1024:
            with tempfile.TemporaryDirectory(dir=tmp_path, prefix=".rerun-probe-") as stage:
                added = len(os.fsencode(stage)) - len(os.fsencode(tmp_path))
            goal = 1023 - added - len(os.fsencode("/" + nfc))
            parent = tmp_path
            while goal - len(os.fsencode(parent)) > 100:
                parent = parent / ("p" * 75)
            parent = parent / ("x" * max(1, goal - len(os.fsencode(parent)) - 1))
        parent.mkdir(parents=True)
        short = tmp_path / "short"
        short.symlink_to(parent, target_is_directory=True)
        cli_source = short / normalize("NFC", "café.db")
        cli_source.symlink_to(source)
        target = cli_source.with_suffix(".rrd")
        deep_distinct = short / "distinct.rrd"
        first_slot.symlink_to(f"../../short/{nfd}")
        expect_refuse = _fs_aliases(tmp_path, nfc, nfd)
    elif variant == "readlink_error":
        first_slot.rename(target)
        first_slot.symlink_to("../../capture.rrd")
        (stream_dir / "0.bin").symlink_to("old-absent")
    else:
        first_slot.unlink()
        link_targets = {
            "exact": "../../capture.rrd",
            "slot_dotdot": "../../capture.rrd/../sibling",
            "case": "../../Capture.rrd",
            "probe_error": "../../Capture.rrd",
            "unicode": "../../" + normalize("NFC", "café.rrd"),
            "unrelated_missing_ancestor": "../../missing_dir/../capture.rrd",
        }
        first_slot.symlink_to(link_targets[variant])
        if variant == "case":
            expect_refuse = _fs_aliases(tmp_path, "capture.probe", "Capture.probe")
        elif variant == "unicode":
            expect_refuse = _fs_aliases(
                tmp_path, normalize("NFD", "café.probe"), normalize("NFC", "café.probe")
            )
        elif variant == "unrelated_missing_ancestor":
            expect_refuse = False

    original_db = source.read_bytes()
    original_second = second_slot.read_bytes() if second_slot is not None else None
    original_target = target.read_bytes() if variant == "readlink_error" else None
    was_link = target.is_symlink()

    unrelated = tmp_path / "elsewhere.rrd"
    _run_cli(cli_source, unrelated, *options)
    expected_safe = {0.0: 42, 1.0: 73} if variant == "readlink_error" else {0.0: 73}
    assert _depth_frames(unrelated) == ({0.0: 73} if options else expected_safe)

    out = None if implicit else target
    out_args = [] if out is None else ["--out", str(out)]
    if expect_os_error:
        if variant == "probe_error":
            with monkeypatch.context() as fault:
                fault.setattr(
                    tempfile,
                    "TemporaryDirectory",
                    lambda *a, **kw: (_ for _ in ()).throw(PermissionError(errno.EACCES, "denied")),
                )
                res = CliRunner().invoke(
                    mem_app, ["rerun", str(cli_source), *options, "--no-gui", *out_args]
                )
            assert res.exit_code == 1 and "wrote " not in res.output and not target.exists()
        else:
            _run_cli(cli_source, out, *options, error="must differ from the source")
            assert target.read_bytes() == original_target
            real_readlink = os.readlink
            stream_dir_real = stream_dir.resolve()
            fault_names = {"0.bin", first_slot.name}
            fault_slots = {stream_dir_real / name for name in fault_names}
            for err in (errno.EIO, errno.ENOENT, errno.ENOTDIR):
                fired = False

                def fail_readlink(
                    p: str | os.PathLike[str],
                    *,
                    dir_fd: int | None = None,
                    _err: int = err,
                ) -> str:
                    nonlocal fired
                    if not fired and (Path(p) in fault_slots or str(p) in fault_names):
                        fired = True
                        raise OSError(_err, os.strerror(_err))
                    return real_readlink(p, dir_fd=dir_fd)

                with monkeypatch.context() as fault:
                    fault.setattr(os, "readlink", fail_readlink)
                    res = CliRunner().invoke(
                        mem_app, ["rerun", str(cli_source), *options, "--no-gui", *out_args]
                    )
                    assert fired and res.exit_code == 1 and "wrote " not in res.output
                    assert isinstance(res.exception, OSError) and res.exception.errno == err
                    assert target.read_bytes() == original_target
                    fired = False
                    with (
                        pytest.raises(OSError) as exc_info,
                        SqliteStore(path=source, read_only=True) as store,
                    ):
                        render_store(
                            store,
                            out=None if implicit else str(target),
                            seek=1.0 if options else None,
                            seconds=1.0 if options else None,
                            no_gui=True,
                        )
                    assert fired and exc_info.value.errno == err
                    assert target.read_bytes() == original_target
            _run_cli(cli_source, out, *options, error="must differ from the source")
            assert target.read_bytes() == original_target
    elif expect_refuse:
        _run_cli(cli_source, out, *options, error="must differ from the source")
        assert target.is_symlink() == was_link and not target.exists()
    else:
        _run_cli(cli_source, out, *options)
        assert _depth_frames(target) == {0.0: 73}
    if deep_distinct is not None:
        _run_cli(cli_source, deep_distinct, *options)
        assert _depth_frames(deep_distinct) == {0.0: 73}

    assert not list(tmp_path.rglob(".rerun-*.tmp.rrd")) and source.read_bytes() == original_db
    if second_slot is not None:
        assert second_slot.read_bytes() == original_second
    with SqliteStore(path=source, read_only=True) as store:
        rows = list(store.stream("depth"))
        if variant == "readlink_error":
            assert [int(row.data.data[0, 0]) for row in rows] == [42, 73]
        else:
            with pytest.raises(KeyError):
                _ = rows[0].data
            if second_slot is not None:
                assert int(rows[1].data.data[0, 0]) == 73
    retry = tmp_path / "retry.rrd"
    _run_cli(source, retry)
    assert _depth_frames(retry) == expected_safe


def test_rerun_ignores_empty_tf_when_anchoring_or_replacing_clip(tmp_path: Path) -> None:
    seed_db, empty_db, later_db, clip = (
        tmp_path / "seed.db",
        tmp_path / "empty_tf.db",
        tmp_path / "later.db",
        tmp_path / "clip.rrd",
    )
    with SqliteStore(path=seed_db) as store:
        store.stream("depth", Image, codec=LcmCodec(Image)).append(_depth_image(101), ts=10.0)
    with SqliteStore(path=empty_db) as store:
        store.stream("tf", TFMessage).append(TFMessage(), ts=1.0)
    with SqliteStore(path=later_db) as store:
        store.stream("tf", TFMessage).append(TFMessage(), ts=1.0)
        store.stream("depth", Image, codec=LcmCodec(Image)).append(_depth_image(42), ts=5.0)

    def reset_seed() -> bytes:
        _run_cli(seed_db, clip)
        assert _depth_frames(clip) == {0.0: 101}
        return clip.read_bytes()

    for options in ([], ["--seconds", "1"]):
        seed_bytes = reset_seed()
        assert (
            "wrote " not in _run_cli(empty_db, clip, *options) and clip.read_bytes() == seed_bytes
        )
        reset_seed()
        assert "wrote " in _run_cli(later_db, clip, *options) and _depth_frames(clip) == {0.0: 42}

    seed_bytes = reset_seed()
    for source in (empty_db, later_db):
        _seek(source, clip, "0", "--seconds", "1", error="No renderable observations")
        assert clip.read_bytes() == seed_bytes
    _seek(later_db, clip, "4", "--seconds", "1")
    assert _depth_frames(clip) == {0.0: 42}


def test_rerun_stages_in_resolved_parent_for_linked_parent_dotdot(tmp_path: Path) -> None:
    real_dir = tmp_path / "real"
    (real_dir / "child").mkdir(parents=True)
    ro_dir = tmp_path / "ro"
    ro_dir.mkdir()
    link = ro_dir / "link"
    link.symlink_to(real_dir / "child", target_is_directory=True)

    source = real_dir / "capture.db"
    with SqliteStore(path=source) as store:
        stream = store.stream("depth", Image, codec=LcmCodec(Image))
        stream.append(_depth_image(42), ts=20.0)
        stream.append(_depth_image(73), ts=21.0)

    dest = link / ".." / "capture.rrd"
    ro_dir.chmod(0o555)
    try:
        for implicit in (False, True):
            for options, expected in (
                ([], {0.0: 42, 1.0: 73}),
                (["--seek", "1", "--seconds", "1"], {0.0: 73}),
            ):
                input_path = link / ".." / source.name if implicit else source
                _run_cli(input_path, None if implicit else dest, *options)
                assert _depth_frames(real_dir / "capture.rrd") == expected
                assert not list(tmp_path.rglob(".rerun-*.tmp.rrd"))
        _run_cli(source, f"{real_dir}/./capture.rrd", "--seek", "1", "--seconds", "1")
        assert _depth_frames(real_dir / "capture.rrd") == {0.0: 73}
    finally:
        ro_dir.chmod(0o755)
    assert link.is_symlink() and not (ro_dir / "capture.rrd").exists()


def test_rerun_uses_reader_identities_for_memory_and_chdir(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    mem_out = tmp_path / "mem.rrd"
    with SqliteStore(path=":memory:") as mem_store:
        stream = mem_store.stream("depth", Image, codec=LcmCodec(Image))
        stream.append(_depth_image(40), ts=10.0)
        render_store(mem_store, out=str(mem_out), no_gui=True)
        stream.append(_depth_image(80), ts=11.0)
        render_store(mem_store, out=str(mem_out), seek=0.0, no_gui=True)
    assert _depth_frames(mem_out) == {0.0: 40, 1.0: 80}

    work, peer = tmp_path / "work", tmp_path / "peer"
    work.mkdir()
    peer.mkdir()
    origin = work / "origin.mcap"
    _write_mcap(origin, [("depth", _depth_image(40), 10 * 10**9)])
    origin_bytes = origin.read_bytes()
    link = work / "origin_link.mcap"
    link.hardlink_to(origin)

    monkeypatch.chdir(work)
    with McapStore(path=origin.name) as mcap_store:
        monkeypatch.chdir(peer)
        repeat_out = Path("repeat.rrd")
        render_store(mcap_store, out=str(repeat_out), seek=0.0, no_gui=True)
        assert _depth_frames(repeat_out) == {0.0: 40}
        (peer / origin.name).write_bytes(origin_bytes)
        for alias in (origin, link):
            with pytest.raises(RenderError, match="must differ from the source"):
                render_store(mcap_store, out=str(alias), seek=0.0, no_gui=True)
        for seek_val in (None, 0.0):
            with pytest.raises(NotADirectoryError):
                render_store(
                    mcap_store, out=f"{origin}/../{origin.name}", seek=seek_val, no_gui=True
                )
    assert origin.read_bytes() == origin_bytes and link.samefile(origin)


@pytest.mark.parametrize("eager", [True, False], ids=["eager", "lazy"])
def test_rerun_skips_missing_unrenderable_streams(tmp_path: Path, eager: bool) -> None:
    source = tmp_path / "mixed.db"
    with FileBlobStore(root=str(tmp_path / "blobs")) as file_blobs:
        with SqliteStore(path=source) as store:
            raw_row = store.stream("raw", bytes, eager_blobs=eager).append(b"origin", ts=10.0)
            twist_row = store.stream("cmd_vel", Twist, eager_blobs=eager).append(Twist(), ts=10.25)
            note_row = store.stream(
                "note", SimpleNamespace, eager_blobs=eager, blob_store=file_blobs
            ).append(SimpleNamespace(event="start"), ts=10.75)
            store.stream("depth", Image, codec=LcmCodec(Image)).append(_depth_image(40), ts=11.0)
        with closing(sqlite3.connect(source)) as conn, conn:
            conn.execute("DELETE FROM raw_blob WHERE id = ?", (raw_row.id,))
            conn.execute("DELETE FROM cmd_vel_blob WHERE id = ?", (twist_row.id,))
        file_blobs.delete("note", note_row.id)

    plain, cut0, cut1 = tmp_path / "plain.rrd", tmp_path / "cut0.rrd", tmp_path / "cut1.rrd"
    _run_cli(source, plain)
    _seek(source, cut0, "0")
    _seek(source, cut1, "1")
    assert _depth_frames(plain) == {0.0: 40}
    assert _depth_frames(cut0) == {1.0: 40}
    assert _depth_frames(cut1) == {0.0: 40}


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
