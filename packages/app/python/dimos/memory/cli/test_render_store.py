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
from pathlib import Path
import sqlite3
import stat

import numpy as np
import pytest
from pytest_mock import MockerFixture
import rerun as rr
from rerun.experimental import RrdReader
from typer.testing import CliRunner

from dimos.memory.blobstore.file import FileBlobStore
from dimos.memory.cli.app import mem_app
from dimos.memory.cli.render import RenderError, render_store
from dimos.memory.cli.test_render import _image, _info, _tf
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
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


def test_seek_partitions_arrivals_from_earliest_observation(tmp_path: Path) -> None:
    source, out = tmp_path / "memory.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        raw = store.stream("raw", bytes)
        raw.append(b"later", ts=5.0)
        raw.append(b"origin", ts=4.2)
        depth = store.stream("depth", Image, codec=LcmCodec(Image))
        for value in (48, 45, 47, 46, 49):
            pixels = np.full((3, 4), value, dtype=np.uint16)
            depth.append(Image.from_numpy(pixels, format=ImageFormat.DEPTH16), ts=value / 10)

    with SqliteStore(path=source, read_only=True) as store:
        render_store(store, out=str(out), seek=0.4, seconds=0.2, no_gui=True)
        assert _depth_frames(out) == {0.0: 46, 0.1: 47}
        render_store(store, out=str(out), seek=0.6, no_gui=True)
        assert _depth_frames(out) == {0.0: 48, 0.1: 49}


def _times(out: Path, entity: str, component: str) -> list[float]:
    chunks = RrdReader(out).stream().filter(content=entity, components=component)
    return sorted(
        ns / 1e9
        for chunk in chunks
        for ns in chunk.to_record_batch()["time"].to_numpy().astype(np.int64)
    )


def _small_info(frame_id: str) -> CameraInfo:
    return CameraInfo.from_fov(60, 4, 4, frame_id=frame_id)


@pytest.mark.parametrize("seek,info_frame", [(None, "eye"), (None, "link"), (2.0, "eye")])
def test_compressed_copies_preserve_camera_pairing_and_time(
    tmp_path: Path, seek: float | None, info_frame: str
) -> None:
    out = tmp_path / "camera.rrd"
    info = _info(info_frame)
    image = Image(data=np.zeros((info.height, info.width, 3), np.uint8), frame_id="eye")
    with SqliteStore(path=tmp_path / "camera.db") as store:
        store.stream("info", CameraInfo).append(info, ts=10.0)
        store.stream("raw", Image).append(image, ts=12.0)
        store.stream("jpeg", CompressedImage).append(CompressedImage.from_image(image), ts=12.0)
        small = CompressedImage.from_image(image, max_width=320)
        store.stream("small", CompressedImage).append(small, ts=12.0)
        store.stream("tf", TFMessage).append(_tf("eye", 12.0), ts=12.0)
        render_store(store, out=str(out), seek=seek, seconds=1, no_gui=True)

    for entity in ("/raw", "/jpeg", "/small"):
        assert _times(out, entity, "EncodedImage:blob") == [0.0]
    assert _times(out, "/raw", "Pinhole:parent_frame") == [0.0]
    assert _times(out, "/small", "Pinhole:parent_frame") == []
    assert _times(out, "/jpeg", "Pinhole:parent_frame") == ([] if seek is None else [0.0])


def test_seek_matches_size_and_frame_before_choosing_calibration(tmp_path: Path) -> None:
    out = tmp_path / "camera.rrd"
    with SqliteStore(path=tmp_path / "camera.db") as store:
        infos = store.stream("info", CameraInfo)
        infos.append(_info("eye"), ts=10.0)
        infos.append(_small_info("other"), ts=11.0)
        infos.append(_small_info("eye"), ts=12.75)
        infos.append(_small_info("eye"), ts=12.25)
        store.stream("tf", TFMessage).append(_tf("eye", 12.0), ts=12.0)
        store.stream("jpeg", CompressedImage).append(
            CompressedImage.from_image(_image("eye")), ts=12.0
        )
        store.stream("raw", Image).append(_image("eye"), ts=12.0)
        preview = Image(data=np.zeros((2, 2, 3), np.uint8), frame_id="eye")
        store.stream("preview", Image).append(preview, ts=12.0)
        render_store(store, out=str(out), seek=2, seconds=1, no_gui=True)
        for entity in ("/raw", "/jpeg"):
            assert _times(out, entity, "Pinhole:parent_frame") == [0.25]
        assert not _times(out, "/preview", "Pinhole:parent_frame")

        infos.append(_small_info("eye"), ts=10.5)
        render_store(store, out=str(out), seek=2, seconds=1, no_gui=True)
        assert _times(out, "/raw", "Pinhole:parent_frame") == [0.0]


def test_seek_skips_bad_calibration_while_pairing_cameras(tmp_path: Path) -> None:
    source, out = tmp_path / "cameras.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        infos = store.stream("info", CameraInfo, codec=LcmCodec(CameraInfo))
        infos.append(_small_info("rear"), ts=10.0)
        missing = infos.append(_small_info("rear"), ts=11.0)
        infos.append(_small_info("front"), ts=11.5)
        corrupt = infos.append(_small_info("front"), ts=12.0)
        for name in ("front", "rear"):
            store.stream(name, Image).append(_image(name), ts=12.0)
            store.stream("tf", TFMessage).append(_tf(name, 12.0), ts=12.0)
    with closing(sqlite3.connect(source)) as conn, conn:
        # Preview hits the corrupt row. Looking past the front match hits the missing blob.
        conn.execute("UPDATE info_blob SET data = ? WHERE id = ?", (b"bad", corrupt.id))
        conn.execute("DELETE FROM info_blob WHERE id = ?", (missing.id,))

    with SqliteStore(path=source, read_only=True) as store:
        render_store(store, out=str(out), seek=2, no_gui=True)
    for entity in ("/front", "/rear"):
        assert _times(out, entity, "Pinhole:parent_frame") == [0.0]

    before = out.read_bytes()
    with closing(sqlite3.connect(source)) as conn, conn:
        conn.execute("ALTER TABLE info_blob RENAME TO unavailable")
    with SqliteStore(path=source, read_only=True) as store, pytest.raises(KeyError) as failure:
        render_store(store, out=str(out), seek=2, no_gui=True)
    assert isinstance(failure.value.__context__, sqlite3.Error)
    assert out.read_bytes() == before


def test_seek_skips_unencodable_color_frames(tmp_path: Path) -> None:
    out = tmp_path / "gaps.rrd"
    with SqliteStore(path=tmp_path / "camera.db") as store:
        images = store.stream("image", Image, codec="pickle")
        images.append(Image(data=np.empty((0, 4, 3), np.uint8)), ts=10.0)
        images.append(_image("eye"), ts=10.25)
        images.append(Image(data=np.zeros((4, 4, 3), np.float32)), ts=10.5)
        images.append(_image("eye"), ts=10.75)
        render_store(store, out=str(out), seek=0, no_gui=True)
    assert _times(out, "/image", "EncodedImage:blob") == [0.25, 0.75]


def test_empty_tf_still_anchors_full_export(tmp_path: Path) -> None:
    out = tmp_path / "full.rrd"
    with MemoryStore() as store:
        store.stream("tf", TFMessage).append(TFMessage(), ts=1.0)
        store.stream("image", Image).append(_image("eye"), ts=2.0)
        render_store(store, out=str(out), seconds=1, no_gui=True)
        before = out.read_bytes()
        with pytest.raises(RenderError, match="No renderable"):
            render_store(store, out=str(out), seconds=0, no_gui=True)
        assert out.read_bytes() == before
    assert _times(out, "/image", "EncodedImage:blob") == [1.0]


def test_tf_only_export_requires_a_logged_transform(tmp_path: Path) -> None:
    out = tmp_path / "tf.rrd"
    out.write_bytes(b"previous export")
    with SqliteStore(path=tmp_path / "tf.db") as store:
        tf = store.stream("tf", TFMessage)
        tf.append(TFMessage(), ts=1.0)
        with pytest.raises(RenderError, match="No renderable"):
            render_store(store, out=str(out), no_gui=True)
        assert out.read_bytes() == b"previous export"

        tf.append(_tf("eye", 2.0), ts=2.0)
        render_store(store, out=str(out), no_gui=True)
        assert _times(out, "/tf_links/eye", "Transform3D:translation") == [1.0]
        render_store(store, out=str(out), seek=1, no_gui=True)
        assert _times(out, "/tf_links/eye", "Transform3D:translation") == [0.0]


def test_empty_conversion_cannot_publish_a_frame_attachment(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    out = tmp_path / "empty.rrd"
    mocker.patch.object(Image, "to_rerun", return_value=[])
    with MemoryStore() as store:
        store.stream("image", Image).append(_image("eye"), ts=1.0)
        with pytest.raises(RenderError, match="No renderable"):
            render_store(store, out=str(out), no_gui=True)
    assert not out.exists()


def test_seek_carries_camera_state_without_backdating_transforms(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    source, out = tmp_path / "cameras.db", tmp_path / "clip.rrd"
    log = mocker.spy(rr, "log")
    with SqliteStore(path=source) as store:
        for name in ("front", "rear"):
            store.stream(f"{name}_info", CameraInfo).append(_small_info(name), ts=10.0)
            store.stream(name, Image).append(_image(name), ts=12.5)
        store.stream("front", Image).append(_image("front"), ts=12.0)
        tf = store.stream("tf", TFMessage)
        older = _tf("front", 9.0)[0]
        older.translation.x = 9.0
        tf.append(TFMessage(_tf("front", 10.0)[0], older), ts=11.0)
        tf.append(_tf("rear", 12.75), ts=12.75)
        tf.append(TFMessage(_tf("rear", 13.0)[0], _tf("rear", 12.25)[0]), ts=11.875)

    with SqliteStore(path=source, read_only=True) as store:
        render_store(store, out=str(out), seek=2, seconds=1, no_gui=True)
        assert _times(out, "/front", "Transform3D:parent_frame") == [0.0]
        assert _times(out, "/front", "Pinhole:parent_frame") == [0.0]
        assert _times(out, "/tf_links/front", "Transform3D:translation") == [0.0]
        front = next(
            call.args[1] for call in log.call_args_list if call.args[0] == "tf_links/front"
        )
        assert front.translation.as_arrow_array().to_pylist() == [[1.0, 0.0, 0.0]]
        assert _times(out, "/rear", "Pinhole:parent_frame") == [0.25]
        assert _times(out, "/tf_links/rear", "Transform3D:translation") == [0.25, 0.75]
        before = out.read_bytes()
        with pytest.raises(ValueError, match="No renderable"):
            render_store(store, out=str(out), seek=1.5, seconds=0.5, no_gui=True)
        assert out.read_bytes() == before


@pytest.mark.parametrize("has_pose", [True, False])
def test_seek_static_pinhole_requires_no_tf(tmp_path: Path, has_pose: bool) -> None:
    source, out = tmp_path / "camera.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        store.stream("info", CameraInfo).append(_small_info("eye"), ts=10.0)
        store.stream("image", Image).append(_image("eye"), ts=12.125)
        # The message arrives inside [12, 13), but the pose is usable only at 13.
        message = _tf("eye", 13.0) if has_pose else TFMessage()
        store.stream("tf", TFMessage).append(message, ts=12.75)
        render_store(store, out=str(out), seek=2, seconds=1, no_gui=True)

    assert _times(out, "/image", "EncodedImage:blob") == [0.125]
    pins = list(RrdReader(out).stream().filter(content="/image", components="Pinhole:parent_frame"))
    if has_pose:
        assert not pins
    else:
        assert len(pins) == 1 and "time" not in pins[0].to_record_batch().schema.names


def test_seek_missing_first_image_keeps_clock_and_matching_calibration(tmp_path: Path) -> None:
    source, out = tmp_path / "camera.db", tmp_path / "clip.rrd"
    with SqliteStore(path=source) as store:
        images = store.stream("image", Image, eager_blobs=True)
        first = images.append(_image("eye"), ts=10.0)
        images.append(_image("eye"), ts=11.0)
        store.stream("info", CameraInfo).append(_small_info("eye"), ts=10.5)
    with closing(sqlite3.connect(source)) as conn, conn:
        conn.execute("DELETE FROM image_blob WHERE id = ?", (first.id,))

    with SqliteStore(path=source, read_only=True) as store:
        render_store(store, out=str(out), seek=0, no_gui=True)
        assert _times(out, "/image", "EncodedImage:blob") == [1.0]
        assert _times(out, "/image", "Pinhole:parent_frame") == [0.5]
        assert store.stream("image").first().ts == 11.0


def test_dangling_payload_protects_only_its_destination(tmp_path: Path) -> None:
    out, missing = tmp_path / "private.rrd", tmp_path / "missing.rrd"
    out.touch(mode=0o600)
    alias = tmp_path / "alias"
    alias.symlink_to(tmp_path, target_is_directory=True)
    with (
        FileBlobStore(root=str(tmp_path / "blobs")) as blobs,
        SqliteStore(path=tmp_path / "camera.db") as store,
    ):
        images = store.stream("image", Image, blob_store=blobs)
        images.append(_image("eye"), ts=10.0)
        lost = images.append(_image("eye"), ts=11.0)
        slot = blobs._path("image", lost.id)
        slot.unlink()
        slot.symlink_to(alias / missing.name)
        with pytest.raises(ValueError, match="source"):
            render_store(store, out=str(missing), seek=0, seconds=1, no_gui=True)
        assert not missing.exists()
        render_store(store, out=str(out), seek=0, seconds=1, no_gui=True)
    assert _times(out, "/image", "EncodedImage:blob") == [0.0]
    assert stat.S_IMODE(out.stat().st_mode) == 0o600


def test_export_refuses_source_aliases_before_save(tmp_path: Path, mocker: MockerFixture) -> None:
    source, root = tmp_path / "capture.db", tmp_path / "blobs"
    with FileBlobStore(root=str(root)) as blobs, SqliteStore(path=source) as store:
        row = store.stream("image", Image, blob_store=blobs).append(_image("eye"), ts=1.0)
    slot = root / "image" / f"{row.id}.bin"
    payload = source.with_suffix(".rrd")
    slot.rename(payload)
    slot.symlink_to(payload)
    alias, link = tmp_path / "hard.rrd", tmp_path / "link.rrd"
    alias.hardlink_to(source)
    link.symlink_to(source)
    original = source.read_bytes(), payload.read_bytes()
    save = mocker.patch.object(rr, "save", side_effect=AssertionError("unsafe write"))
    with SqliteStore(path=source, read_only=True) as store:
        for target in (alias, link, source, slot, payload, None):
            out = str(target) if target else None
            with pytest.raises(ValueError, match="source"):
                render_store(store, out=out, no_gui=True)
            with pytest.raises(ValueError, match="source"):
                render_store(store, out=out, seek=0, no_gui=True)
    save.assert_not_called()
    assert (source.read_bytes(), payload.read_bytes()) == original
    assert alias.samefile(source) and link.is_symlink() and slot.is_symlink()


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
