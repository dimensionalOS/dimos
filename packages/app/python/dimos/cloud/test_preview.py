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

import base64
from collections.abc import Iterator, Sequence
from contextlib import closing
from fractions import Fraction
import json
import math
from pathlib import Path
import shutil
import sqlite3
from types import SimpleNamespace
from typing import Any, cast

import numpy as np
import pytest

from dimos.cloud import preview
from dimos.cloud.constants import PREVIEW_SCALE
from dimos.memory.cli.dataset import open_store
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.store.base import Store
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.unitree.go2.dds.msgs.CompressedVideo import CompressedVideo as Go2CompressedVideo


class Obs(SimpleNamespace):
    """One observation, with the derive() a Transformer uses to carry its fields forward."""

    def derive(self, **change: Any) -> "Obs":
        return Obs(**{**vars(self), **change})


class Stream:
    """The reads preview makes of a memory stream, over real dimos payloads."""

    def __init__(self, name: str, items: Sequence[tuple[float, Any, Pose | None]]) -> None:
        self.name, self.obs = name, [Obs(ts=t, data=d, pose=p) for t, d, p in items]

    def __iter__(self) -> Iterator[SimpleNamespace]:
        return iter(self.obs)

    def count(self) -> int:
        return len(self.obs)

    def first(self) -> SimpleNamespace:
        return self.obs[0]

    def transform(self, xf: Any) -> "Transformed":
        return Transformed(self, xf)


class Transformed:
    """What stream.transform() gives back: lazy, and with no count() to ask — preview must take
    its counts and timestamps from the source stream, or it decodes the recording to count it."""

    def __init__(self, source: Stream, xf: Any) -> None:
        self.name, self._source, self._xf = source.name, source, xf

    def __iter__(self) -> Iterator[Any]:
        return cast("Iterator[Any]", self._xf(iter(self._source.obs)))


def store(**streams: Sequence[tuple[float, Any, Pose | None]]) -> Store:
    built = {name: Stream(name, items) for name, items in streams.items()}
    return cast("Store", SimpleNamespace(list_streams=lambda: list(built), streams=built))


def points(doc: dict[str, Any], b64: str) -> np.ndarray:
    q = np.frombuffer(base64.b64decode(b64), dtype="<i2").reshape(-1, 3)
    return np.asarray(q * PREVIEW_SCALE + np.array(doc["origin"]))


def cloud(t: float, *xyz: tuple[float, float, float], frame: str = "world") -> PointCloud2:
    return PointCloud2.from_numpy(np.array(xyz, dtype=np.float32), frame_id=frame, timestamp=t)


def test_world_frame_recording() -> None:
    lidar = [
        (100.0 + i, cloud(100.0 + i, (i, 1, 0.5), (i, -1, 0.5), (i, 0, 9.0)), Pose(i * 0.5, 0, 0.3))
        for i in range(10)
    ]
    frames = [
        (100.0 + i, Image.from_numpy(np.full((48, 64, 3), 25 * i, np.uint8)), None)
        for i in range(10)
    ]
    mapper = [(99.0, cloud(99.0, (50, 50, 0.5)), None)]  # listed first, not a scan
    doc = preview.build(store(global_map=mapper, lidar=lidar, color_image=frames))
    assert doc is not None and doc["duration_s"] == 9 and doc["streams"]["lidar"]["name"] == "lidar"
    assert doc["trajectory"][3][:2] == [3.0, 1.5] and len(doc["trajectory"]) == 10
    m = points(doc, doc["map"])
    assert np.abs(m[:, 2] - 0.5).max() < 0.02  # the 9 m "ceiling" is cut, the rest round-trips
    assert {round(x) for x in m[:, 0]} == set(range(10))
    assert doc["thumb"] == len(doc["camera"]) - 1  # the brightest frame


def test_sensor_frame_scans_use_their_own_pose() -> None:
    mount = Pose(
        5.0, 0.0, 0.3, 0.0, 0.0, float(np.sin(np.pi / 4)), float(np.cos(np.pi / 4))
    )  # 90 deg yaw
    lidar = [
        (0.5, cloud(0.5, (9, 9, 0), frame="mid360_link"), None),  # saved before odometry: skipped
        (1.0, cloud(1.0, (1, 0, 0), frame="mid360_link"), mount),
    ]
    doc = preview.build(store(pointlio_lidar=lidar))
    assert doc is not None
    assert np.allclose(points(doc, doc["map"]), [[5.0, 1.0, 0.3]], atol=0.03)
    assert doc["trajectory"][0][1:3] == [5.0, 0.0]


def test_unplaced_lidar_keeps_its_time_range(monkeypatch: pytest.MonkeyPatch) -> None:
    # Both timestamp extremes fall outside the sampled scans.
    monkeypatch.setattr(preview, "PREVIEW_FRAMES", 2)
    monkeypatch.setattr(preview, "PREVIEW_MAP_SCANS", 2)
    lidar = [
        (ts, cloud(ts, (1, 0, 0), frame="lidar_link"), None) for ts in (103.0, 160.0, 100.0, 104.0)
    ]
    doc = preview.build(store(lidar=lidar))
    assert doc is not None and doc["duration_s"] == 60.0
    assert doc["streams"] == {"lidar": {"name": "lidar", "count": 4}}
    assert doc["scans"] == [] and doc["map"] == ""

    odom = [(ts, Pose(), None) for ts in (150.0, 160.0)]
    late = preview.build(store(lidar=lidar, odom=odom))
    assert late is not None and late["duration_s"] == 60.0
    assert [row[0] for row in late["trajectory"]] == [50.0, 60.0]


def test_timelapse(tmp_path: Path) -> None:
    frames = [
        (100.0 + i, Image.from_numpy(np.full((48, 64, 3), 8 * i, np.uint8)), None)
        for i in range(30)
    ]
    depth = [(100.0, Image.from_numpy(np.zeros((48, 64), np.uint16)), None)]  # listed first
    meta = preview.timelapse(store(depth_image=depth, color_image=frames), tmp_path / "t.mp4")
    assert (
        meta is not None and meta["speed"] == 1.0 and meta["duration_s"] == 29
    )  # under a minute: real time
    assert (tmp_path / "t.mp4").read_bytes()[4:8] == b"ftyp"  # MP4


def test_path_from_denser_odometry() -> None:
    odom = [
        (100.0 + i, PoseStamped(position=[i, 2, 0.3], frame_id="world"), None) for i in range(5)
    ]
    frames = [(101.0, Image.from_numpy(np.zeros((48, 64, 3), np.uint8)), None)]
    lidar = [(102.0, cloud(102.0, (0, 0, 0.3)), Pose(9, 9, 0.3))]  # one posed scan: odom is denser
    doc = preview.build(store(color_image=frames, odom=odom, lidar=lidar))
    assert doc is not None and len(doc["scans"]) == 1 and doc["duration_s"] == 4
    assert [r[1] for r in doc["trajectory"]] == [0, 1, 2, 3, 4] and len(doc["camera"]) == 1


def test_joystick_samples_ride_along() -> None:
    odom = [
        (100.0 + i, PoseStamped(position=[i, 0, 0.3], frame_id="world"), None) for i in range(3)
    ]
    sticks = [
        (100.5, Joy(axes=[0.0, 0.4567, -1.0, 0.0], buttons=[1, 0, 0]), None),
        (101.5, Joy(axes=[0.0, 0.0, 0.0, 0.0], buttons=[0, 0, 1]), None),
    ]
    doc = preview.build(store(odom=odom, joystick=sticks))
    assert doc is not None and doc["streams"]["joystick"] == {"name": "joystick", "count": 2}
    assert doc["joy"] == [
        [0.5, [0.0, 0.46, -1.0, 0.0], [1, 0, 0]],
        [1.5, [0.0, 0.0, 0.0, 0.0], [0, 0, 1]],
    ]
    bare = preview.build(store(odom=odom))
    assert bare is not None and bare["joy"] == [] and "joystick" not in bare["streams"]


def test_joystick_is_capped_evenly(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(preview, "PREVIEW_JOY_SAMPLES", 3)
    odom = [(100.0, PoseStamped(position=[0, 0, 0.3], frame_id="world"), None)]
    sticks = [(100.0 + i, Joy(axes=[i / 10], buttons=[]), None) for i in range(10)]
    doc = preview.build(store(odom=odom, joystick=sticks))
    assert doc is not None and doc["streams"]["joystick"]["count"] == 10
    assert [r[0] for r in doc["joy"]] == [0, 4, 9] and [r[1] for r in doc["joy"]] == [
        [0.0],
        [0.4],
        [0.9],
    ]


def test_ros2_mcap_scans_placed_by_tf_with_an_odometry_path(tmp_path: Path) -> None:
    from dimos.memory.store.mcap import McapStore
    from dimos.memory.store.test_mcap import ros2_cloud, ros2_odom, ros2_tf, write_ros2_mcap

    path = tmp_path / "ros2.mcap"
    write_ros2_mcap(
        path,
        [
            (
                "/tf",
                "tf2_msgs/TFMessage",
                1.0,
                ros2_tf(1.0, "odom", "lidar_link", (5, 0, 0.3), np.pi / 2),
            )
        ]
        + [("/odometry", "nav_msgs/Odometry", 1.0 + i, ros2_odom(1.0 + i, i, 2)) for i in range(3)]
        + [("/lidar", "sensor_msgs/PointCloud2", 1.5, ros2_cloud(1.5, "lidar_link", (1, 0, 0)))],
    )
    with McapStore(path=str(path)) as recording:
        doc = preview.build(recording)
    assert doc is not None and len(doc["scans"]) == 1
    assert np.allclose(points(doc, doc["map"]), [[5.0, 1.0, 0.3]], atol=0.03)  # lidar_link, by tf
    assert [r[1:3] for r in doc["trajectory"]] == [[0, 2], [1, 2], [2, 2]]  # nav_msgs/Odometry


def test_ros2_static_tf_and_the_path_frame(tmp_path: Path) -> None:
    from dimos.memory.store.mcap import McapStore
    from dimos.memory.store.test_mcap import ros2_cloud, ros2_odom, ros2_tf, write_ros2_mcap

    path = tmp_path / "ros2.mcap"
    mount = ros2_tf(0.0, "base_link", "lidar_link", (0, 0, 0), 0.0)  # latched once, at the start
    moving = [ros2_tf(1.0, "map", "odom", (100, 0, 0), 0.0)]
    moving[0]["transforms"] += ros2_tf(1.0, "odom", "base_link", (5, 0, 0.3), np.pi / 2)[
        "transforms"
    ]
    write_ros2_mcap(
        path,
        [
            ("/tf_static", "tf2_msgs/TFMessage", 0.0, mount),
            ("/tf", "tf2_msgs/TFMessage", 1.0, moving[0]),
        ]
        + [("/odometry", "nav_msgs/Odometry", 1.0 + i, ros2_odom(1.0 + i, i, 2)) for i in range(3)]
        + [("/lidar", "sensor_msgs/PointCloud2", 1.5, ros2_cloud(1.5, "lidar_link", (1, 0, 0)))],
    )
    with McapStore(path=str(path)) as recording:
        doc = preview.build(recording)
    assert doc is not None and len(doc["scans"]) == 1
    # through tf_static, into the odometry's frame (not map's, 100 m off the path)
    assert np.allclose(points(doc, doc["map"]), [[5.0, 1.0, 0.3]], atol=0.03)


def test_ros2_tf_static_without_tf(tmp_path: Path) -> None:
    from dimos.memory.store.mcap import McapStore
    from dimos.memory.store.test_mcap import ros2_cloud, ros2_odom, ros2_tf, write_ros2_mcap

    path = tmp_path / "ros2.mcap"
    write_ros2_mcap(
        path,
        [
            (
                "/tf_static",
                "tf2_msgs/TFMessage",
                0.0,
                ros2_tf(0.0, "odom", "lidar_link", (5, 0, 0.3), 0.0),
            )
        ]
        + [("/odometry", "nav_msgs/Odometry", 1.0 + i, ros2_odom(1.0 + i, i, 0)) for i in range(3)]
        + [("/lidar", "sensor_msgs/PointCloud2", 1.5, ros2_cloud(1.5, "lidar_link", (1, 0, 0)))],
    )
    with McapStore(path=str(path)) as recording:
        doc = preview.build(recording)
    assert doc is not None and len(doc["scans"]) == 1
    assert np.allclose(points(doc, doc["map"]), [[6.0, 0.0, 0.3]], atol=0.03)


VIDEO_ENCODERS = {  # what each recorded format is encoded with here, kept fast and quiet
    "h264": ("libx264", {"preset": "ultrafast", "tune": "zerolatency"}),
    "h265": ("libx265", {"preset": "ultrafast", "x265-params": "log-level=error"}),
    "av1": ("libsvtav1", {"preset": "8", "svtav1-params": "lookahead=0"}),
    "vp9": ("libvpx-vp9", {"deadline": "realtime", "lag-in-frames": "0"}),
}


def video_frames(n: int, format: str = "h264", t0: float = 100.0) -> list[tuple[float, Any, None]]:
    """n encoded packets, as a camera that records video rather than frames gives them."""
    import av

    codec, options = VIDEO_ENCODERS[format]
    encoder: Any = av.CodecContext.create(codec, "w")
    encoder.width, encoder.height, encoder.pix_fmt = 64, 48, "yuv420p"
    encoder.time_base, encoder.framerate = Fraction(1, 10), Fraction(10, 1)
    encoder.gop_size, encoder.max_b_frames, encoder.options = 4, 0, options
    pictures = []
    for i in range(n):
        picture = av.VideoFrame.from_ndarray(np.full((48, 64, 3), 20 * i, np.uint8), format="bgr24")
        picture.pts = i
        pictures.append(picture)
    packets = [p for picture in [*pictures, None] for p in encoder.encode(picture)]
    return [
        (t0 + p.pts / 10, CompressedVideo(data=bytes(p), format=format, frame_id="front"), None)
        for p in packets
    ]


@pytest.mark.parametrize("format", list(VIDEO_ENCODERS))
def test_a_video_camera_is_decoded_for_the_thumbnails(format: str) -> None:
    """The M20 records its cameras as foxglove CompressedVideo (h264), not as jpeg Images, and
    a preview with no camera at all was the result; h265, AV1 and vp9 decode the same way."""
    packets = video_frames(12, format)
    doc = preview.build(store(front_camera=packets, front_camera_info=[(100.0, b"raw", None)]))
    assert doc is not None
    assert doc["streams"]["camera"]["name"] == "front_camera"  # the packets, not the decode
    assert doc["streams"]["camera"]["count"] == len(packets)
    assert doc["camera"] and all(shot["jpeg"] for shot in doc["camera"])
    assert [shot["t"] for shot in doc["camera"]] == sorted(shot["t"] for shot in doc["camera"])
    assert doc["thumb"] is not None  # a real picture came back, bright enough to rank


@pytest.mark.parametrize("format", list(VIDEO_ENCODERS))
def test_a_video_camera_makes_a_timelapse(tmp_path: Path, format: str) -> None:
    out = tmp_path / "t.mp4"
    meta = preview.timelapse(store(front_camera=video_frames(12, format)), out)
    assert meta is not None and meta["type"] == "video/mp4"
    assert meta["bytes"] == out.stat().st_size > 0
    assert meta["speed"] == 1.0


def test_a_go2_h264_camera_is_decoded_too() -> None:
    """The Go2's DDS front camera has its own CompressedVideo (no timestamp of its own)."""
    packets = [
        (
            t,
            Go2CompressedVideo(
                data=np.frombuffer(v.data, np.uint8), format="h264", frame_id="front"
            ),
            None,
        )
        for t, v, _ in video_frames(12)
    ]
    doc = preview.build(store(frontvideo=packets))
    assert doc is not None and doc["camera"] and doc["thumb"] is not None


def test_a_camera_whose_packets_never_decode_leaves_no_timelapse(tmp_path: Path) -> None:
    rubbish = [
        (100.0 + i, CompressedVideo(data=b"\x00\x00\x01\x09", format="h264"), None)
        for i in range(4)
    ]
    out = tmp_path / "t.mp4"
    assert preview.timelapse(store(front_camera=rubbish), out) is None
    assert not out.exists()


def test_timing_counts_all_gaps_without_decoding_eager_payloads(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "eager.db"
    with SqliteStore(path=path) as recording:
        camera = recording.stream("color_image", Image, eager_blobs=True, codec=LcmCodec(Image))
        image = Image.from_numpy(np.zeros((8, 8, 3), np.uint8))
        # Arrivals are reversed, with the largest gap beyond the 64 displayed intervals.
        for ts in reversed([100.0 + 2 * idx for idx in range(200)] + [510.0]):
            camera.append(image, ts=ts)

        def no_decode(*args: Any) -> Any:
            pytest.fail("timestamp scan decoded a payload")

        monkeypatch.setattr(LcmCodec, "decode", no_decode)
        stats = preview._timing(path, {"camera": camera}, 100.0)["streams"]["camera"]

    assert stats == {
        "first_s": 0.0,
        "last_s": 410.0,
        "span_s": 410.0,
        "max_gap_s": 12.0,
        "gaps": [[2.0 * idx, 2.0 * (idx + 1)] for idx in range(64)],
        "gap_count": 200,
        "truncated": True,
    }


def test_timing_handles_packaged_readonly_and_live_wal_recordings(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    seed = tmp_path / "seed.db"
    with SqliteStore(path=seed) as recording:
        odom = recording.stream("odom", Pose)
        odom.append(Pose(0.0, 0.0, 0.0), ts=100.0)
        odom.append(Pose(1.0, 0.0, 0.0), ts=103.0)
    with closing(sqlite3.connect(seed)) as conn:
        conn.execute("PRAGMA wal_checkpoint(TRUNCATE)")

    pkg_dir = tmp_path / "packaged #data" / "run #1"
    pkg_dir.mkdir(parents=True)
    pkg_db = pkg_dir / "clip #2.db"
    shutil.copyfile(seed, pkg_db)
    monkeypatch.setenv("DIMOS_DATA_DIR", str(pkg_dir.parent))

    with open_store(pkg_db) as store_rw:
        doc_rw = preview.build(store_rw)
        assert [entry.name for entry in pkg_dir.iterdir()] == [pkg_db.name]
    assert [entry.name for entry in pkg_dir.iterdir()] == [pkg_db.name]
    assert doc_rw is not None and doc_rw["timing"]["streams"]["odom"]["gaps"] == [[0.0, 3.0]]

    pkg_db.chmod(0o444)
    pkg_dir.chmod(0o555)
    try:
        with open_store(pkg_db) as store_ro:
            doc_ro = preview.build(store_ro)
        assert doc_ro is not None and doc_ro["timing"]["streams"]["odom"]["gaps"] == [[0.0, 3.0]]
        assert [entry.name for entry in pkg_dir.iterdir()] == [pkg_db.name]
    finally:
        pkg_dir.chmod(0o755)
        pkg_db.chmod(0o644)

    live_db = tmp_path / "live #wal" / "active.db"
    live_db.parent.mkdir(parents=True)
    shutil.copyfile(seed, live_db)
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    with SqliteStore(path=live_db) as writer:
        writer.stream("odom", Pose).append(Pose(2.0, 0.0, 0.0), ts=108.0)
        assert Path(f"{live_db}-wal").stat().st_size > 0
        with open_store(live_db) as live_reader:
            doc_live = preview.build(live_reader)
    assert doc_live is not None
    assert doc_live["timing"]["streams"]["odom"]["gaps"] == [[0.0, 3.0], [3.0, 8.0]]


def test_timing_differences_use_stored_timestamps_at_threshold(tmp_path: Path) -> None:
    path = tmp_path / "threshold.db"
    over = math.nextafter(3.1, math.inf)
    with SqliteStore(path=path) as recording:
        odom = recording.stream("odom", Pose)
        for ts in (0.01, 0.5, 1.1, 2.1):
            odom.append(Pose(), ts=ts)
        delayed = recording.stream("delayed", Pose)
        for ts in (1.1, 2.1):
            delayed.append(Pose(), ts=ts)
        gapped = recording.stream("gapped", Pose)
        for ts in (1.1, 2.1, over):
            gapped.append(Pose(), ts=ts)

        report = preview._timing(path, {"odom": odom, "lidar": delayed, "camera": gapped}, 0.01)[
            "streams"
        ]
        doc = preview.build(recording)

    assert report["odom"] == {
        "first_s": 0.0,
        "last_s": 2.1 - 0.01,
        "span_s": 2.1 - 0.01,
        "max_gap_s": 1.0,
        "gaps": [],
        "gap_count": 0,
        "truncated": False,
    }
    assert report["lidar"] == {
        "first_s": 1.1 - 0.01,
        "last_s": 2.1 - 0.01,
        "span_s": 1.0,
        "max_gap_s": 1.0,
        "gaps": [],
        "gap_count": 0,
        "truncated": False,
    }
    assert report["camera"] == {
        "first_s": 1.1 - 0.01,
        "last_s": over - 0.01,
        "span_s": over - 1.1,
        "max_gap_s": over - 2.1,
        "gaps": [[2.1 - 0.01, over - 0.01]],
        "gap_count": 1,
        "truncated": False,
    }
    assert doc is not None and doc["timing"]["streams"]["odom"] == report["odom"]


@pytest.mark.parametrize(
    ("timestamps", "t0"),
    [
        ([1e308, 1e308], -1e308),
        ([0.0, 1e308], -1e308),
        ([-1e308, 0.0], 1e308),
        ([-1e308, 0.0, 1e308], 0.0),
        ([1.0, 2.0], float("inf")),
        ([1.0, 2.0], float("nan")),
        ([float("inf")], 0.0),
        ([float("-inf"), 0.0], 0.0),
    ],
)
def test_timing_rejects_nonfinite_offsets_and_intervals(
    tmp_path: Path, timestamps: list[float], t0: float
) -> None:
    path = tmp_path / "nonfinite.db"
    with SqliteStore(path=path) as recording:
        odom = recording.stream("odom", Pose)
        for ts in timestamps:
            odom.append(Pose(), ts=ts)
        with pytest.raises(ValueError, match="finite"):
            preview._timing(path, {"odom": odom}, t0)


@pytest.mark.parametrize("timestamps", [(100.0, 110.0, 101.0), (109.0, 100.0, 110.0)])
def test_timing_fallback_covers_out_of_order_scans(
    tmp_path: Path, timestamps: tuple[float, ...], monkeypatch: pytest.MonkeyPatch
) -> None:
    # A placed first scan must not hide an unsampled minimum or maximum.
    monkeypatch.setattr(preview, "PREVIEW_FRAMES", 2)
    monkeypatch.setattr(preview, "PREVIEW_MAP_SCANS", 2)
    with SqliteStore(path=tmp_path / "lidar.db") as recording:
        lidar = recording.stream("lidar", PointCloud2)
        for ts in timestamps:
            lidar.append(cloud(ts, (0.0, 0.0, 0.3)), ts=ts)
        full = preview.build(recording)
        assert full is not None and "timing" in full
        fallback = preview.build(recording, max_bytes=len(json.dumps(full)) - 1)

    assert fallback is not None and "timing" not in fallback
    assert fallback["duration_s"] == 10.0
    assert [scan["t"] for scan in fallback["scans"]] == [ts - 100.0 for ts in timestamps[::2]]


def test_spatial_bounds_include_interior_poses_and_thumbnails() -> None:
    image = Image.from_numpy(np.zeros((8, 8, 3), np.uint8))
    odom = [(ts, Pose(), None) for ts in (102.0, 100.0, 103.0)]
    frames = [(ts, image, None) for ts in (103.0, 110.0, 102.0)]
    doc = preview.build(store(odom=odom, color_image=frames))

    assert doc is not None and doc["duration_s"] == 10.0
    assert [row[0] for row in doc["trajectory"]] == [2.0, 0.0, 3.0]
    assert [shot["t"] for shot in doc["camera"]] == [3.0, 10.0, 2.0]


def test_timing_aligns_out_of_order_sqlite_preview_bounds(tmp_path: Path) -> None:
    with SqliteStore(path=tmp_path / "out_of_order.db") as recording:
        lidar = recording.stream("lidar", PointCloud2)
        for ts in (101.0, 108.0, 102.0):
            lidar.append(cloud(ts, (0.0, 0.0, 0.3)), ts=ts)
        odom = recording.stream("odom", Pose)
        for step, ts in enumerate((101.0, 100.0, 104.0, 101.0)):
            odom.append(Pose(step, 0.0, 0.3), ts=ts)
        camera = recording.stream("front_camera", CompressedVideo)
        for ts in (110.0, 102.0, 101.0):
            camera.append(CompressedVideo(data=b"\x00\x00\x01\x09", format="h264"), ts=ts)
        doc = preview.build(recording)

    assert doc is not None and doc["duration_s"] == 10.0
    assert {
        kind: (stats["first_s"], stats["last_s"], stats["gaps"])
        for kind, stats in doc["timing"]["streams"].items()
    } == {
        "odom": (0.0, 4.0, [[1.0, 4.0]]),
        "lidar": (1.0, 8.0, [[2.0, 8.0]]),
        "camera": (1.0, 10.0, [[2.0, 10.0]]),
    }
    assert [scan["t"] for scan in doc["scans"]] == [1.0, 8.0, 2.0]
    assert [row[0] for row in doc["trajectory"]] == [1.0, 0.0, 4.0, 1.0]


def test_timing_camera_only_packets_without_decodable_thumbnails(tmp_path: Path) -> None:
    with SqliteStore(path=tmp_path / "camera_only.db") as recording:
        camera = recording.stream("front_camera", CompressedVideo)
        for ts in (110.0, 101.0, 100.0):
            camera.append(CompressedVideo(data=b"\x00\x00\x01\x09", format="h264"), ts=ts)
        doc = preview.build(recording)

    assert doc is not None and doc["duration_s"] == 10.0
    assert doc["streams"] == {"camera": {"name": "front_camera", "count": 3}}
    assert doc["camera"] == [] and doc["thumb"] is None
    assert doc["timing"]["streams"] == {
        "camera": {
            "first_s": 0.0,
            "last_s": 10.0,
            "span_s": 10.0,
            "max_gap_s": 9.0,
            "gaps": [[1.0, 10.0]],
            "gap_count": 1,
            "truncated": False,
        }
    }
