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

from __future__ import annotations

from math import inf, nextafter
from pathlib import Path
import tracemalloc
from typing import Any

import cv2
import numpy as np
import pytest

from dimos.memory.cli.dataset import open_store
from dimos.memory.codecs.jpeg import JpegCodec
from dimos.memory.codecs.json import JsonCodec
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.codecs.lz4 import Lz4Codec
from dimos.memory.store.mcap import InvalidMcapError, McapStore, _message_indexes
from dimos.memory.stream import Stream
from dimos.memory.type.observation import Observation
from dimos.memory.utils.time_window import RecordingWindow
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.std_msgs.String import String as LcmString
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage

mcap_writer = pytest.importorskip("mcap.writer", reason="mcap not installed")
mcap_reader = pytest.importorskip("mcap.reader", reason="mcap not installed")
mcap_stream = pytest.importorskip("mcap.stream_reader", reason="mcap not installed")


@pytest.mark.parametrize("explicit", [False, True])
def test_lcm_channel_decodes_from_native_metadata(tmp_path: Path, explicit: bool) -> None:
    path = tmp_path / "recording.mcap"
    expected = Imu(
        ts=12.5,
        frame_id="imu_link",
        angular_velocity=Vector3(1.0, 2.0, 3.0),
    )
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos", library="test")
        channel_id = writer.register_channel(
            topic="imu",
            message_encoding="lcm",
            schema_id=0,
            metadata={
                "dimos.payload_type": "dimos.msgs.sensor_msgs.Imu.Imu",
                "dimos.observation_time": "publish_time",
            },
        )
        writer.add_message(
            channel_id=channel_id,
            log_time=13_000_000_000,
            publish_time=12_500_000_000,
            data=expected.lcm_encode(),
        )
        writer.add_message(
            channel_id=channel_id,
            log_time=14_000_000_000,
            publish_time=11_500_000_000,
            data=Imu(ts=11.5, frame_id="earlier").lcm_encode(),
        )
        writer.finish()

    with McapStore(path=str(path), codecs={"imu": LcmCodec(Imu)} if explicit else None) as store:
        assert store.list_streams() == ["imu"]
        observation: Observation[Imu] = store.stream("imu").order_by("ts").first()
        assert observation.ts == 11.5
        assert observation.data.frame_id == "earlier"

        latest_observation: Observation[Imu] = store.stream("imu").order_by("ts", desc=True).first()
        assert latest_observation.ts == 12.5
        assert latest_observation.data.lcm_encode() == expected.lcm_encode()


@pytest.mark.parametrize("explicit", [False, True])
def test_wrapped_codec_decodes_from_native_metadata(tmp_path: Path, explicit: bool) -> None:
    path = tmp_path / "recording.mcap"
    expected = Imu(
        ts=12.5,
        frame_id="imu_link",
        angular_velocity=Vector3(1.0, 2.0, 3.0),
    )
    codec = Lz4Codec(LcmCodec(Imu))
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos", library="test")
        channel_id = writer.register_channel(
            topic="imu",
            message_encoding="lz4+lcm",
            schema_id=0,
            metadata={
                "dimos.payload_type": "dimos.msgs.sensor_msgs.Imu.Imu",
                "dimos.observation_time": "publish_time",
            },
        )
        writer.add_message(
            channel_id=channel_id,
            log_time=13_000_000_000,
            publish_time=12_500_000_000,
            data=codec.encode(expected),
        )
        writer.finish()

    with McapStore(path=str(path), codecs={"imu": codec} if explicit else None) as store:
        observation: Observation[Imu] = store.stream("imu").first()
        assert observation.ts == 12.5
        assert observation.data.lcm_encode() == expected.lcm_encode()


def test_recorder_channels_decode_from_their_metadata(tmp_path: Path) -> None:
    path = tmp_path / "recording.mcap"
    imu = Imu(ts=3.0, frame_id="imu_link", angular_velocity=Vector3(1.0, 2.0, 3.0))
    lz4 = Lz4Codec(LcmCodec(Imu))
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos", library="test")
        for topic, encoding, data in (
            ("imu", "lcm", imu.lcm_encode()),
            ("imu_lz4", "lz4+lcm", lz4.encode(imu)),
            ("outside", "lcm", imu.lcm_encode()),
        ):
            payload = "dimos.msgs.sensor_msgs.Imu.Imu" if topic != "outside" else "dimos.core.Imu"
            channel_id = writer.register_channel(
                topic=topic,
                message_encoding=encoding,
                schema_id=0,
                metadata={"dimos.payload_type": payload},
            )
            writer.add_message(channel_id=channel_id, log_time=1, publish_time=1, data=data)
        writer.finish()

    with McapStore(path=str(path)) as store:
        assert store.stream("imu").first().data.lcm_encode() == imu.lcm_encode()
        assert store.stream("imu_lz4").first().data.lcm_encode() == imu.lcm_encode()
        assert store.stream("outside").first().data == imu.lcm_encode()


@pytest.mark.parametrize("encoding", ["lcm", "lz4+lcm"])
def test_generated_lcm_channel_decodes_from_native_metadata(tmp_path, encoding):
    expected = LcmString("ready")
    path = tmp_path / "generated.mcap"
    payload_type = type(expected)
    codec = LcmCodec(payload_type)
    payload = Lz4Codec(codec).encode(expected) if encoding == "lz4+lcm" else codec.encode(expected)
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos")
        channel = writer.register_channel(
            topic="status",
            message_encoding=encoding,
            schema_id=0,
            metadata={
                "dimos.payload_type": f"{payload_type.__module__}.{payload_type.__qualname__}",
                "dimos.observation_time": "publish_time",
            },
        )
        writer.add_message(
            channel_id=channel,
            log_time=13_000_000_000,
            publish_time=12_500_000_000,
            data=payload,
        )
        writer.finish()

    with McapStore(path=str(path)) as store:
        observation = store.streams.status.first()
        assert observation.ts == 12.5
        assert type(observation.data) is payload_type
        assert observation.data.data == expected.data
        assert "raw bytes" not in store.summary()


# ros2msg definitions, each written once; a schema is its type plus the types it nests
_MSGDEFS = {
    "builtin_interfaces/Time": "int32 sec\nuint32 nanosec",
    "std_msgs/Header": "builtin_interfaces/Time stamp\nstring frame_id",
    "geometry_msgs/Vector3": "float64 x\nfloat64 y\nfloat64 z",
    "geometry_msgs/Point": "float64 x\nfloat64 y\nfloat64 z",
    "geometry_msgs/Quaternion": "float64 x\nfloat64 y\nfloat64 z\nfloat64 w",
    "geometry_msgs/Pose": "geometry_msgs/Point position\ngeometry_msgs/Quaternion orientation",
    "geometry_msgs/PoseWithCovariance": "geometry_msgs/Pose pose\nfloat64[36] covariance",
    "geometry_msgs/Twist": "geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular",
    "geometry_msgs/TwistWithCovariance": "geometry_msgs/Twist twist\nfloat64[36] covariance",
    "geometry_msgs/Transform": "geometry_msgs/Vector3 translation\ngeometry_msgs/Quaternion rotation",
    "geometry_msgs/TransformStamped": "std_msgs/Header header\nstring child_frame_id\n"
    "geometry_msgs/Transform transform",
    "sensor_msgs/PointField": "string name\nuint32 offset\nuint8 datatype\nuint32 count",
    "sensor_msgs/PointCloud2": "std_msgs/Header header\nuint32 height\nuint32 width\n"
    "sensor_msgs/PointField[] fields\nbool is_bigendian\nuint32 point_step\nuint32 row_step\n"
    "uint8[] data\nbool is_dense",
    "sensor_msgs/CompressedImage": "std_msgs/Header header\nstring format\nuint8[] data",
    "sensor_msgs/RegionOfInterest": "uint32 x_offset\nuint32 y_offset\nuint32 height\n"
    "uint32 width\nbool do_rectify",
    "sensor_msgs/CameraInfo": "std_msgs/Header header\nuint32 height\nuint32 width\n"
    "string distortion_model\nfloat64[] d\nfloat64[9] k\nfloat64[9] r\nfloat64[12] p\n"
    "uint32 binning_x\nuint32 binning_y\nsensor_msgs/RegionOfInterest roi",
    "tf2_msgs/TFMessage": "geometry_msgs/TransformStamped[] transforms",
    "std_msgs/UInt32": "uint32 data",
    "nav_msgs/Odometry": "std_msgs/Header header\nstring child_frame_id\n"
    "geometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist",
}


def _ros2_schema(name: str) -> str:
    """The ros2msg text of *name*: its definition, then every type it nests."""
    seen: list[str] = []

    def walk(t: str) -> None:
        for line in _MSGDEFS[t].splitlines():
            nested = line.split()[0].split("[")[0]
            if nested in _MSGDEFS and nested not in seen:
                seen.append(nested)
                walk(nested)

    walk(name)
    return _MSGDEFS[name] + "".join(f"\n{'=' * 80}\nMSG: {t}\n{_MSGDEFS[t]}" for t in seen)


def ros2_header(ts: float, frame: str) -> dict[str, Any]:
    return {"stamp": {"sec": int(ts), "nanosec": round(ts % 1 * 1e9)}, "frame_id": frame}


def ros2_cloud(ts: float, frame: str, *xyz: tuple[float, float, float]) -> dict[str, Any]:
    fields = [{"name": n, "offset": 4 * i, "datatype": 7, "count": 1} for i, n in enumerate("xyz")]
    return {
        "header": ros2_header(ts, frame),
        "height": 1,
        "width": len(xyz),
        "fields": fields,
        "is_bigendian": False,
        "point_step": 12,
        "row_step": 12 * len(xyz),
        "data": np.array(xyz, "<f4").tobytes(),
        "is_dense": True,
    }


def ros2_odom(ts: float, x: float, y: float) -> dict[str, Any]:
    zero = {"x": 0.0, "y": 0.0, "z": 0.0}
    pose = {"position": {"x": x, "y": y, "z": 0.3}, "orientation": {**zero, "w": 1.0}}
    return {
        "header": ros2_header(ts, "odom"),
        "child_frame_id": "base_link",
        "pose": {"pose": pose, "covariance": [0.0] * 36},
        "twist": {"twist": {"linear": zero, "angular": zero}, "covariance": [0.0] * 36},
    }


def ros2_tf(
    ts: float, parent: str, child: str, xyz: tuple[float, float, float], yaw: float
) -> dict[str, Any]:
    rotation = {"x": 0.0, "y": 0.0, "z": float(np.sin(yaw / 2)), "w": float(np.cos(yaw / 2))}
    translation = dict(zip("xyz", xyz, strict=True))
    return {
        "transforms": [
            {
                "header": ros2_header(ts, parent),
                "child_frame_id": child,
                "transform": {"translation": translation, "rotation": rotation},
            }
        ]
    }


def write_ros2_mcap(path: Path, messages: list[tuple[str, str, float, dict[str, Any]]]) -> None:
    """A ROS 2 recording: (topic, ros type, log time, message) rows, CDR-encoded."""
    ros2_writer = pytest.importorskip("mcap_ros2.writer", reason="mcap-ros2-support not installed")
    with path.open("wb") as output:
        writer = ros2_writer.Writer(output)
        schemas: dict[str, Any] = {}
        for topic, name, ts, msg in messages:
            if name not in schemas:
                package, kind = name.split("/")
                schemas[name] = writer.register_msgdef(f"{package}/msg/{kind}", _ros2_schema(name))
            writer.write_message(
                topic, schemas[name], msg, log_time=int(ts * 1e9), publish_time=int(ts * 1e9)
            )
        writer.finish()


def test_ros2_channels_decode_from_their_embedded_schema(tmp_path: Path) -> None:
    path = tmp_path / "ros2.mcap"
    jpeg = cv2.imencode(".jpg", np.full((8, 8, 3), 90, np.uint8))[1].tobytes()
    frame = {"header": ros2_header(3.0, "camera"), "format": "jpeg", "data": jpeg}
    write_ros2_mcap(
        path,
        [
            (
                "/tf",
                "tf2_msgs/TFMessage",
                1.0,
                ros2_tf(1.0, "odom", "lidar_link", (5, 0, 0.3), np.pi / 2),
            ),
            (
                "/livox/lidar",
                "sensor_msgs/PointCloud2",
                2.0,
                ros2_cloud(2.0, "lidar_link", (1, 2, 3), (4, 5, 6)),
            ),
            ("/camera/compressed", "sensor_msgs/CompressedImage", 3.0, frame),
        ],
    )

    with McapStore(path=str(path)) as store:
        assert store.list_streams() == ["camera_compressed", "livox_lidar", "tf"]
        cloud = store.streams.livox_lidar.first()
        assert cloud.ts == 2.0 and isinstance(cloud.data, PointCloud2)
        assert cloud.data.frame_id == "lidar_link"
        assert np.allclose(cloud.data.points_f32(), [[1, 2, 3], [4, 5, 6]])
        tf = store.streams.tf.first().data
        assert isinstance(tf, TFMessage)
        (t,) = tf.transforms
        assert (t.frame_id, t.child_frame_id) == ("odom", "lidar_link") and t.ts == 1.0
        assert np.allclose(
            [t.translation.x, t.translation.z, t.rotation.z], [5, 0.3, np.sin(np.pi / 4)]
        )
        image = store.streams.camera_compressed.first().data  # decoded, like a jpeg channel
        assert isinstance(image, Image) and image.data.shape == (8, 8, 3)


def test_ros2_camera_info_keeps_its_calibration(tmp_path: Path) -> None:
    path = tmp_path / "ros2.mcap"
    k = [730.9, 0.0, 901.4, 0.0, 729.2, 572.4, 0.0, 0.0, 1.0]
    d = [0.028, 0.007, -0.035, 0.013]
    p = [730.9, 0.0, 901.4, 0.0, 0.0, 729.2, 572.4, 0.0, 0.0, 0.0, 1.0, 0.0]
    roi = {"x_offset": 0, "y_offset": 0, "height": 0, "width": 0, "do_rectify": False}
    info = {
        "header": ros2_header(1.0, "front_camera_optical"),
        "height": 1080,
        "width": 1920,
        "distortion_model": "equidistant",
        "d": d,
        "k": k,
        "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "p": p,
        "binning_x": 0,
        "binning_y": 0,
        "roi": roi,
    }
    write_ros2_mcap(path, [("/front_camera_info", "sensor_msgs/CameraInfo", 1.0, info)])
    with McapStore(path=str(path)) as store:
        data = store.streams.front_camera_info.first().data
        assert isinstance(data, CameraInfo)
        assert (data.width, data.height, data.distortion_model) == (1920, 1080, "equidistant")
        assert np.allclose(data.K, k) and np.allclose(data.D, d) and np.allclose(data.P, p)


def test_ros2_unsigned_ints_keep_their_range(tmp_path: Path) -> None:
    path = tmp_path / "ros2.mcap"
    values = [0, 2**31 - 1, 2**31, 3_000_000_000, 2**32 - 1]
    write_ros2_mcap(
        path, [("/count", "std_msgs/UInt32", 1.0 + i, {"data": v}) for i, v in enumerate(values)]
    )
    with McapStore(path=str(path)) as store:
        assert [obs.data.data for obs in store.streams.count] == values


def test_ros2_topics_folding_to_one_name_stay_apart(tmp_path: Path) -> None:
    path = tmp_path / "ros2.mcap"
    write_ros2_mcap(
        path,
        [
            ("/cam/ir_left/count", "std_msgs/UInt32", 1.0, {"data": 1}),
            ("/cam/ir_left_count", "std_msgs/UInt32", 2.0, {"data": 2}),
            ("/cam/other", "std_msgs/UInt32", 3.0, {"data": 3}),
        ],
    )
    with McapStore(path=str(path)) as store:
        assert store.list_streams() == ["cam__ir_left__count", "cam__ir_left_count", "cam_other"]
        assert store.streams.cam__ir_left__count.first().data.data == 1
        assert store.streams.cam__ir_left_count.first().data.data == 2


def test_self_describing_jpeg_channel_decodes_without_a_codec_registry(tmp_path: Path) -> None:
    path = tmp_path / "recording.mcap"
    expected = Image(
        data=np.full((8, 8, 3), [20, 80, 140], dtype=np.uint8),
        format=ImageFormat.RGB,
        frame_id="camera",
        ts=12.5,
    )
    codec = JpegCodec()
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos", library="test")
        channel_id = writer.register_channel(
            topic="color_image",
            message_encoding="jpeg",
            schema_id=0,
            metadata={
                "dimos.payload_type": "dimos.msgs.sensor_msgs.Image.Image",
                "dimos.observation_time": "publish_time",
            },
        )
        writer.add_message(
            channel_id=channel_id,
            log_time=13_000_000_000,
            publish_time=12_500_000_000,
            data=codec.encode(expected),
        )
        writer.finish()

    with McapStore(path=str(path)) as store:
        observation: Observation[Image] = store.stream("color_image").first()
        decoded = observation.data
        assert observation.ts == 12.5
        assert decoded.frame_id == "camera"
        assert decoded.format is ImageFormat.RGB
        assert decoded.data.shape == expected.data.shape
        assert np.mean(np.abs(decoded.data.astype(float) - expected.data.astype(float))) < 5


def test_lcm_metadata_does_not_import_payload_module(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "untrusted.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos", library="test")
        channel_id = writer.register_channel(
            topic="untrusted",
            message_encoding="lcm",
            schema_id=0,
            metadata={"dimos.payload_type": "untrusted_module.Payload"},
        )
        writer.add_message(
            channel_id=channel_id,
            log_time=1,
            publish_time=1,
            data=b"raw payload",
        )
        writer.finish()

    def fail_import(name: str) -> None:
        raise AssertionError(f"artifact metadata imported {name!r}")

    monkeypatch.setattr("dimos.memory.codecs.base.importlib.import_module", fail_import)
    with McapStore(path=str(path)) as store:
        assert store.stream("untrusted").first().data == b"raw payload"


@pytest.mark.parametrize(
    ("encoding", "payload_type"),
    [
        ("lcm", "dimos.msgs.sensor_msgs.Imu.Other"),
        ("lcm", "dimos.msgs.raw.std_msgs.Unknown.Unknown"),
        ("lcm", "dimos_lcm.untrusted_module.Payload.Payload"),
        ("lz4+lcm", "untrusted_module.Payload"),
        ("pickle", "dimos.msgs.sensor_msgs.Imu.Imu"),
    ],
)
def test_unsupported_metadata_stays_raw(tmp_path, encoding, payload_type):
    path = tmp_path / "unknown.mcap"
    payload = (
        Lz4Codec(LcmCodec(LcmString)).encode(LcmString("untouched"))
        if encoding == "lz4+lcm"
        else b"untouched"
    )
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos")
        channel = writer.register_channel(
            topic="raw",
            message_encoding=encoding,
            schema_id=0,
            metadata={"dimos.payload_type": payload_type},
        )
        writer.add_message(channel_id=channel, log_time=1, publish_time=1, data=payload)
        writer.finish()
    with McapStore(path=str(path)) as store:
        assert store.streams.raw.first().data == payload
        assert "raw bytes" in store.summary()


@pytest.mark.parametrize(
    "operation", [lambda q: q.count(), lambda q: len(q.to_list())], ids=["count", "to_list"]
)
def test_near_warns_that_mcap_stores_no_poses(tmp_path, operation):
    path = tmp_path / "recording.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos")
        channel = writer.register_channel(
            topic="imu",
            message_encoding="lcm",
            schema_id=0,
            metadata={"dimos.payload_type": "dimos.msgs.sensor_msgs.Imu.Imu"},
        )
        writer.add_message(
            channel_id=channel, log_time=1, publish_time=1, data=Imu(ts=1.0).lcm_encode()
        )
        writer.finish()
    with McapStore(path=str(path)) as store:
        with pytest.warns(UserWarning, match="'imu' is read from MCAP.*no poses"):
            assert operation(store.streams.imu.near((0, 0, 0), 1.0)) == 0


def test_json_native_metadata_decodes_string(tmp_path):
    path = tmp_path / "events.mcap"
    value = String('{"ts":12.5,"event":"ready"}')
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos")
        channel = writer.register_channel(
            topic="events",
            message_encoding="json",
            schema_id=0,
            metadata={
                "dimos.payload_type": "dimos.msgs.std_msgs.String.String",
                "dimos.observation_time": "publish_time",
            },
        )
        writer.add_message(
            channel_id=channel,
            log_time=20_000_000_000,
            publish_time=12_500_000_000,
            data=JsonCodec().encode(value),
        )
        writer.finish()
    with McapStore(path=str(path)) as store:
        observation = store.streams.events.first()
        assert isinstance(observation.data, String)
        assert observation.data.data == value.data
        assert observation.ts == 12.5


@pytest.mark.parametrize("conflicting", [False, True])
def test_duplicate_channel_counts_or_conflict(tmp_path, conflicting):
    path = tmp_path / "duplicates.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos")
        for encoding in ["lcm", "json" if conflicting else "lcm"]:
            channel = writer.register_channel(
                topic="imu",
                message_encoding=encoding,
                schema_id=0,
                metadata={"dimos.payload_type": "dimos.msgs.sensor_msgs.Imu.Imu"},
            )
            writer.add_message(
                channel_id=channel, log_time=1, publish_time=1, data=Imu(ts=0).lcm_encode()
            )
        writer.finish()
    if conflicting:
        with pytest.raises(ValueError, match="conflicting channel definitions"):
            McapStore(path=str(path))
    else:
        with McapStore(path=str(path)) as store:
            assert store.streams.imu.count() == 2
            assert len(store.streams.imu.to_list()) == 2


@pytest.mark.parametrize("changed_field", [None, "name", "encoding", "data"])
def test_duplicate_channels_compare_schema_content(tmp_path, changed_field):
    path = tmp_path / "schemas.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start()
        for index in range(2):
            schema = {"name": "example", "encoding": "jsonschema", "data": b"{}"}
            if index == 1 and changed_field is not None:
                schema[changed_field] = b'{"type":"string"}' if changed_field == "data" else "other"
            schema_id = writer.register_schema(**schema)
            channel = writer.register_channel(
                topic="raw", message_encoding="custom", schema_id=schema_id
            )
            writer.add_message(
                channel_id=channel, log_time=index, publish_time=index, data=bytes([index])
            )
        writer.finish()
    if changed_field is not None:
        with pytest.raises(ValueError, match="conflicting channel definitions"):
            McapStore(path=str(path))
    else:
        with McapStore(path=str(path)) as store:
            assert store.streams.raw.count() == 2
            assert [observation.data for observation in store.streams.raw.to_list()] == [
                b"\x00",
                b"\x01",
            ]


@pytest.mark.parametrize("encoding", ["lcm", "lz4+lcm"])
def test_trusted_metadata_decodes_without_a_caller_codec(tmp_path, encoding):
    path = tmp_path / "native.mcap"
    expected = Imu(ts=2.5, frame_id="native")
    codec = LcmCodec(Imu)
    payload = Lz4Codec(codec).encode(expected) if encoding == "lz4+lcm" else codec.encode(expected)
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start()
        channel = writer.register_channel(
            topic="imu",
            message_encoding=encoding,
            schema_id=0,
            metadata={"dimos.payload_type": "dimos.msgs.sensor_msgs.Imu.Imu"},
        )
        writer.add_message(
            channel_id=channel,
            log_time=2_500_000_000,
            publish_time=2_500_000_000,
            data=payload,
        )
        writer.finish()
    with McapStore(path=str(path), decode_metadata=True) as store:
        observation = store.stream("imu").first()
        assert observation.ts == 2.5
        assert observation.data.lcm_encode() == expected.lcm_encode()


def test_explicit_codec_takes_precedence_over_metadata(tmp_path):
    path = tmp_path / "override.mcap"
    expected = Imu(ts=1, frame_id="explicit")
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start()
        channel = writer.register_channel(
            topic="imu",
            message_encoding="lcm",
            schema_id=0,
            metadata={"dimos.payload_type": "not_installed.Payload"},
        )
        writer.add_message(
            channel_id=channel,
            log_time=1_000_000_000,
            publish_time=1_000_000_000,
            data=expected.lcm_encode(),
        )
        writer.finish()
    with McapStore(path=str(path), codecs={"imu": LcmCodec(Imu)}, decode_metadata=True) as store:
        assert store.stream("imu").first().data.lcm_encode() == expected.lcm_encode()


def test_a_name_two_topics_fold_to_fails_only_when_read(tmp_path):
    path = tmp_path / "clash.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start()
        for topic in ("rt/camera_info", "camera_info", "imu"):
            channel = writer.register_channel(topic=topic, message_encoding="cdr", schema_id=0)
            writer.add_message(channel_id=channel, log_time=1, publish_time=1, data=b"\0")
        writer.finish()
    with McapStore(path=str(path)) as store:
        assert store.list_streams() == ["imu"]
        assert store.stream("imu").count() == 1
        with pytest.raises(ValueError, match="pass streams="):
            store.stream("camera_info")


def test_unclosed_mcap_is_rejected(tmp_path: Path) -> None:
    path = tmp_path / "recording.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start()
        channel = writer.register_channel(topic="raw", message_encoding="custom", schema_id=0)
        writer.add_message(channel_id=channel, log_time=1, publish_time=1, data=b"\0" * 64)
        writer.finish()
    recording = path.read_bytes()
    path.write_bytes(recording[: len(recording) * 2 // 3])

    with pytest.raises(InvalidMcapError, match="has no index"):
        McapStore(path=str(path))


def test_lcm_channel_typed_by_its_schema_name(tmp_path: Path) -> None:
    """The R1's recorder names an LCM channel's type as its schema (``sensor_msgs.CompressedImage``)
    and nothing else; a compressed frame comes back as an Image, as the jpeg channels do."""
    path = tmp_path / "r1.mcap"
    picture = np.full((8, 8, 3), [20, 80, 140], dtype=np.uint8)
    frame = CompressedImage(data=cv2.imencode(".jpg", picture)[1].tobytes(), format="jpeg", ts=3.0)
    imu = Imu(ts=3.0, frame_id="imu_link", angular_velocity=Vector3(1.0, 2.0, 3.0))
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="", library="test")
        for topic, schema, data in (
            ("/head_left_color", "sensor_msgs.CompressedImage", frame.lcm_encode()),
            ("/imu", "sensor_msgs.Imu", imu.lcm_encode()),
            ("/custom", "my_pkg.Thing", b"\x00"),
        ):
            schema_id = writer.register_schema(name=schema, encoding="lcm", data=b"")
            channel_id = writer.register_channel(
                topic=topic, message_encoding="lcm", schema_id=schema_id
            )
            writer.add_message(channel_id=channel_id, log_time=1, publish_time=1, data=data)
        writer.finish()

    with McapStore(path=str(path)) as store:
        image = store.stream("head_left_color").first().data
        assert isinstance(image, Image) and image.shape[:2] == (8, 8)
        assert store.stream("imu").first().data.lcm_encode() == imu.lcm_encode()
        assert store.stream("custom").first().data == b"\x00"


def test_size_leaves_out_a_channel_record_between_messages(tmp_path: Path) -> None:
    path = tmp_path / "interleaved.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start(profile="dimos")
        for topic in ("first", "second"):
            channel_id = writer.register_channel(
                topic=topic, message_encoding="pickle", schema_id=0, metadata={}
            )
            writer.add_message(channel_id=channel_id, log_time=1, publish_time=1, data=b"xyz")
        writer.finish()

    with McapStore(path=str(path)) as store:
        assert store.stream("first").size_bytes() == 3
        assert store.stream("second").size_bytes() == 3


def _write_ticks(
    path: Path, times: list[tuple[int, int]], metadata: dict[str, str], *, indexed: bool = True
) -> None:
    """A codecless ``ticks`` channel with one message per (log time, publish time), in ns."""
    with path.open("wb") as output:
        indexes = mcap_writer.IndexType.ALL if indexed else mcap_writer.IndexType.NONE
        writer = mcap_writer.Writer(output, index_types=indexes)
        writer.start(profile="dimos", library="test")
        channel_id = writer.register_channel(
            topic="ticks", message_encoding="raw", schema_id=0, metadata=metadata
        )
        for log_time, publish_time in times:
            writer.add_message(
                channel_id=channel_id, log_time=log_time, publish_time=publish_time, data=b"tick"
            )
        writer.finish()


def test_truncated_message_index(tmp_path: Path, mocker: Any) -> None:
    path = tmp_path / "ticks.mcap"
    _write_ticks(path, [(1, 1)], {})
    with path.open("r+b") as source:
        chunk = mcap_reader.make_reader(source).get_summary().chunk_indexes[0]
        start = min(chunk.message_index_offsets.values())
        source.truncate(start + chunk.message_index_length - 1)
        read = mocker.spy(source, "read")
        with pytest.raises(InvalidMcapError, match="message index"):
            list(_message_indexes(source, chunk))
        read.assert_not_called()


@pytest.mark.parametrize("epoch", [100, 1_780_000_000])
@pytest.mark.parametrize("publish", [False, True], ids=["log", "publish"])
@pytest.mark.parametrize("indexed", [True, False], ids=["indexed", "unindexed"])
def test_adjacent_windows_keep_exact_mcap_boundaries(
    tmp_path: Path, epoch: int, publish: bool, indexed: bool
) -> None:
    path = tmp_path / "windows.mcap"
    metadata = {"dimos.observation_time": "publish_time"} if publish else {}
    times = [epoch * 10**9 + ns for ns in (0, 125_000_000, 250_000_000, 1_500_000_000)]
    pairs = (
        [(log_time_ns, time_ns) for log_time_ns, time_ns in enumerate(times)]
        if publish
        else [(time_ns, publish_time_ns) for publish_time_ns, time_ns in enumerate(times)]
    )
    _write_ticks(path, pairs, metadata, indexed=indexed)

    with McapStore(path=str(path)) as store:
        ticks: Stream[bytes] = store.stream("ticks")
        earlier = RecordingWindow.from_store(store, 0.0, 0.25).apply(ticks)
        later = RecordingWindow.from_store(store, 0.25, 1.25).apply(ticks)
        assert [obs.id for obs in earlier.order_by("id", desc=True)] == [1, 0]
        assert [obs.id for obs in later] == [2]


def test_publish_sort_keeps_rounded_ties_and_neighboring_floats(tmp_path: Path) -> None:
    path = tmp_path / "neighbors.mcap"
    boundary_ns = 1_780_000_000_250_000_000
    # The first two publish times round to the same float, so log order breaks the tie.
    times = [
        (log_time_ns, boundary_ns + offset) for log_time_ns, offset in enumerate((1, 0, -238, 238))
    ]
    _write_ticks(path, times, {"dimos.observation_time": "publish_time"})

    with McapStore(path=str(path)) as store:
        ticks: Stream[bytes] = store.stream("ticks")
        boundary = 1_780_000_000.25
        assert [(obs.id, obs.ts) for obs in ticks.order_by("ts")] == [
            (2, nextafter(boundary, -inf)),
            (0, boundary),
            (1, boundary),
            (3, nextafter(boundary, inf)),
        ]


@pytest.mark.parametrize(
    "options",
    [
        {"use_chunking": False},
        {"index_types": mcap_writer.IndexType.CHUNK},
        {"index_types": mcap_writer.IndexType.MESSAGE},
    ],
)
def test_ticks_without_message_indexes(tmp_path: Path, options: dict[str, Any]) -> None:
    path = tmp_path / "ticks.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output, chunk_size=100, **options)
        writer.start(profile="dimos", library="test")
        ticks_ch = writer.register_channel(topic="ticks", message_encoding="raw", schema_id=0)
        other_ch = writer.register_channel(topic="other", message_encoding="raw", schema_id=0)
        for channel_id, second, payload in (
            (ticks_ch, 6, b"6a"),
            (other_ch, 2, b"other"),
            (ticks_ch, 1, b"1a"),
            (ticks_ch, 6, b"6b"),
            (ticks_ch, 1, b"1b"),
            (ticks_ch, 2, b"2a"),
            (ticks_ch, 2, b"2b"),
        ):
            writer.add_message(
                channel_id=channel_id, log_time=second * 10**9, publish_time=0, data=payload
            )
        writer.finish()

    with McapStore(path=str(path)) as store:
        ticks = store.stream("ticks")
        expected_rev = [
            (5, 6.0, b"6b"),
            (4, 6.0, b"6a"),
            (3, 2.0, b"2b"),
            (2, 2.0, b"2a"),
            (1, 1.0, b"1b"),
            (0, 1.0, b"1a"),
        ]
        assert [
            (obs.id, obs.ts, obs.data) for obs in ticks.order_by("id", desc=True)
        ] == expected_rev
        first, last = ticks.first(), ticks.last()
        assert (first.id, first.ts, first.data) == (0, 1.0, b"1a")
        assert (last.id, last.ts, last.data) == (5, 6.0, b"6b")
        assert [
            (obs.id, obs.ts, obs.data) for obs in ticks.order_by("id", desc=True).offset(2).limit(2)
        ] == expected_rev[2:4]
        assert ticks.limit(0).to_list() == []
        newest = ticks.before(4).last()
        assert (newest.id, newest.ts, newest.data) == (3, 2.0, b"2b")
        matches = ticks.filter(lambda obs: obs.data.endswith(b"b")).offset(1).limit(1)
        assert [(obs.id, obs.data) for obs in matches] == [(3, b"2b")]
        assert ticks.size_bytes() == 12


@pytest.mark.parametrize("indexed", [True, False])
def test_publish_time_ties_keep_log_order(tmp_path: Path, indexed: bool) -> None:
    path = tmp_path / "publish.mcap"
    with path.open("wb") as output:
        indexes = mcap_writer.IndexType.ALL if indexed else mcap_writer.IndexType.CHUNK
        writer = mcap_writer.Writer(output, index_types=indexes, chunk_size=80)
        writer.start(profile="dimos", library="test")
        channel = writer.register_channel(
            topic="pub",
            message_encoding="raw",
            schema_id=0,
            metadata={"dimos.observation_time": "publish_time"},
        )
        for log_s, pub_s, data in ((3, 2, b"a"), (1, 5, b"b"), (2, 2, b"c"), (4, 1, b"b")):
            writer.add_message(channel, log_s * 10**9, data, pub_s * 10**9)
        writer.finish()

    with McapStore(path=str(path)) as store:
        pub = store.stream("pub")
        for desc in (False, True):
            middle = pub.order_by("ts", desc=desc).offset(1).limit(2)
            assert [(obs.id, obs.ts, obs.data) for obs in middle] == [
                (1, 2.0, b"c"),
                (2, 2.0, b"a"),
            ]
        last = pub.last()
        assert (last.id, last.ts, last.data) == (0, 5.0, b"b")

        def first_per_payload(offset: int, limit: int) -> list[int]:
            seen: set[bytes] = set()

            def unseen(obs: Observation[bytes]) -> bool:
                if obs.data in seen:
                    return False
                seen.add(obs.data)
                return True

            page = pub.filter(unseen).order_by("ts").offset(offset).limit(limit)
            return [obs.id for obs in page]

        assert first_per_payload(0, 3) == [1, 2, 0]
        assert [first_per_payload(index, 1)[0] for index in range(3)] == [1, 2, 0]


@pytest.mark.parametrize(
    ("options", "query"),
    [
        ({"use_chunking": False}, "offset"),
        ({"index_types": mcap_writer.IndexType.CHUNK}, "predicate"),
        ({"index_types": mcap_writer.IndexType.MESSAGE}, "window"),
        ({}, "publish"),
        ({}, "overlap"),
    ],
)
def test_one_row_does_not_retain_the_recording(
    tmp_path: Path, options: dict[str, Any], query: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "frames.mcap"
    total, width = 96, 32 * 1024
    metadata = {"dimos.observation_time": "publish_time"} if query == "publish" else {}
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output, chunk_size=4 * width, **options)
        writer.start()
        channel = writer.register_channel("frames", "raw", 0, metadata=metadata)
        for index in range(total):
            # Interleave four rows per chunk so a naive replay reopens every chunk per row.
            log_time = index // 4 + index % 4 * (total // 4) if query == "overlap" else index
            writer.add_message(channel, log_time, bytes([index]) * width, total - index)
        writer.finish()

    reads = 0
    read = mcap_reader.Message.read

    def counted(source: Any, length: int) -> Any:
        nonlocal reads
        reads += 1
        return read(source, length)

    monkeypatch.setattr(mcap_reader.Message, "read", staticmethod(counted))
    with McapStore(path=str(path)) as store:
        frames = store.stream("frames")
        if query in ("predicate", "overlap"):
            page = frames.filter(lambda obs: obs.data[0] == total - 1)
        elif query == "window":
            page = frames.after((total - 2) / 1e9)
        elif query == "publish":
            page = frames.order_by("ts", desc=True).offset(total - 1)
        else:
            page = frames.offset(total - 1)
        tracemalloc.start()
        try:
            result = page.first()
            _, peak = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
    assert (result.id, result.data) == (total - 1, bytes([total - 1]) * width)
    assert peak < total * width // 2, peak
    assert reads <= 3 * total


def test_paused_publish_time_readers_release_unrelated_payloads(tmp_path: Path) -> None:
    path = tmp_path / "mixed.mcap"
    topics = ("left", "right")
    frame_size = 2 * 1024 * 1024
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output, chunk_size=2 * frame_size)
        writer.start()
        image = writer.register_channel("image", "raw", 0)
        writer.add_message(image, 5 * 10**9, bytes(frame_size), 0)
        for topic in topics:
            channel = writer.register_channel(
                topic, "raw", 0, metadata={"dimos.observation_time": "publish_time"}
            )
            writer.add_message(channel, 6 * 10**9, topic.encode(), 10**9)
        writer.finish()

    with McapStore(path=str(path)) as store:
        readers = [iter(store.stream(topic).before(2).order_by("ts")) for topic in topics]
        tracemalloc.start()
        try:
            assert [next(reader).data for reader in readers] == [b"left", b"right"]
            live = tracemalloc.get_traced_memory()[0]
        finally:
            tracemalloc.stop()
            for reader in readers:
                reader.close()
        assert live < frame_size, live


@pytest.mark.parametrize(
    "options",
    [
        {},
        {"index_types": mcap_writer.IndexType.CHUNK},
        {"use_chunking": False, "enable_data_crcs": True},
        {"enable_crcs": False, "enable_data_crcs": True},
    ],
)
def test_first_rejects_crc_damaged_payload(
    tmp_path: Path, options: dict[str, Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "damaged.mcap"
    payload = b"recorded frame"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output, compression=mcap_writer.CompressionType.NONE, **options)
        writer.start()
        channel = writer.register_channel("frames", "raw", 0)
        writer.add_message(channel, 1, payload, 1)
        writer.add_message(channel, 2, b"later", 2)
        writer.finish()
    # Count full data checks separately from summary and chunk checks.
    with path.open("rb") as source:
        data_crc = next(
            record.data_section_crc
            for record in mcap_stream.StreamReader(source, emit_chunks=True).records
            if isinstance(record, mcap_stream.DataEnd)
        )
    passes = 0
    checksum = mcap_stream.ReadDataStream.checksum

    def counted(stream: Any) -> int:
        nonlocal passes
        actual = checksum(stream)
        if data_crc and actual == data_crc:
            passes += 1
        return actual

    monkeypatch.setattr(mcap_stream.ReadDataStream, "checksum", counted)
    with open_store(path) as store:
        assert passes == int(options.get("enable_data_crcs", False))
        assert store.stream("frames").first().data == payload
        assert store.stream("frames").size_bytes() == len(payload) + len(b"later")
        assert passes == int(options.get("enable_data_crcs", False))
    recording = path.read_bytes()
    assert recording.count(payload) == 1
    path.write_bytes(recording.replace(payload, b"Recorded frame"))
    with pytest.raises(InvalidMcapError, match="(?i)crc"), McapStore(path=str(path)) as store:
        store.stream("frames").first()


@pytest.mark.parametrize(
    "options", [{}, {"use_chunking": False}, {"index_types": mcap_writer.IndexType.CHUNK}]
)
def test_reverse_predicate_and_replaced_recording(tmp_path: Path, options: dict[str, Any]) -> None:
    path = tmp_path / "left.mcap"
    replacement = tmp_path / "right.mcap"
    for target in (path, replacement):
        with target.open("wb") as output:
            writer = mcap_writer.Writer(output, **options)
            writer.start()
            channel = writer.register_channel(target.stem, "raw", 0)
            for second in (1, 5):
                writer.add_message(channel, second * 10**9, target.stem.encode(), 0)
            writer.finish()

    with McapStore(path=str(path)) as store:
        stream = store.stream("left")
        seen: set[bytes] = set()

        def unseen(obs: Observation[bytes]) -> bool:
            if obs.data in seen:
                return False
            seen.add(obs.data)
            return True

        assert stream.filter(unseen).before(4.0).last().id == 0
        seen.clear()
        assert stream.filter(unseen).last().id == 0
        replacement.replace(path)
        with pytest.raises(InvalidMcapError, match="changed"):
            stream.first()


def test_gap_filter_can_keep_the_frame_before_the_gap(tmp_path: Path) -> None:
    path = tmp_path / "gap.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output, use_chunking=False)
        writer.start()
        channel = writer.register_channel("frames", "raw", 0)
        writer.add_message(channel, 10**9, b"before", 0)
        writer.add_message(channel, 5 * 10**9, b"after", 0)
        writer.finish()
    previous: list[Observation[bytes]] = []

    def follows_gap(obs: Observation[bytes]) -> bool:
        if previous and obs.ts - previous[0].ts > 2:
            return True
        previous[:] = [obs]
        return False

    with McapStore(path=str(path)) as store:
        after = store.stream("frames").filter(follows_gap).first()
        assert after.data == b"after"
        assert previous[0].data == b"before"


def test_changed_summary_topic_fails_crc(tmp_path: Path) -> None:
    path = tmp_path / "summary.mcap"
    _write_ticks(path, [(1, 1)], {})
    before, topic, after = path.read_bytes().rpartition(b"ticks")
    assert topic
    path.write_bytes(before + b"tocks" + after)
    with pytest.raises(InvalidMcapError, match="(?i)crc"):
        McapStore(path=str(path))


def test_relative_recording_stays_bound_to_its_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    other = tmp_path / "other"
    other.mkdir()
    _write_ticks(tmp_path / "ticks.mcap", [(10**9, 0)], {})
    _write_ticks(other / "ticks.mcap", [(2 * 10**9, 0)], {})
    frames = other / "frames"
    frames.mkdir()
    (tmp_path / "current").symlink_to(frames, target_is_directory=True)
    monkeypatch.chdir(tmp_path)
    with McapStore(path="ticks.mcap") as store, McapStore(path="current/../ticks.mcap") as linked:
        monkeypatch.chdir(other)
        assert store.stream("ticks").first().ts == 1.0
        assert linked.stream("ticks").first().ts == 2.0


@pytest.mark.parametrize("topic", ["ticks", "silent", "ordered"])
def test_time_bound_stops_the_read_of_a_log_time_channel(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, topic: str
) -> None:
    path = tmp_path / "long.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output, chunk_size=1024)
        writer.start()
        channel = writer.register_channel("ordered" if topic == "ordered" else "ticks", "raw", 0)
        writer.register_channel("silent", "raw", 0)
        # The unordered recording has overlapping chunks [5, 11] and [10, 14].
        seconds = range(50) if topic == "ordered" else (*range(10), 11, 10, *range(12, 50))
        for second in seconds:
            data = bytes(1024) if second in (4, 11, 14, 44, 47) else b"tick"
            writer.add_message(channel, second * 10**9, data, second * 10**9)
        writer.finish()

    expanded: list[int] = []
    expand = mcap_stream.get_chunk_data_stream

    def counted(chunk: Any, *args: Any, **kwargs: Any) -> Any:
        expanded.append(chunk.message_start_time)
        return expand(chunk, *args, **kwargs)

    monkeypatch.setattr(mcap_stream, "get_chunk_data_stream", counted)
    read: list[int] = []  # log time of every message the mcap reader hands out
    iter_messages = mcap_reader.SeekingReader.iter_messages

    def recording(reader: Any, *args: Any, **kwargs: Any) -> Any:
        for item in iter_messages(reader, *args, **kwargs):
            read.append(item[2].log_time)
            yield item

    monkeypatch.setattr(mcap_reader.SeekingReader, "iter_messages", recording)

    with McapStore(path=str(path)) as store:
        ticks: Stream[bytes] = store.stream(topic)
        if topic == "silent":
            with pytest.raises(LookupError):
                ticks.first()
            assert expanded == []
            return

        newest = ticks.time_range(-inf, 46.0).last()
        assert (newest.id, newest.ts) == (46, 46.0)
        assert expanded == [45 * 10**9]
        if topic == "ordered":
            return
        expanded.clear()

        window = [(obs.id, obs.ts) for obs in ticks.time_range(-inf, 3.0)]
        assert window == [(0, 0.0), (1, 1.0), (2, 2.0), (3, 3.0)]
        assert [obs.ts for obs in ticks.before(3.0)] == [0.0, 1.0, 2.0]
        assert expanded == [0, 0]
        assert max(read) == 3 * 10**9

        # Reverse reads keep the original log ids, even when the window includes an overlap.
        newest = ticks.time_range(-inf, 3.0).last()
        assert (newest.id, newest.ts) == (3, 3.0)
        expanded.clear()
        newest = ticks.before(12.0).last()
        assert (newest.id, newest.ts) == (11, 11.0)
        assert expanded == [5 * 10**9]


def test_time_bound_keeps_matches_that_round_onto_it(tmp_path: Path) -> None:
    path = tmp_path / "epoch.mcap"
    base = 1_780_097_576_471_363_500
    _write_ticks(path, [(base + step * 50, 0) for step in range(-8, 9)], {})
    bound = 1_780_097_576.4713635

    with McapStore(path=str(path)) as store:
        ticks: Stream[bytes] = store.stream("ticks")
        # The bound is about 44 ns above base, with floats about 238 ns apart.
        # Offsets -50 through +150 ns round to it, but +200 ns rounds above it.
        whole = [obs.id for obs in ticks if obs.ts <= bound]
        assert whole == list(range(12))
        assert [obs.id for obs in ticks.time_range(-inf, bound)] == whole
        assert [obs.id for obs in ticks.time_range(bound, bound)] == list(range(7, 12))


def test_time_bound_reads_a_publish_time_channel_whole(tmp_path: Path) -> None:
    path = tmp_path / "late.mcap"
    # The last message was published inside the window and logged after one outside it.
    _write_ticks(
        path,
        [(1 * 10**9, 1 * 10**9), (5 * 10**9, 5 * 10**9), (6 * 10**9, 2 * 10**9)],
        {"dimos.observation_time": "publish_time"},
    )

    with McapStore(path=str(path)) as store:
        ticks: Stream[bytes] = store.stream("ticks")
        assert [obs.ts for obs in ticks.time_range(-inf, 3.0)] == [1.0, 2.0]


@pytest.mark.parametrize("publish", [False, True], ids=["log", "publish"])
@pytest.mark.parametrize("indexed", [True, False], ids=["indexed", "unindexed"])
def test_stream_with_ticks_keeps_exact_epoch_bounds_and_log_order(
    tmp_path: Path, publish: bool, indexed: bool
) -> None:
    path = tmp_path / "ticks_ns.mcap"
    boundary_ns = 1_780_000_000_250_000_000
    metadata = {"dimos.observation_time": "publish_time"} if publish else {}
    offsets = (0, 1, -1, 0) if publish else (-1, 0, 0, 1)
    pairs = (
        [(index, boundary_ns + offset) for index, offset in enumerate(offsets)]
        if publish
        else [(boundary_ns + offset, 0) for offset in offsets]
    )
    _write_ticks(path, pairs, metadata, indexed=indexed)

    with McapStore(path=str(path)) as store:
        exact = [
            (tick, obs.id)
            for tick, obs in store._stream_with_ticks("ticks", boundary_ns, boundary_ns)
        ]
        up_to = [
            (tick, obs.id) for tick, obs in store._stream_with_ticks("ticks", None, boundary_ns)
        ]
        if publish:
            assert exact == [(boundary_ns, 0), (boundary_ns, 3)]
            assert up_to == [(boundary_ns, 0), (boundary_ns - 1, 2), (boundary_ns, 3)]
        else:
            assert exact == [(boundary_ns, 1), (boundary_ns, 2)]
            assert up_to == [(boundary_ns - 1, 0), (boundary_ns, 1), (boundary_ns, 2)]
