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

from collections.abc import Generator
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.pubsub.impl.rospubsub import DimosROS, ROSTopic
from dimos.protocol.pubsub.impl.rospubsub_conversion import dimos_to_ros, ros_to_dimos

# Add msg_name to LCM PointStamped for testing nested message conversion
PointStamped.msg_name = "geometry_msgs.PointStamped"
from dimos.utils.testing.collector import CallbackCollector
from dimos.utils.testing.replay import TimedSensorReplay


class _RosFields(SimpleNamespace):
    def get_fields_and_field_types(self) -> dict[str, str]:
        return dict.fromkeys(vars(self), "")


def test_imu_conversion() -> None:
    imu = _RosFields(
        header=_RosFields(stamp=_RosFields(sec=77, nanosec=250_000_000), frame_id="sensor"),
        orientation_covariance=np.zeros(9),
    )
    imu.orientation_covariance[3] = 1.25
    result = ros_to_dimos(imu, Imu)
    assert isinstance(result, Imu)
    assert (result.frame_id, result.ts, result.orientation_covariance[3]) == ("sensor", 77.25, 1.25)


def test_video_timestamp() -> None:
    class RosVideo(_RosFields):
        def __init__(self) -> None:
            super().__init__(timestamp=_RosFields(sec=0, nanosec=0), data=b"")

    video = CompressedVideo(b"\x00\x00\x00\x01\x09\xf0", ts=12.25)
    ros = dimos_to_ros(video, RosVideo)
    assert isinstance(ros, RosVideo)
    assert ros.timestamp.nanosec == 250_000_000
    result = ros_to_dimos(ros, CompressedVideo)
    assert isinstance(result, CompressedVideo)
    assert result.ts == video.ts


def test_pose_array_positions() -> None:
    class Pose(_RosFields):
        __module__ = "geometry_msgs.msg"

    poses = [Pose(position=_RosFields(x=x)) for x in (1.0, 4.0)]
    result = ros_to_dimos(_RosFields(poses=poses), PoseArray)
    assert isinstance(result, PoseArray)
    assert result.positions().tolist() == [[1.0, 0.0, 0.0], [4.0, 0.0, 0.0]]


def test_transform_sequence_conversion(monkeypatch: pytest.MonkeyPatch) -> None:
    class TransformStamped(_RosFields):
        __module__ = "geometry_msgs.msg"

        def __init__(self) -> None:
            super().__init__(
                header=_RosFields(stamp=_RosFields(sec=0, nanosec=0), frame_id=""),
                transform=_RosFields(translation=_RosFields(x=0.0)),
            )

    class RosTF(_RosFields):
        def __init__(self) -> None:
            super().__init__(transforms=[])

        def get_fields_and_field_types(self) -> dict[str, str]:
            return {"transforms": "sequence<geometry_msgs/TransformStamped>"}

    monkeypatch.setitem(
        sys.modules, "geometry_msgs.msg", SimpleNamespace(TransformStamped=TransformStamped)
    )
    original = TFMessage(
        Transform(Vector3(1), frame_id="map", ts=2.5),
        Transform(Vector3(3), frame_id="base", ts=4.5),
    )
    ros = dimos_to_ros(original, RosTF)
    assert isinstance(ros, RosTF)
    assert ros.transforms[0].transform.translation.x == 1.0
    result = ros_to_dimos(ros, TFMessage)
    assert isinstance(result, TFMessage)
    assert [(t.frame_id, t.ts, t.translation.x) for t in result] == [
        ("map", 2.5, 1.0),
        ("base", 4.5, 3.0),
    ]


def ros_node():
    ros = DimosROS()
    ros.start()
    try:
        yield ros
    finally:
        ros.stop()


@pytest.fixture()
def publisher() -> Generator[DimosROS, None, None]:
    yield from ros_node()


@pytest.fixture()
def subscriber() -> Generator[DimosROS, None, None]:
    yield from ros_node()


@pytest.mark.skipif_no_ros
def test_basic_conversion(publisher, subscriber):
    """Test Vector3 publish/subscribe through ROS.

    Simple flat dimos.msgs type with no nesting (just x/y/z floats).
    """
    topic = ROSTopic("/test_ros_topic", Vector3)
    collector = CallbackCollector(1)

    subscriber.subscribe(topic, collector)
    publisher.publish(topic, Vector3(1.0, 2.0, 3.0))

    collector.wait()
    assert len(collector.results) == 1
    msg = collector.results[0][0]
    assert msg.x == 1.0
    assert msg.y == 2.0
    assert msg.z == 3.0


@pytest.mark.skipif_no_ros
@pytest.mark.self_hosted
def test_pointcloud2_pubsub(publisher, subscriber):
    """Test PointCloud2 publish/subscribe through ROS.

    COMPLEX_TYPE - has non-standard attributes (numpy arrays, custom accessors)
    that can't be treated like a standard message with direct field copy.
    Uses LCM encode/decode roundtrip to properly convert internal representation.
    """
    # Load real lidar data from replay (5 seconds in)
    replay = TimedSensorReplay("go2_bigoffice/lidar")
    original = replay.find_closest_seek(5.0)

    assert original is not None, "Failed to load lidar data from replay"
    assert len(original) > 0, "Loaded empty pointcloud"

    topic = ROSTopic("/test_pointcloud2", PointCloud2)
    collector = CallbackCollector(1, timeout=5.0)

    subscriber.subscribe(topic, collector)
    publisher.publish(topic, original)

    collector.wait()
    assert len(collector.results) == 1

    converted = collector.results[0][0]

    # Verify point cloud data is preserved
    original_points, _ = original.as_numpy()
    converted_points, _ = converted.as_numpy()

    assert len(original_points) == len(converted_points), (
        f"Point count mismatch: {len(original_points)} vs {len(converted_points)}"
    )

    np.testing.assert_allclose(
        original_points,
        converted_points,
        rtol=1e-5,
        atol=1e-5,
        err_msg="Points don't match after ROS pubsub roundtrip",
    )

    # Verify frame_id is preserved
    assert converted.frame_id == original.frame_id

    # Verify timestamp is preserved (within 1ms tolerance)
    assert abs(original.ts - converted.ts) < 0.001


@pytest.mark.skipif_no_ros
def test_pointcloud2_empty_pubsub(publisher, subscriber):
    """Test empty PointCloud2 publish/subscribe.

    Edge case for COMPLEX_TYPE with zero points.
    """
    original = PointCloud2.from_numpy(
        np.array([]).reshape(0, 3),
        frame_id="empty_frame",
        timestamp=1234567890.0,
    )

    topic = ROSTopic("/test_empty_pointcloud", PointCloud2)
    collector = CallbackCollector(1)

    subscriber.subscribe(topic, collector)
    publisher.publish(topic, original)

    collector.wait()
    assert len(collector.results) == 1
    assert len(collector.results[0][0]) == 0


@pytest.mark.skipif_no_ros
def test_posestamped_pubsub(publisher, subscriber):
    """Test PoseStamped publish/subscribe through ROS.

    COMPLEX_TYPE with custom dimos.msgs implementation and nested messages
    (Header, Pose containing Point and Quaternion). Uses LCM roundtrip.
    """
    original = PoseStamped(
        ts=1234567890.123456,
        frame_id="base_link",
        position=[1.0, 2.0, 3.0],
        orientation=[0.0, 0.0, 0.7071068, 0.7071068],  # 90 degree yaw
    )

    topic = ROSTopic("/test_posestamped", PoseStamped)
    collector = CallbackCollector(1)

    subscriber.subscribe(topic, collector)
    publisher.publish(topic, original)

    collector.wait()
    assert len(collector.results) == 1

    converted = collector.results[0][0]

    # Verify all fields preserved
    assert converted.frame_id == original.frame_id
    assert abs(converted.ts - original.ts) < 0.001  # 1ms tolerance
    assert converted.x == original.x
    assert converted.y == original.y
    assert converted.z == original.z
    np.testing.assert_allclose(converted.orientation.z, original.orientation.z, rtol=1e-5)
    np.testing.assert_allclose(converted.orientation.w, original.orientation.w, rtol=1e-5)


@pytest.mark.skipif_no_ros
def test_pointstamped_pubsub(publisher, subscriber):
    """Test PointStamped publish/subscribe through ROS.

    Raw LCM type with nested messages (Header, Point) but NO custom dimos.msgs
    implementation. Tests direct recursive field copy.
    """
    original = PointStamped()
    original.header.stamp.sec = 1234567890
    original.header.stamp.nsec = 123456000
    original.header.frame_id = "map"
    original.point.x = 1.5
    original.point.y = 2.5
    original.point.z = 3.5

    topic = ROSTopic("/test_pointstamped", PointStamped)
    collector = CallbackCollector(1)

    subscriber.subscribe(topic, collector)
    publisher.publish(topic, original)

    collector.wait()
    assert len(collector.results) == 1

    converted = collector.results[0][0]

    # Verify nested header fields are preserved
    assert converted.header.frame_id == original.header.frame_id
    assert converted.header.stamp.sec == original.header.stamp.sec
    assert converted.header.stamp.nsec == original.header.stamp.nsec

    # Verify point coordinates are preserved
    assert converted.point.x == original.point.x
    assert converted.point.y == original.point.y
    assert converted.point.z == original.point.z


@pytest.mark.skipif_no_ros
def test_twist_pubsub(publisher, subscriber):
    """Test Twist publish/subscribe through ROS.

    dimos.msgs type with nested Vector3 messages (linear, angular).
    Tests recursive field copy with custom dimos.msgs nested types.
    """
    original = Twist(
        linear=[1.0, 2.0, 3.0],
        angular=[0.1, 0.2, 0.3],
    )

    topic = ROSTopic("/test_twist", Twist)
    collector = CallbackCollector(1)

    subscriber.subscribe(topic, collector)
    publisher.publish(topic, original)

    collector.wait()
    assert len(collector.results) == 1

    converted = collector.results[0][0]

    # Verify linear velocity preserved
    assert converted.linear.x == original.linear.x
    assert converted.linear.y == original.linear.y
    assert converted.linear.z == original.linear.z

    # Verify angular velocity preserved
    assert converted.angular.x == original.angular.x
    assert converted.angular.y == original.angular.y
    assert converted.angular.z == original.angular.z
