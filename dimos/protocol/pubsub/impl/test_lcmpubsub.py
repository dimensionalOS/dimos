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

from collections.abc import Iterator
import threading
from typing import Any

import pytest

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.pubsub.impl.lcmpubsub import (
    LCM,
    CborLCM,
    LCMPubSubBase,
    Topic,
)
from dimos.utils.testing.collector import CallbackCollector


@pytest.fixture
def lcm_pub_sub_base(lcm_url: str) -> Iterator[LCMPubSubBase]:
    lcm = LCMPubSubBase(url=lcm_url)
    lcm.start()
    yield lcm
    lcm.stop()


@pytest.fixture
def cbor_lcm(lcm_url: str) -> Iterator[CborLCM]:
    lcm = CborLCM(url=lcm_url)
    lcm.start()
    yield lcm
    lcm.stop()


@pytest.fixture
def lcm(lcm_url: str) -> Iterator[LCM]:
    lcm = LCM(url=lcm_url)
    lcm.start()
    yield lcm
    lcm.stop()


class MockLCMMessage:
    """Mock LCM message for testing"""

    msg_name = "geometry_msgs.Mock"

    def __init__(self, data: Any) -> None:
        self.data = data

    def lcm_encode(self) -> bytes:
        return str(self.data).encode("utf-8")

    @classmethod
    def lcm_decode(cls, data: bytes) -> "MockLCMMessage":
        return cls(data.decode("utf-8"))

    def __eq__(self, other: object) -> bool:
        return isinstance(other, MockLCMMessage) and self.data == other.data


def test_LCMPubSubBase_pubsub(lcm_pub_sub_base: LCMPubSubBase) -> None:
    lcm = lcm_pub_sub_base
    collector = CallbackCollector(1)

    topic = Topic(topic="/camera.left", lcm_type=MockLCMMessage)
    test_message = MockLCMMessage("test_data")

    lcm.subscribe(topic, collector)
    # A plain topic matches the literal dot, unlike an explicit regular expression.
    lcm.publish(Topic("/camera/left", MockLCMMessage), b"other camera")
    lcm.publish(topic, test_message.lcm_encode())
    collector.wait()

    assert len(collector.results) == 1

    received_data = collector.results[0][0]
    received_topic = collector.results[0][1]

    assert isinstance(received_data, bytes)
    assert received_data.decode() == "test_data"

    assert isinstance(received_topic, Topic)
    assert received_topic == topic


def test_subscribe_calls_lcm_warmup(lcm: LCM) -> None:
    warmup_threads = []

    class WarmupMessage(MockLCMMessage):
        @classmethod
        def lcm_warmup(cls) -> None:
            warmup_threads.append(threading.current_thread())

    lcm.subscribe(Topic(topic="/warmup", lcm_type=WarmupMessage), lambda msg, topic: None)

    # Warmed synchronously on the subscriber's thread, not the LCM handler thread.
    assert warmup_threads == [threading.current_thread()]


def test_lcm_autodecoder_pubsub(lcm: LCM) -> None:
    collector = CallbackCollector(1)

    topic = Topic(topic="/rgb+depth", lcm_type=MockLCMMessage)
    test_message = MockLCMMessage("test_data")

    lcm.subscribe(topic, collector)
    lcm.publish(Topic("/rgbdepth", MockLCMMessage), MockLCMMessage("other camera"))
    lcm.publish(topic, test_message)
    collector.wait()

    assert len(collector.results) == 1

    received_data = collector.results[0][0]
    received_topic = collector.results[0][1]

    assert isinstance(received_data, MockLCMMessage)
    assert received_data == test_message

    assert isinstance(received_topic, Topic)
    assert received_topic == topic


test_msgs = [
    (Vector3(1, 2, 3)),
    (Quaternion(1, 2, 3, 4)),
    (Pose(Vector3(1, 2, 3), Quaternion(0, 0, 0, 1))),
]


# passes some geometry types through LCM
@pytest.mark.parametrize("test_message", test_msgs)
def test_lcm_geometry_msgs_pubsub(test_message: Any, lcm: LCM) -> None:
    collector = CallbackCollector(1)

    topic = Topic(topic="/test_topic", lcm_type=test_message.__class__)

    lcm.subscribe(topic, collector)
    lcm.publish(topic, test_message)
    collector.wait()

    assert len(collector.results) == 1

    received_data = collector.results[0][0]
    received_topic = collector.results[0][1]

    assert isinstance(received_data, test_message.__class__)
    assert received_data == test_message

    assert isinstance(received_topic, Topic)
    assert received_topic == topic


# passes some geometry types through CBOR LCM
@pytest.mark.parametrize("test_message", test_msgs)
def test_lcm_geometry_msgs_cbor_pubsub(test_message: Any, cbor_lcm: CborLCM) -> None:
    lcm = cbor_lcm
    collector = CallbackCollector(1)

    topic = Topic(topic="/test_topic")

    lcm.subscribe(topic, collector)
    lcm.publish(topic, test_message)
    collector.wait()

    assert len(collector.results) == 1

    received_data = collector.results[0][0]
    received_topic = collector.results[0][1]

    assert isinstance(received_data, test_message.__class__)
    assert received_data == test_message

    assert isinstance(received_topic, Topic)
    assert received_topic == topic


def test_lcm_cbor_rejects_values_the_codec_cannot_encode(cbor_lcm: CborLCM) -> None:
    class Opaque:
        pass

    with pytest.raises(TypeError, match="Opaque"):
        cbor_lcm.publish(Topic(topic="/test_topic"), Opaque())
