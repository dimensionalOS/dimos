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

import threading
from types import SimpleNamespace
from typing import cast

import numpy as np
from pydantic import ValidationError
import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import (
    _coerce_transport_to_backend,
    _get_transport_for,
    _run_configurators,
)
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.core.transport import (
    JpegLcmTransport,
    LCMTransport,
    ZenohTransport,
    pLCMTransport,
    pZenohTransport,
)
from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.pubsub.impl.zenohpubsub import (
    QOS_LATEST_WINS,
    QOS_NEVER_DROP,
    Topic as ZenohTopic,
)
from dimos.protocol.service.zenohservice import ZenohSessionPool


class TypedMsg:
    """A fake typed message with lcm_encode for testing."""

    @staticmethod
    def lcm_encode() -> bytes:
        return b""


class UntypedMsg:
    """A message without lcm_encode. Triggers the untyped transport."""

    pass


class ProducerModule(Module):
    typed_data: Out[TypedMsg]
    untyped_data: Out[UntypedMsg]


class ConsumerModule(Module):
    typed_data: In[TypedMsg]
    untyped_data: In[UntypedMsg]


@pytest.fixture()
def use_lcm(mocker):
    mocker.patch.object(global_config, "transport", "lcm")


@pytest.fixture()
def use_zenoh(mocker):
    mocker.patch.object(global_config, "transport", "zenoh")


@pytest.fixture()
def blueprint():
    return autoconnect(ProducerModule.blueprint(), ConsumerModule.blueprint()).solidify()


@pytest.fixture()
def lcm_config_mock(mocker):
    """Stub out LCM system configuration; return the lcm_configurators mock for assertions."""
    mock = mocker.patch(
        "dimos.protocol.service.system_configurator.lcm_config.lcm_configurators",
        return_value=[],
    )
    mocker.patch("dimos.protocol.service.system_configurator.base.configure_system")
    return mock


@pytest.fixture()
def session_pool():
    pool = ZenohSessionPool()
    yield pool
    pool.close_all()


@pytest.fixture()
def collector():
    """Collect subscription messages; `event` fires when the first one arrives."""
    received = []
    event = threading.Event()

    def callback(msg):
        received.append(msg)
        event.set()

    return SimpleNamespace(received=received, event=event, callback=callback)


def test_default_transport_is_zenoh() -> None:
    """Every platform defaults to zenoh; lcm is now the opt-in."""
    assert GlobalConfig().transport == "zenoh"


def test_transport_can_be_set_to_lcm() -> None:
    config = GlobalConfig()
    config.update(transport="lcm")
    assert config.transport == "lcm"


def test_transport_can_be_set_to_zenoh() -> None:
    config = GlobalConfig()
    config.update(transport="zenoh")
    assert config.transport == "zenoh"


def test_invalid_transport_is_rejected_at_init() -> None:
    with pytest.raises(ValidationError, match="transport"):
        GlobalConfig(transport=cast("object", "invalid"))


def test_invalid_transport_is_rejected_on_update() -> None:
    config = GlobalConfig()
    with pytest.raises(ValidationError, match="transport"):
        config.update(transport=cast("object", "invalid"))


def test_lcm_transport_returned_when_transport_is_lcm(use_lcm, blueprint) -> None:
    transport = _get_transport_for(blueprint, "typed_data", TypedMsg)
    assert isinstance(transport, LCMTransport)


def test_lcm_untyped_transport_returned_when_lcm(use_lcm, blueprint) -> None:
    transport = _get_transport_for(blueprint, "untyped_data", UntypedMsg)
    assert isinstance(transport, pLCMTransport)


def test_zenoh_transport_returned_when_transport_is_zenoh(use_zenoh, blueprint) -> None:
    transport = _get_transport_for(blueprint, "typed_data", TypedMsg)
    assert isinstance(transport, ZenohTransport)


def test_zenoh_untyped_transport_returned_when_zenoh(use_zenoh, blueprint) -> None:
    transport = _get_transport_for(blueprint, "untyped_data", UntypedMsg)
    assert isinstance(transport, pZenohTransport)


def test_zenoh_topic_uses_dimos_prefix(use_zenoh, blueprint) -> None:
    transport = _get_transport_for(blueprint, "untyped_data", UntypedMsg)
    assert isinstance(transport, pZenohTransport)
    assert "dimos/" in transport.topic


def test_lcm_configurators_run_when_transport_is_lcm(use_lcm, blueprint, lcm_config_mock) -> None:
    _run_configurators(blueprint)
    lcm_config_mock.assert_called_once()


def test_lcm_configurators_skipped_when_transport_is_zenoh(
    use_zenoh, blueprint, lcm_config_mock
) -> None:
    _run_configurators(blueprint)
    lcm_config_mock.assert_not_called()


def test_zenoh_transport_broadcast_and_subscribe(retry_until, session_pool, collector) -> None:
    t = ZenohTransport("dimos/test/transport", Image, session_pool=session_pool)
    t.start()
    t.subscribe(collector.callback)

    test_img = Image(np.zeros((2, 2, 3), dtype=np.uint8))
    retry_until(collector.event, lambda: t.broadcast(None, test_img))
    assert isinstance(collector.received[0], Image)
    t.stop()


def test_pzenoh_transport_broadcast_and_subscribe(retry_until, session_pool, collector) -> None:
    t = pZenohTransport("dimos/test/untyped_transport", session_pool=session_pool)
    t.start()
    t.subscribe(collector.callback)

    retry_until(collector.event, lambda: t.broadcast(None, {"key": "value"}))
    assert collector.received[0] == {"key": "value"}
    t.stop()


def test_auto_start_on_broadcast(session_pool) -> None:
    t = pZenohTransport("dimos/test/autostart", session_pool=session_pool)
    # Don't call start(); broadcast should auto-start
    t.broadcast(None, "test")
    assert t._started
    t.stop()


def test_stop_and_restart(session_pool) -> None:
    t = pZenohTransport("dimos/test/restart", session_pool=session_pool)
    t.start()
    assert t._started
    t.stop()
    assert not t._started
    t.start()
    assert t._started
    t.stop()


@pytest.mark.parametrize("capacity", [None, 1, 3])
def test_zenoh_transport_roundtrip_preserves_delivery_settings(capacity) -> None:
    t = ZenohTransport(
        ZenohTopic("dimos/camera/color", Image, qos=QOS_LATEST_WINS, queue_capacity=capacity)
    )
    t2 = decode(encode(t))
    assert type(t2) is ZenohTransport
    assert t2.topic == t.topic


@pytest.mark.parametrize("capacity", [None, 1, 3])
def test_pzenoh_transport_roundtrip_preserves_delivery_settings(capacity) -> None:
    t = pZenohTransport(
        ZenohTopic("dimos/human_input", qos=QOS_NEVER_DROP, queue_capacity=capacity)
    )
    t2 = decode(encode(t))
    assert type(t2) is pZenohTransport
    assert t2.topic == "dimos/human_input"
    assert t2._zenoh_topic == t._zenoh_topic


def test_coerce_lcm_to_zenoh_typed(use_zenoh) -> None:
    t = _coerce_transport_to_backend(LCMTransport("/cmd_vel", Image))
    assert type(t) is ZenohTransport
    assert t.topic.topic == "dimos/cmd_vel"


def test_coerce_untyped_lcm_to_zenoh(use_zenoh) -> None:
    t = _coerce_transport_to_backend(pLCMTransport("/human_input"))
    assert type(t) is pZenohTransport
    assert t.topic == "dimos/human_input"


def test_coerce_zenoh_to_lcm_typed(use_lcm) -> None:
    t = _coerce_transport_to_backend(ZenohTransport("dimos/cmd_vel", Image))
    assert type(t) is LCMTransport
    assert t.topic.topic == "/cmd_vel"


def test_coerce_rescopes_a_plain_zenoh_transport_into_the_run(use_zenoh, mocker) -> None:
    mocker.patch.object(global_config, "zenoh_domain", "r1")
    t = _coerce_transport_to_backend(ZenohTransport("dimos/cmd_vel", Image))
    assert type(t) is ZenohTransport
    assert t.topic.topic == "dimos-domains/r1/cmd_vel"
    assert _coerce_transport_to_backend(t) is t
    jpeg = JpegLcmTransport("/color_image", Image)
    assert _coerce_transport_to_backend(jpeg) is jpeg


@pytest.mark.parametrize(
    "transport",
    [
        ZenohTransport("dimos/imu", Image, qos=QOS_LATEST_WINS, queue_capacity=16),
        pZenohTransport("dimos/estimate", qos=QOS_NEVER_DROP, queue_capacity=1),
    ],
)
def test_scoping_zenoh_changes_only_the_key(use_zenoh, mocker, transport) -> None:
    mocker.patch.object(global_config, "zenoh_domain", "bench")
    original = transport.cbor_encode()
    scoped = _coerce_transport_to_backend(transport)
    assert type(scoped) is type(transport)
    expected = original["topic"].replace("dimos/", "dimos-domains/bench/")
    assert scoped.cbor_encode() == {**original, "topic": expected}
    assert transport.cbor_encode() == original
    assert _coerce_transport_to_backend(scoped) is scoped


def test_without_a_domain_a_custom_zenoh_key_is_left_alone(use_zenoh) -> None:
    t = ZenohTransport("rt/cmd_vel", Image)
    assert _coerce_transport_to_backend(t) is t


def test_a_zenoh_domain_is_one_key_segment() -> None:
    assert GlobalConfig(zenoh_domain="office-2.a_b").zenoh_domain == "office-2.a_b"
    with pytest.raises(ValidationError):
        GlobalConfig(zenoh_domain="a/b")


def test_coerce_identity_when_backend_matches(use_lcm) -> None:
    orig = LCMTransport("/cmd_vel", Image)
    assert _coerce_transport_to_backend(orig) is orig


def test_coerce_leaves_deliberate_jpeg_untouched(use_zenoh) -> None:
    jpeg = JpegLcmTransport("/color_image", Image)
    assert _coerce_transport_to_backend(jpeg) is jpeg
