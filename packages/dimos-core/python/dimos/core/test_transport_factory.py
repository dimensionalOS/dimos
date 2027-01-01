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

from __future__ import annotations

from contextlib import ExitStack
import copy
from pathlib import Path

import pytest

from dimos.core.coordination.module_coordinator import (
    _coerce_transport_to_backend,
    _materialize_transports,
)
from dimos.core.domain_id import dds_domain_id, lcm_url_for_domain
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.stream import TransportSpec
from dimos.core.transport import (
    LCMTransport,
    ZenohTransport,
    pLCMTransport,
    pZenohTransport,
)
from dimos.core.transport_factory import (
    apply_transport_arg,
    default_zenoh_qos,
    make_transport,
    rpc_backend,
    session_config,
    transport_topic,
)
from dimos.msgs.files.File import File
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_LATEST_WINS, QOS_NEVER_DROP
from dimos.protocol.rpc.pubsubrpc import LCMRPC
from dimos.protocol.rpc.zenohrpc import ZenohRPC
from dimos.protocol.service.ddsservice import DDSConfig
from dimos.protocol.service.lcmservice import LCMConfig
from dimos.protocol.service.zenohservice import ZenohConfig
from dimos.utils.testing.domain_modules import _Talker
from dimos.utils.testing.domain_process import run_domain_probe

LCM = GlobalConfig(transport="lcm", domain_id="")
ZENOH = GlobalConfig(transport="zenoh", domain_id="")


def test_transport_topic_lcm() -> None:
    # LCM channels are leading-slash; either input form normalizes the same.
    assert transport_topic("/human_input", LCM) == "/human_input"
    assert transport_topic("human_input", LCM) == "/human_input"


def test_transport_topic_zenoh() -> None:
    # Zenoh keyexprs can't start with '/'; namespaced under 'dimos/'.
    assert transport_topic("/human_input", ZENOH) == "dimos/human_input"
    assert transport_topic("human_input", ZENOH) == "dimos/human_input"
    assert transport_topic("/coordinator/joint_state", ZENOH) == "dimos/coordinator/joint_state"


def test_make_transport_lcm_typed() -> None:
    t = make_transport("/camera/color", Image, g=LCM)
    assert type(t) is LCMTransport
    assert t.topic.topic == "/camera/color"


def test_make_transport_lcm_untyped() -> None:
    t = make_transport("/human_input", g=LCM)
    assert type(t) is pLCMTransport
    assert t.topic == "/human_input"


def test_make_transport_zenoh_typed() -> None:
    t = make_transport("/camera/color", Image, g=ZENOH)
    assert type(t) is ZenohTransport
    assert t.topic.topic == "dimos/camera/color"


def test_make_transport_zenoh_untyped() -> None:
    t = make_transport("/human_input", g=ZENOH)
    assert type(t) is pZenohTransport
    assert t.topic == "dimos/human_input"


def test_default_zenoh_qos_high_rate_sensor_types_drop() -> None:
    assert default_zenoh_qos("/camera/color", Image) == QOS_LATEST_WINS


def test_default_zenoh_qos_agent_channels_never_drop() -> None:
    assert default_zenoh_qos("/human_input") == QOS_NEVER_DROP
    assert default_zenoh_qos("/agent") == QOS_NEVER_DROP
    assert default_zenoh_qos("/agent_idle") == QOS_NEVER_DROP


def test_default_zenoh_qos_files_never_drop() -> None:
    assert default_zenoh_qos("/scene/hardware_file_response", File) == QOS_NEVER_DROP


def test_default_zenoh_qos_seed_channels_never_drop_despite_their_types() -> None:
    assert default_zenoh_qos("/loaded_map", PointCloud2) == QOS_NEVER_DROP
    assert default_zenoh_qos("/seed_map", PointCloud2) == QOS_NEVER_DROP
    assert default_zenoh_qos("/seed_bounds", PoseStamped) == QOS_NEVER_DROP


def test_default_zenoh_qos_everything_else_uses_zenoh_defaults() -> None:
    assert default_zenoh_qos("/cmd_vel", Twist) is None
    assert default_zenoh_qos("/tool_stream") is None


def test_make_transport_zenoh_typed_carries_qos() -> None:
    t = make_transport("/camera/color", Image, g=ZENOH)
    assert t.topic.qos == QOS_LATEST_WINS


def test_make_transport_zenoh_untyped_carries_qos() -> None:
    t = make_transport("/human_input", g=ZENOH)
    assert t._zenoh_topic.qos == QOS_NEVER_DROP


def test_rpc_backend_resolves_per_transport() -> None:
    assert rpc_backend(LCM) is LCMRPC
    assert rpc_backend(ZENOH) is ZenohRPC


def test_session_config_resolves_per_transport() -> None:
    assert type(session_config(ZENOH)) is ZenohConfig
    assert type(session_config(LCM)) is LCMConfig


def test_session_config_unknown_transport_raises() -> None:
    # The field validator rejects unknown backends, so bypass validation.
    g = GlobalConfig.model_construct(transport="carrier_pigeon")
    with pytest.raises(ValueError, match="carrier_pigeon"):
        session_config(g)


def test_apply_transport_arg() -> None:
    g = GlobalConfig(transport="lcm")
    apply_transport_arg(["prog", "--transport", "zenoh"], g=g)
    assert g.transport == "zenoh"
    apply_transport_arg(["prog", "--transport=lcm"], g=g)
    assert g.transport == "lcm"
    apply_transport_arg(["prog", "--other", "x"], g=g)  # no flag -> unchanged
    assert g.transport == "lcm"


@pytest.mark.parametrize(
    "argv",
    [
        ["prog", "--transport", "zeno"],  # typo
        ["prog", "--transport=zeno"],
        ["prog", "--transport"],  # missing value
        ["prog", "--transport", "--web"],  # next flag must not be consumed as value
    ],
)
def test_apply_transport_arg_bad_value_exits(argv: list[str]) -> None:
    g = GlobalConfig(transport="lcm")
    with pytest.raises(SystemExit) as exc:
        apply_transport_arg(argv, g=g)
    assert exc.value.code == 2
    assert g.transport == "lcm"  # config left untouched


def _transport_defaults() -> list[str | int]:
    return [LCMConfig().url, DDSConfig().domain_id, DDSConfig(domain_id=7).domain_id]


def test_lcm_and_dds_configs_follow_global_domain_id(tmp_path: Path) -> None:
    for domain in ("robot-alpha", ""):
        assert run_domain_probe(
            _transport_defaults, cwd=tmp_path, env={"DIMOS_DOMAIN_ID": domain}
        ) == [lcm_url_for_domain(domain), dds_domain_id(domain), 7]
    override = "udpm://239.255.76.68:7999?ttl=1"
    assert run_domain_probe(
        _transport_defaults,
        cwd=tmp_path,
        env={"DIMOS_DOMAIN_ID": "robot-alpha", "LCM_DEFAULT_URL": override},
    ) == [override, dds_domain_id("robot-alpha"), 7]


def test_transport_factory_and_coercion_respect_lcm_domain_id(tmp_path: Path) -> None:
    run_domain_probe(
        _check_lcm_transports,
        cwd=tmp_path,
        env={"DIMOS_DOMAIN_ID": "alpha", "DIMOS_TRANSPORT": "lcm"},
    )


@pytest.mark.parametrize("typed", [True, False], ids=["typed", "untyped"])
@pytest.mark.parametrize("pinned", [False, True], ids=["implicit", "pinned"])
def test_lcm_copies_follow_build_domain_and_wire_copies_keep_the_port(
    monkeypatch: pytest.MonkeyPatch, typed: bool, pinned: bool
) -> None:
    monkeypatch.delenv("LCM_DEFAULT_URL", raising=False)
    global_config.update(transport="lcm", domain_id="alpha")
    original_url = lcm_url_for_domain("alpha")
    kwargs = {"url": original_url} if pinned else {}
    with ExitStack() as resources:
        source: LCMTransport[String] | pLCMTransport[String]
        source = (
            LCMTransport("/chatter", String, **kwargs)
            if typed
            else pLCMTransport("/chatter", **kwargs)
        )
        resources.callback(source.stop)
        cloned: LCMTransport[String] | pLCMTransport[String] = copy.deepcopy(source)
        resources.callback(cloned.stop)
        blueprint = (
            _Talker.blueprint().transports({("chatter", String): source}).namespace("robot0")
        )
        key = ("robot0/chatter", String)
        namespaced = blueprint.transport_map[key]
        assert isinstance(namespaced, (LCMTransport, pLCMTransport))
        resources.callback(namespaced.stop)
        wire = encode(namespaced)
        descriptor = TransportSpec.of(namespaced)

        global_config.update(domain_id="beta")
        built = _materialize_transports(blueprint, {})[key]
        resources.callback(built.stop)
        copied = _coerce_transport_to_backend(cloned)
        resources.callback(copied.stop)
        expected = original_url if pinned else lcm_url_for_domain("beta")
        assert isinstance(built, (LCMTransport, pLCMTransport))
        assert isinstance(copied, (LCMTransport, pLCMTransport))
        assert built.lcm.config.url == copied.lcm.config.url == expected
        assert built.cbor_encode()["topic"] == "/robot0/chatter"
        for restored in (decode(wire), descriptor.build()):
            resources.callback(restored.stop)
            assert isinstance(restored, (LCMTransport, pLCMTransport))
            assert restored.lcm.config.url == original_url


def _check_lcm_transports() -> None:
    g_beta = GlobalConfig(transport="lcm", domain_id="beta")
    t_alpha = make_transport("/ch", String)
    t_beta = make_transport("/ch", String, g=g_beta)
    try:
        assert isinstance(t_alpha, LCMTransport)
        assert isinstance(t_beta, LCMTransport)
        assert t_alpha.lcm.config.url == lcm_url_for_domain("alpha")
        assert t_beta.lcm.config.url == lcm_url_for_domain("beta")
        assert session_config(g_beta) == LCMConfig(url=lcm_url_for_domain("beta"))

        global_config.update(domain_id="gamma")
        rescoped = _coerce_transport_to_backend(t_alpha)
        try:
            assert isinstance(rescoped, LCMTransport)
            assert rescoped.lcm.config.url == lcm_url_for_domain("gamma")
        finally:
            rescoped.stop()

        pinned: LCMTransport[String] = LCMTransport(
            "/ch", String, url="udpm://239.255.76.68:7798?ttl=2"
        )
        try:
            assert _coerce_transport_to_backend(pinned) is pinned
        finally:
            pinned.stop()
    finally:
        t_alpha.stop()
        t_beta.stop()
