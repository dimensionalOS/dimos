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

"""`topics` subscribes per zenoh key; without it the bridge takes the firehose.

The point of the allowlist is that an unlisted topic never crosses the network,
so what matters is which subscriptions are declared, not what is filtered after
the bytes arrive.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator, Mapping
from contextlib import ExitStack
from functools import partial
import threading
import time
from typing import Any
from unittest.mock import patch
import uuid

import pytest
from pytest_mock import MockerFixture
import rerun as rr

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import GlobalConfig
from dimos.core.transport_factory import make_transport
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.protocol.pubsub.impl.zenohpubsub import Topic as ZenohTopic, Zenoh
from dimos.visualization.rerun.bridge import (
    RerunBridgeModule,
    RerunEntry,
    is_rerun_multi,
    keyed_by_seq,
    region_entity,
)


class FakeZenoh(Zenoh):
    """Records subscriptions instead of opening a session."""

    def __init__(self) -> None:
        self.keys: list[str] = []
        self.subscribed_all = False
        self.subscribe_all_prefix: str | None = None
        self.keyed: list[str] = []

    def subscribe(self, topic: Any, callback: Any) -> Any:
        self.keys.append(topic.key_expr)
        return lambda: None

    def subscribe_all(
        self,
        callback: Any,
        keyed: Mapping[str, Any] | None = None,
        *,
        prefix: str | None = None,
    ) -> Any:
        self.subscribed_all = True
        self.subscribe_all_prefix = prefix
        self.keyed = list(keyed or {})
        return lambda: None


@pytest.fixture
def make_bridge() -> Iterator[Callable[..., RerunBridgeModule]]:
    """Build real bridge modules. Constructing one opens a transport, so each is stopped again."""
    bridges: list[RerunBridgeModule] = []

    def make(**config: Any) -> RerunBridgeModule:
        bridge = RerunBridgeModule(pubsubs=[], **config)
        bridges.append(bridge)
        return bridge

    yield make
    for bridge in bridges:
        bridge.stop()


def test_named_topics_become_one_key_each(make_bridge: Callable[..., RerunBridgeModule]) -> None:
    pubsub = FakeZenoh()
    make_bridge(topics=["tf", "/local_map"], g=GlobalConfig(domain_id=""))._subscribe(pubsub)
    # The trailing wildcard is the key's type segment, resolved per sample.
    assert pubsub.keys == ["dimos/tf/*", "dimos/local_map/*"]
    assert not pubsub.subscribed_all


def test_a_hosted_run_subscribes_its_scoped_keys_onto_the_plain_entity(
    make_bridge: Callable[..., RerunBridgeModule],
) -> None:
    pubsub = FakeZenoh()
    bridge = make_bridge(topics=["tf"], g=GlobalConfig(zenoh_domain="r1"))
    bridge._subscribe(pubsub)
    assert pubsub.keys == ["dimos-domains/r1/tf/*"]
    topic = ZenohTopic(topic="dimos-domains/r1/map_regions", lcm_type=PointCloud2)
    assert bridge._get_entity_path(topic) == "world/map_regions"


def test_another_domains_keys_land_on_the_plain_entity(
    make_bridge: Callable[..., RerunBridgeModule],
) -> None:
    topic = ZenohTopic(topic="dimos-domains/r2/map_regions", lcm_type=PointCloud2)
    assert make_bridge()._get_entity_path(topic) == "world/map_regions"


def test_no_topics_scopes_firehose_to_the_runs_domain(
    make_bridge: Callable[..., RerunBridgeModule],
) -> None:
    pubsub = FakeZenoh()
    make_bridge(g=GlobalConfig(domain_id="worktree-a"))._subscribe(pubsub)
    assert pubsub.subscribed_all
    assert pubsub.subscribe_all_prefix == "dimos-domains/worktree-a/"
    assert pubsub.keys == []
    assert pubsub.keyed == []

    all_pubsub = FakeZenoh()
    make_bridge(g=GlobalConfig(domain_id="worktree-a"), all_domains=True)._subscribe(all_pubsub)
    assert all_pubsub.subscribed_all
    assert all_pubsub.subscribe_all_prefix is None


def test_the_firehose_takes_keyed_renderers_per_seq(
    make_bridge: Callable[..., RerunBridgeModule],
) -> None:
    @keyed_by_seq
    def by_cell(msg: PointCloud2) -> None:
        return None

    pubsub = FakeZenoh()
    make_bridge(
        visual_override={
            "world/surface_map": partial(by_cell),
            "world/map_regions": by_cell,
            "world/local_map": lambda msg: None,
        },
    )._subscribe(pubsub)
    assert sorted(pubsub.keyed) == ["map_regions", "surface_map"]

    pubsub = FakeZenoh()
    make_bridge(entity_prefix="hall", visual_override={"hall/surface_map": by_cell})._subscribe(
        pubsub
    )
    assert pubsub.keyed == ["surface_map"]


def test_a_leaf_stack_does_not_claim_the_coordinator_name() -> None:
    """Two stacks share one zenoh bus only if the second declines the bus-wide name."""
    coordinator = ModuleCoordinator(
        g=GlobalConfig(serve_coordinator_rpc=False, n_workers=0, viewer="none")
    )

    with patch("dimos.core.coordination.module_coordinator.CoordinatorRPC.serve") as serve:
        coordinator.start_rpc_service()

    serve.assert_not_called()
    assert coordinator._coordinator_rpc is None


def test_multi_entries_log_their_static_flag_and_pin_the_frame_once(
    mocker: MockerFixture, make_bridge: Callable[..., RerunBridgeModule]
) -> None:
    cells = [
        RerunEntry("world/surface_map/0_0", rr.Points3D([[0.0, 0.0, 0.0]]), static=True),
        ("world/surface_map/1_0", rr.Points3D([[1.0, 0.0, 0.0]])),
    ]
    assert is_rerun_multi(cells)
    log = mocker.patch("rerun.log")
    topic = ZenohTopic(topic="dimos/surface_map", lcm_type=PointCloud2)
    bridge = make_bridge(visual_override={"world/surface_map": lambda m: cells})
    entity = bridge._get_entity_path(topic)
    msg = PointCloud2(frame_id="odom")
    bridge._on_message(msg, topic)
    bridge._on_message(msg, topic)
    calls = [(c.args[0], c.kwargs.get("static", False)) for c in log.call_args_list]
    assert calls.count(("world/surface_map/0_0", True)) == 2
    assert calls.count(("world/surface_map/1_0", False)) == 2
    pins = [c for c in log.call_args_list if c.args[0] == entity]
    assert len(pins) == 1 and isinstance(pins[0].args[1], rr.Transform3D)


def test_region_cells_unpack_from_the_seq_the_planner_packs() -> None:
    assert region_entity("world/surface_map", (-3 << 16) | (5 & 0xFFFF)) == "world/surface_map/-3_5"
    assert region_entity("world/node_edges", (7 << 16) | (-2 & 0xFFFF)) == "world/node_edges/7_-2"


def test_rerun_bridge_default_subscription_isolates_domains_on_live_zenoh() -> None:
    """Default RerunBridgeModule receives only its own domain; `all_domains=True` receives all."""
    token = uuid.uuid4().hex[:8]
    domain_a = f"bridge-a-{token}"
    domain_b = f"bridge-b-{token}"

    scoped_msgs: list[str] = []
    all_msgs: list[str] = []
    scoped_got = threading.Event()
    all_got_both = threading.Event()

    def _capture_scoped(msg: String) -> None:
        scoped_msgs.append(msg.data)
        scoped_got.set()

    def _capture_all(msg: String) -> None:
        all_msgs.append(msg.data)
        if {"from-a", "from-b"} <= set(all_msgs):
            all_got_both.set()

    with ExitStack() as cleanup:
        scoped_pubsub = Zenoh()
        scoped_pubsub.start()
        cleanup.callback(scoped_pubsub.stop)

        all_pubsub = Zenoh()
        all_pubsub.start()
        cleanup.callback(all_pubsub.stop)

        scoped_bridge = RerunBridgeModule(
            pubsubs=[],
            g=GlobalConfig(transport="zenoh", domain_id=domain_a),
            visual_override={"world/chatter": _capture_scoped},
        )
        cleanup.callback(scoped_bridge.stop)
        cleanup.callback(scoped_bridge._subscribe(scoped_pubsub))

        all_bridge = RerunBridgeModule(
            pubsubs=[],
            g=GlobalConfig(transport="zenoh", domain_id=domain_a),
            all_domains=True,
            visual_override={"world/chatter": _capture_all},
        )
        cleanup.callback(all_bridge.stop)
        cleanup.callback(all_bridge._subscribe(all_pubsub))

        pub_a = make_transport(
            "/chatter", String, g=GlobalConfig(transport="zenoh", domain_id=domain_a)
        )
        pub_b = make_transport(
            "/chatter", String, g=GlobalConfig(transport="zenoh", domain_id=domain_b)
        )
        cleanup.callback(pub_a.stop)
        cleanup.callback(pub_b.stop)
        pub_a.start()
        pub_b.start()

        # Publish repeatedly until both bridges have observed delivery.
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not (scoped_got.is_set() and all_got_both.is_set()):
            pub_b.broadcast(None, String("from-b"))
            pub_a.broadcast(None, String("from-a"))
            time.sleep(0.05)

        assert scoped_got.is_set()
        assert all_got_both.is_set()
        assert set(scoped_msgs) == {"from-a"}
        assert {"from-a", "from-b"} <= set(all_msgs)
