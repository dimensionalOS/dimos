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

"""Two HostDaemons as linked routers: a cross-Host stream arrives, a same-Host one never leaves.

The edge Host runs Source -> Relay over ``local_events`` (32 KB per message); Relay sends a
short counter over ``cross_events`` to Sink on the base Host. The proof that ``local_events``
stays on the edge router is twofold: the edge router's subscriber table names only itself
for it (no other router declared interest, so zenoh never forwards it), and the bytes the
base router receives on its TCP link from the edge router stay far below what
``local_events`` carried meanwhile.
"""

from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator, Callable, Iterator
from contextlib import ExitStack, suppress
import json
import math
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
from typing import Any

import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import In, Out
from dimos.hosted.client import root_rpc
from dimos.hosted.config import HostConfig
from dimos.hosted.daemon import HostDaemon
from dimos.hosted.deploy import deployed, wait_for_hosts
from dimos.hosted.discovery import merge, probe_all, scouted_endpoints
from dimos.hosted.machine import code_revision
from dimos.hosted.protocol import run_module_rpc_name
from dimos.msgs.std_msgs.String import String
from dimos.protocol.rpc.zenohrpc import ZenohRPC
from dimos.protocol.service.zenohservice import ZenohSessionPool
from dimos.utils.testing.domain_process import run_domain_probe

PAYLOAD_BYTES = 32_000


class SourceConfig(ModuleConfig):
    interval_seconds: float = 0.02


class Source(Module):
    config: SourceConfig
    local_events: Out[String]

    async def main(self) -> AsyncIterator[None]:
        task = asyncio.create_task(self._publish())
        try:
            yield
        finally:
            task.cancel()
            with suppress(asyncio.CancelledError):
                await task

    async def _publish(self) -> None:
        while True:
            self.local_events.publish(String("x" * PAYLOAD_BYTES))
            await asyncio.sleep(self.config.interval_seconds)


class Relay(Module):
    local_events: In[String]
    cross_events: Out[String]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._bytes = 0

    async def handle_local_events(self, message: String) -> None:
        self._bytes += len(message.data)
        self.cross_events.publish(String(str(self._bytes)))


class SinkConfig(ModuleConfig):
    result_path: str


class Sink(Module):
    config: SinkConfig
    cross_events: In[String]

    async def handle_cross_events(self, message: String) -> None:
        path = Path(self.config.result_path)
        path.with_suffix(".tmp").write_text(json.dumps({"local_bytes": int(message.data)}))
        path.with_suffix(".tmp").replace(path)


class Adder(Module):
    total: Out[String]

    @rpc
    def add(self, a: int, b: int) -> int:
        return a + b


class Consumer(Module):
    """Calls its provider's RPC once started and leaves the answer on disk."""

    config: SinkConfig
    provider: Adder

    async def main(self) -> AsyncIterator[None]:
        loop = asyncio.get_running_loop()
        answer = await loop.run_in_executor(
            None, self.provider.add.call_with_timeout, threading.TIMEOUT_MAX, 20, 22
        )
        # Written whole, so the test never reads a half-written answer.
        path = Path(self.config.result_path)
        path.with_suffix(".tmp").write_text(str(answer))
        path.with_suffix(".tmp").replace(path)
        yield


def _free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


def _local_bytes(path: Path) -> int:
    # Sink leaves no event to wait on, so this polls its file with no deadline.
    while True:
        with suppress(FileNotFoundError, json.JSONDecodeError):
            return int(json.loads(path.read_text())["local_bytes"])
        time.sleep(0.05)


def _received_on(src: str, dst: str) -> int:
    """Kernel byte count the socket ``src`` received from ``dst``, both host:port."""
    out = subprocess.run(
        ["ss", "-tinH", "state", "established", "src", src, "dst", dst],
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    match = re.search(r"bytes_received:(\d+)", out)
    return int(match.group(1)) if match else 0


def _subscribers(rpc: ZenohRPC, zid: str) -> dict[str, dict[str, list[str]]]:
    # The query ends once the router has answered.
    replies = rpc.session.get(f"@/{zid}/router/subscriber/**", timeout=threading.TIMEOUT_MAX)
    prefix = f"@/{zid}/router/subscriber/"
    return {
        str(r.ok.key_expr).removeprefix(prefix): json.loads(r.ok.payload.to_string())
        for r in replies
        if r.ok is not None
    }


@pytest.fixture
def hosts(tmp_path: Path) -> Iterator[tuple[ZenohRPC, ZenohRPC, ZenohRPC]]:
    edge_port, base_port = _free_port(), _free_port()
    revision = code_revision()
    edge = HostDaemon(
        HostConfig(name="edge", listen=f"tcp/127.0.0.1:{edge_port}", autodiscovery=False),
        host_id="edge-id",
        revision=revision,
        log_root=tmp_path / "edge",
    )
    base = HostDaemon(
        HostConfig(
            name="base",
            listen=f"tcp/127.0.0.1:{base_port}",
            connect=f"tcp/127.0.0.1:{edge_port}",
            autodiscovery=False,
        ),
        host_id="base-id",
        revision=revision,
        log_root=tmp_path / "base",
    )
    with ExitStack() as stack:
        edge_rpc = stack.enter_context(edge.serve())
        base_rpc = stack.enter_context(base.serve())
        pool = ZenohSessionPool()
        stack.callback(pool.close_all)
        root = ZenohRPC(
            session_pool=pool,
            domain="",
            mode="client",
            connect=[base.client_endpoint],
            multicast=False,
        )
        root.start()
        stack.callback(root.stop)
        yield edge_rpc, base_rpc, root


@pytest.mark.skipif(shutil.which("ss") is None, reason="needs iproute2 ss for link byte counts")
def test_cross_host_stream_arrives_and_same_host_stream_stays_local(
    hosts: tuple[ZenohRPC, ZenohRPC, ZenohRPC], tmp_path: Path
) -> None:
    edge_rpc, base_rpc, root = hosts
    result = tmp_path / "result.json"
    app = (
        autoconnect(
            autoconnect(Source.blueprint(), Relay.blueprint()).solidify().hosted(host="edge"),
            Sink.blueprint(result_path=str(result)),
        )
        .solidify()
        .global_config(n_workers=1)
    )

    # Every wait below ends on a reply, never on the clock.
    root.default_rpc_timeout = threading.TIMEOUT_MAX

    descriptors = wait_for_hosts(root, {"edge", "base"}, timeout=math.inf)
    logs: list[tuple[str, str]] = []
    with deployed(
        app,
        root,
        run_id="routing-1",
        local_host_id="base-id",
        descriptors=descriptors,
        on_log=lambda host, line: logs.append((host, line)),
        rpc_timeout=threading.TIMEOUT_MAX,
    ) as placement:
        assert placement == {"source": "edge", "relay": "edge", "sink": "base"}

        # Cross-Host: Relay's counter reaches Sink through both routers.
        _local_bytes(result)

        # Same-Host, by routing table: only the edge router itself wants local_events.
        edge_zid, base_zid = str(edge_rpc.session.zid()), str(base_rpc.session.zid())
        local = {k: v for k, v in _subscribers(edge_rpc, edge_zid).items() if "local_events" in k}
        cross = {k: v for k, v in _subscribers(edge_rpc, edge_zid).items() if "cross_events" in k}
        assert local and all(v["routers"] == [edge_zid] for v in local.values())
        assert cross and all(base_zid in v["routers"] for v in cross.values())

        # Same-Host, by bytes on the wire: the base router's link from the edge router.
        (link,) = [
            link
            for link in base_rpc.session.info.links()
            if str(link.dst).endswith(edge_rpc.config.listen[0].rpartition("/")[2])
        ]
        src, dst = str(link.src).rpartition("/")[2], str(link.dst).rpartition("/")[2]
        # The window ends once enough local_events went by: Relay's counter says so when it arrives.
        counters = threading.Condition()
        counter_values: list[int] = []

        def on_counter(sample: Any) -> None:
            with counters:
                counter_values.append(int(String.lcm_decode(sample.payload.to_bytes()).data))
                counters.notify_all()

        counter_subscriber = base_rpc.session.declare_subscriber(next(iter(cross)), on_counter)
        try:
            bytes_before, local_before = _received_on(src, dst), _local_bytes(result)
            with counters:
                counters.wait_for(
                    lambda: bool(counter_values)
                    and counter_values[-1] - local_before > 20 * PAYLOAD_BYTES
                )
            bytes_after = _received_on(src, dst)
            with counters:
                local_after = counter_values[-1]
        finally:
            counter_subscriber.undeclare()

    # The edge fragment's worker output reached the blueprint root, tagged with its Host.
    assert any(host == "edge" and "Deployed module" in line for host, line in logs), logs[:20]
    carried_locally = local_after - local_before
    crossed = bytes_after - bytes_before
    assert carried_locally > 20 * PAYLOAD_BYTES
    assert crossed < carried_locally / 20, (crossed, carried_locally)


def test_a_module_ref_calls_its_provider_on_another_host(
    hosts: tuple[ZenohRPC, ZenohRPC, ZenohRPC], tmp_path: Path, wait_until: Any
) -> None:
    _edge_rpc, _base_rpc, root = hosts
    result = tmp_path / "answer.txt"
    # Pinned apart on purpose: a chatty pair is kept together by pinning both sides alike.
    app = (
        autoconnect(
            Adder.blueprint().hosted(host="edge"),
            Consumer.blueprint(result_path=str(result)).hosted(host="base"),
        )
        .solidify()
        .global_config(n_workers=1)
    )

    # Every wait below ends on a reply, never on the clock.
    root.default_rpc_timeout = threading.TIMEOUT_MAX

    descriptors = wait_for_hosts(root, {"edge", "base"}, timeout=math.inf)
    with deployed(
        app,
        root,
        run_id="refs-1",
        local_host_id="base-id",
        descriptors=descriptors,
        rpc_timeout=threading.TIMEOUT_MAX,
    ) as placement:
        assert placement == {"adder": "edge", "consumer": "base"}
        wait_until(result.exists, timeout=math.inf)
        assert result.read_text() == "42"


class AdderCaller(Module):
    """Asks every module on_system_modules hands it that can add for a sum and its wired streams."""

    total: In[String]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._seen: dict[str, tuple[int, list[str]]] = {}

    @rpc
    def on_system_modules(self, modules: list[RPCClient]) -> None:
        self._seen = {
            module.instance_name: (
                module.add.call_with_timeout(threading.TIMEOUT_MAX, 20, 22),
                [
                    stream.name
                    for stream in module.get_stream_descriptors.call_with_timeout(
                        threading.TIMEOUT_MAX
                    )
                ],
            )
            for module in modules
            if "add" in module.rpcs
        }

    @rpc
    def seen(self) -> dict[str, tuple[int, list[str]]]:
        return self._seen


def test_a_split_run_lists_every_hosts_modules_to_its_modules_and_outside_clients(
    hosts: tuple[ZenohRPC, ZenohRPC, ZenohRPC],
) -> None:
    _edge_rpc, _base_rpc, root = hosts
    app = (
        autoconnect(
            Adder.blueprint().hosted(host="edge"),
            AdderCaller.blueprint(default_rpc_timeout=threading.TIMEOUT_MAX).hosted(host="base"),
        )
        .solidify()
        .global_config(n_workers=1)
    )
    # Every wait below ends on a reply, never on the clock.
    root.default_rpc_timeout = threading.TIMEOUT_MAX

    descriptors = wait_for_hosts(root, {"edge", "base"}, timeout=math.inf)
    with deployed(
        app,
        root,
        run_id="discovery-1",
        local_host_id="base-id",
        descriptors=descriptors,
        rpc_timeout=threading.TIMEOUT_MAX,
    ):
        # The run's module RPCs and its Coordinator live in the run's domain.
        with root.in_domain("discovery-1") as run_rpc:
            # on_system_modules ran during the start the deploy waited for, once Adder's Host had wired its stream.
            caller = RPCClient(
                None,
                None,
                run_module_rpc_name("discovery-1", "base-id", "addercaller"),
                ["seen"],
                rpc=run_rpc,
            )
            assert caller.seen() == {"Adder": (42, ["total"])}

            # An outside client (Controller, Desktop, Dimos.connect) asks the run's one Coordinator.
            modules = {
                module.instance_name: module
                for module in CoordinatorRPC(run_rpc).call("list_modules")
            }
            assert set(modules) == {"Adder", "AdderCaller"}
            adder = modules["Adder"]
            assert adder.rpc_name == run_module_rpc_name("discovery-1", "edge-id", "adder")
            assert "add" in adder.rpc_names
            streams = {
                (stream.module, stream.name)
                for stream in CoordinatorRPC(run_rpc).call("list_streams")
            }
            assert ("Adder", "total") in streams


def test_hosts_scout_each_other_and_answer_probes(
    tmp_path: Path, unused_udp_port_factory: Callable[[], int], wait_until: Any
) -> None:
    group = f"224.0.0.224:{unused_udp_port_factory()}"
    config = HostConfig(
        autodiscovery=True,
        scout_addr=group,
        scout_interface="lo0" if sys.platform == "darwin" else "lo",
    )
    daemons = [
        HostDaemon(
            config.model_copy(update={"name": name, "listen": f"tcp/127.0.0.1:{_free_port()}"}),
            host_id=f"{name}-id",
            revision="r",
            log_root=tmp_path / name,
        )
        for name in ("one", "two")
    ]
    with ExitStack() as stack:
        one, two = (stack.enter_context(d.serve()) for d in daemons)
        # zenoh links scouted routers with no event to wait on, so these poll with no deadline.
        wait_until(lambda: list(one.session.info.routers_zid()), timeout=math.inf)
        assert [str(z) for z in one.session.info.routers_zid()] == [daemons[1].router_zid]
        assert [str(z) for z in two.session.info.routers_zid()] == [daemons[0].router_zid]

        # What `dimos host ls` does without a local Host: scout the group, probe what answers.
        listens = {daemon.listen[0] for daemon in daemons}
        while not set(scouted := scouted_endpoints(config)) >= listens:
            pass
        # Until each row has its own address: a probe lists a router it heard of before its address.
        while [(found.descriptor.name, found.endpoints) for found in merge(probe_all(scouted))] != [
            ("one", (daemons[0].listen[0],)),
            ("two", (daemons[1].listen[0],)),
        ]:
            pass


def test_a_connect_seed_is_linked_when_it_comes_up_and_when_it_comes_back(
    tmp_path: Path, wait_until: Any
) -> None:
    from dimos.hosted.client import discover_host_ids

    two_port = _free_port()
    one = HostDaemon(
        HostConfig(
            name="one",
            listen=f"tcp/127.0.0.1:{_free_port()}",
            connect=f"tcp/127.0.0.1:{two_port}",
            autodiscovery=False,
        ),
        host_id="one-id",
        revision="r",
        log_root=tmp_path / "one",
    )
    two = HostDaemon(
        HostConfig(name="two", listen=f"tcp/127.0.0.1:{two_port}", autodiscovery=False),
        host_id="two-id",
        revision="r",
        log_root=tmp_path / "two",
    )

    def wait_for_hosts_seen_by_one(rpc: ZenohRPC, expected: tuple[str, ...]) -> None:
        # zenoh relinks a seed with no event to wait on, so this polls with no deadline.
        wait_until(
            lambda: discover_host_ids(rpc, timeout=threading.TIMEOUT_MAX) == expected,
            timeout=math.inf,
        )

    # The seed is not up yet: zenoh keeps dialing it, nothing of ours does.
    with one.serve() as one_rpc:
        wait_for_hosts_seen_by_one(one_rpc, ("one-id",))
        with two.serve():
            wait_for_hosts_seen_by_one(one_rpc, ("one-id", "two-id"))
        wait_for_hosts_seen_by_one(one_rpc, ("one-id",))
        # The seed comes back on the same port and is relinked.
        with two.serve():
            wait_for_hosts_seen_by_one(one_rpc, ("one-id", "two-id"))


def test_host_control_plane_ignores_process_zenoh_domain(tmp_path: Path) -> None:
    """HostDaemon, root_rpc, and probe stay on the default dimos/rpc/hosts/* namespace."""
    run_domain_probe(_check_default_host_namespace, cwd=tmp_path, env={"ZENOH_DOMAIN": "office2"})


def _check_default_host_namespace() -> None:
    port = _free_port()
    daemon = HostDaemon(
        HostConfig(name="lab", listen=f"tcp/127.0.0.1:{port}", autodiscovery=False),
        host_id="lab-id",
        revision=code_revision(),
        log_root=Path.cwd() / "lab",
    )
    with daemon.serve() as daemon_rpc:
        assert daemon_rpc.domain == ""
        with root_rpc([daemon.client_endpoint]) as client_rpc:
            assert client_rpc.domain == ""
            descriptors = wait_for_hosts(client_rpc, {"lab"}, timeout=math.inf)
            assert [descriptor.host_id for descriptor in descriptors] == ["lab-id"]

        # A probe that misses its window finds nothing, so this retries with no deadline.
        while not (found := merge(probe_all([daemon.client_endpoint]))):
            pass
        assert [host.descriptor.host_id for host in found] == ["lab-id"]


def test_hosted_run_scopes_both_streams_and_rpcs_under_its_run_domain(
    hosts: tuple[ZenohRPC, ZenohRPC, ZenohRPC], tmp_path: Path, wait_until: Any
) -> None:
    edge_rpc, _base_rpc, root = hosts
    result = tmp_path / "answer.txt"
    app = (
        autoconnect(
            Adder.blueprint().hosted(host="edge"),
            Consumer.blueprint(result_path=str(result)).hosted(host="base"),
        )
        .solidify()
        .global_config(n_workers=1)
    )

    # Every wait below ends on a reply, never on the clock: the run's Coordinator answers only once every board is ready.
    root.default_rpc_timeout = threading.TIMEOUT_MAX

    descriptors = wait_for_hosts(root, {"edge", "base"}, timeout=math.inf)
    with deployed(
        app,
        root,
        run_id="scoped-run-1",
        local_host_id="base-id",
        descriptors=descriptors,
        rpc_timeout=threading.TIMEOUT_MAX,
    ):
        wait_until(result.exists, timeout=math.inf)
        assert result.read_text() == "42"

        with root.in_domain("scoped-run-1") as run_rpc:
            modules = CoordinatorRPC(run_rpc).call("list_modules")
            assert {module.instance_name for module in modules} >= {"Adder", "Consumer"}

        edge_zid = str(edge_rpc.session.zid())
        prefix = f"@/{edge_zid}/router/queryable/"
        # The query ends once the edge router has answered.
        queryables = [
            str(reply.ok.key_expr).removeprefix(prefix)
            for reply in edge_rpc.session.get(f"{prefix}**", timeout=threading.TIMEOUT_MAX)
            if reply.ok is not None
        ]
        assert any(
            key
            == "dimos-domains/scoped-run-1/rpc/runs/scoped-run-1/hosts/edge-id/modules/adder/add"
            for key in queryables
        ), queryables
        assert not any(key.startswith("dimos/rpc/runs/scoped-run-1/") for key in queryables), (
            queryables
        )
        assert not any(key.startswith("dimos/rpc/Coordinator/") for key in queryables), queryables


def test_dimos_connect_reaches_a_hosted_run_through_its_hosts_router(
    hosts: tuple[ZenohRPC, ZenohRPC, ZenohRPC], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import os

    from dimos.core import run_registry
    from dimos.core.global_config import global_config
    from dimos.core.run_registry import RunEntry
    from dimos.experimental.memory.rust_cli_recorder import RunZenoh, save_run_zenoh
    from dimos.porcelain.dimos import Dimos
    from dimos.protocol.service.zenohservice import ZenohConfig

    _edge_rpc, _base_rpc, root = hosts
    app = Adder.blueprint().hosted(host="edge").global_config(n_workers=1)
    root.default_rpc_timeout = threading.TIMEOUT_MAX
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    # Put back afterwards, the explicit set last: connecting adopts the run's session for this process.
    monkeypatch.setattr(
        global_config, "__pydantic_fields_set__", set(global_config.model_fields_set)
    )
    adopted = ("zenoh_mode", "zenoh_connect", "zenoh_multicast", "zenoh_scouting", "zenoh_shm")
    for field in ("domain_id", *adopted):
        monkeypatch.setattr(global_config, field, getattr(global_config, field))
    # Like a client in the run's workspace: its domain is the run's, zenoh left at the defaults.
    global_config.model_fields_set.difference_update({"domain_id", *adopted})
    monkeypatch.setattr(global_config, "domain_id", "connect-1")
    entry = RunEntry(
        run_id="connect-1",
        pid=os.getpid(),
        blueprint="adder",
        started_at="",
        log_dir=str(tmp_path / "log"),
        domain_id="connect-1",
        cwd=os.getcwd(),
    )
    router = ZenohConfig(
        mode="client", connect=root.config.connect, multicast=False, scouting=False
    )
    save_run_zenoh(entry, RunZenoh("dimos-domains/connect-1/", router.to_wire()))
    entry.save()

    descriptors = wait_for_hosts(root, {"edge"}, timeout=math.inf)
    with deployed(
        app,
        root,
        run_id="connect-1",
        local_host_id="base-id",
        descriptors=descriptors,
        rpc_timeout=threading.TIMEOUT_MAX,
    ):
        client = Dimos.connect(timeout=threading.TIMEOUT_MAX)
        try:
            assert client.get_module("Adder").add(20, 22) == 42
        finally:
            client.stop()
