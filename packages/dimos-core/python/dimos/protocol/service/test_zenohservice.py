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

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeoutError
import copy
import multiprocessing
import os
import platform
import resource
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any

import pytest
import zenoh
from zenoh.shm import ShmProvider

from dimos.core.global_config import global_config
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.pubsub.impl.zenohpubsub import ZenohPubSubBase
from dimos.protocol.service import zenohservice
from dimos.protocol.service.zenoh_memlock import REQUIRED_MEMLOCK_BYTES
from dimos.protocol.service.zenoh_wire import make_zenoh_config
from dimos.protocol.service.zenohservice import ZenohConfig, ZenohService, ZenohSessionPool

_THREAD_TIMEOUT = 5.0


@pytest.fixture()
def session_pool():
    """Provide a fresh, isolated session pool and close it after the test."""
    pool = ZenohSessionPool()
    yield pool
    pool.close_all()


@pytest.fixture()
def pool_threads(session_pool, mocker):
    """Join workers before restoring mocks or closing the pool."""
    with ThreadPoolExecutor(max_workers=3) as executor:
        yield executor


@pytest.fixture()
def connect_wait(pool_threads, mocker):
    entered = threading.Event()
    release = threading.Event()
    outcome = mocker.Mock()

    def wait(session, config):
        entered.set()
        assert release.wait(timeout=_THREAD_TIMEOUT), "The test did not release the link wait"
        outcome()

    try:
        yield SimpleNamespace(entered=entered, release=release, wait=wait, outcome=outcome)
    finally:
        release.set()


class _RecordingLogger:
    """Stands in for the module logger to capture structured logs."""

    def __init__(self) -> None:
        self.warnings: list[tuple[str, dict[str, Any]]] = []
        self.infos: list[tuple[str, dict[str, Any]]] = []

    def warning(self, event: str, **fields: Any) -> None:
        self.warnings.append((event, fields))

    def info(self, event: str, **fields: Any) -> None:
        self.infos.append((event, fields))

    def debug(self, event: str, **fields: Any) -> None:
        pass


@pytest.fixture()
def recorded_logs(monkeypatch):
    recorder = _RecordingLogger()
    monkeypatch.setattr(zenohservice, "logger", recorder)
    return recorder


def _acquire(monkeypatch, config: ZenohConfig) -> None:
    monkeypatch.setattr(zenohservice.zenoh, "open", lambda zconfig: object())
    monkeypatch.setattr(zenohservice, "_await_connect", lambda session, config: None)
    ZenohSessionPool().acquire(config)


def test_a_client_dialing_several_endpoints_warns(
    zenoh_defaults, recorded_logs, monkeypatch
) -> None:
    """Only the first endpoint that connects carries traffic."""
    endpoints = ["tcp/192.0.2.10:7447", "tcp/192.0.2.11:7447"]
    _acquire(monkeypatch, ZenohConfig(mode="client", connect=endpoints))

    event, fields = recorded_logs.warnings[0]
    assert "single link" in event
    assert fields["connect"] == endpoints


def test_a_peer_dialing_several_endpoints_does_not_warn(
    zenoh_defaults, recorded_logs, monkeypatch
) -> None:
    """A peer links to all of them, so there is nothing to warn about."""
    endpoints = ["tcp/192.0.2.10:7447", "tcp/192.0.2.11:7447"]
    _acquire(monkeypatch, ZenohConfig(mode="peer", connect=endpoints))
    assert recorded_logs.warnings == []


def test_a_client_with_one_endpoint_does_not_warn(
    zenoh_defaults, recorded_logs, monkeypatch
) -> None:
    _acquire(monkeypatch, ZenohConfig(mode="client", connect=["tcp/192.0.2.10:7447"]))
    assert recorded_logs.warnings == []


class _UnclosableSession:
    def close(self) -> None:
        raise zenoh.ZError("close timed out")


def test_close_all_empties_the_pool_even_when_a_session_will_not_close(
    zenoh_defaults, monkeypatch, recorded_logs
) -> None:
    """A session holding links to unreachable peers must not pin the pool."""
    opens = []
    monkeypatch.setattr(
        zenohservice.zenoh, "open", lambda zconfig: opens.append(zconfig) or _UnclosableSession()
    )
    pool = ZenohSessionPool()
    pool.acquire(ZenohConfig())

    pool.close_all()

    assert [event for event, _ in recorded_logs.warnings] == ["Zenoh session close failed"]
    pool.acquire(ZenohConfig())
    assert len(opens) == 2


def _memlock_limit_below(size: int) -> bool:
    limit = resource.getrlimit(resource.RLIMIT_MEMLOCK)[0]
    return limit != resource.RLIM_INFINITY and limit < size


@pytest.mark.skipif(
    _memlock_limit_below(16 * 1024 * 1024),
    reason="zenoh cannot lock its shared-memory segments under this limit",
)
def test_local_sessions_link_and_deliver_over_shared_memory(
    zenoh_defaults: None, unused_tcp_port: int, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(resource, "getrlimit", lambda _: (resource.RLIM_INFINITY,) * 2)
    endpoint = f"tcp/127.0.0.1:{unused_tcp_port}"
    payload = os.urandom(100_000)
    links_shm: list[bool] = []
    samples: list[tuple[bool, bytes]] = []
    linked = threading.Event()
    matched = threading.Event()
    received = threading.Event()

    def on_transport(event: zenoh.TransportEvent) -> None:
        if event.kind == zenoh.SampleKind.PUT:
            links_shm.append(event.transport.is_shm)  # type: ignore[attr-defined]
            linked.set()

    def on_matching(status: zenoh.MatchingStatus) -> None:
        if status.matching:
            matched.set()

    def receive(sample: zenoh.Sample) -> None:
        samples.append((sample.payload.as_shm() is not None, sample.payload.to_bytes()))
        received.set()

    listener_config = ZenohConfig(listen=[endpoint], multicast=False, gossip=False)
    dialer_config = ZenohConfig(connect=[endpoint], multicast=False, gossip=False)
    with zenoh.open(zenohservice._zenoh_config(listener_config)) as listener:
        listener.info.declare_transport_events_listener(on_transport, history=True)
        listener.declare_subscriber("shm/test", receive)
        with zenoh.open(zenohservice._zenoh_config(dialer_config)) as dialer:
            assert linked.wait(_THREAD_TIMEOUT)
            publisher = dialer.declare_publisher("shm/test")
            publisher.declare_matching_listener(on_matching)
            if publisher.matching_status.matching:  # type: ignore[attr-defined]
                matched.set()
            assert matched.wait(_THREAD_TIMEOUT)
            # The message is lost if the provider is freed before delivery.
            provider = ShmProvider.default_backend(1024 * 1024)
            buffer = provider.alloc(len(payload))
            buffer[:] = payload
            publisher.put(buffer)
            assert received.wait(_THREAD_TIMEOUT)

    assert links_shm == [True]
    assert samples == [(True, payload)]


@pytest.mark.parametrize(
    "shm",
    [
        pytest.param(
            True,
            marks=pytest.mark.skipif(
                _memlock_limit_below(
                    int(
                        zenoh.Config().get_json(
                            "transport/shared_memory/transport_optimization/pool_size"
                        )
                    )
                ),
                reason="zenoh cannot lock its shared-memory segments under this limit",
            ),
        ),
        False,
    ],
)
def test_the_shm_switch_decides_whether_a_link_uses_shared_memory(
    zenoh_defaults: None, monkeypatch: pytest.MonkeyPatch, unused_tcp_port: int, shm: bool
) -> None:
    monkeypatch.setattr(zenohservice.global_config, "zenoh_shm", shm)
    monkeypatch.setattr(resource, "getrlimit", lambda _: (resource.RLIM_INFINITY,) * 2)
    endpoint = f"tcp/127.0.0.1:{unused_tcp_port}"
    links_shm: list[bool] = []
    linked = threading.Event()

    def on_transport(event: zenoh.TransportEvent) -> None:
        if event.kind == zenoh.SampleKind.PUT:
            links_shm.append(event.transport.is_shm)  # type: ignore[attr-defined]
            linked.set()

    listener_config = ZenohConfig(listen=[endpoint], multicast=False, gossip=False)
    dialer_config = ZenohConfig(connect=[endpoint], multicast=False, gossip=False)
    with zenoh.open(zenohservice._zenoh_config(listener_config)) as listener:
        listener.info.declare_transport_events_listener(on_transport, history=True)
        with zenoh.open(zenohservice._zenoh_config(dialer_config)):
            assert linked.wait(_THREAD_TIMEOUT)

    assert links_shm == [shm]


def test_low_memlock_disables_shm_in_python_native_and_standalone_sessions(
    zenoh_defaults: None, monkeypatch: pytest.MonkeyPatch, recorded_logs: _RecordingLogger
) -> None:
    monkeypatch.setattr(sys, "platform", "linux")
    limit = 64 * 1024 * 1024
    monkeypatch.setattr(resource, "getrlimit", lambda _: (limit, resource.RLIM_INFINITY))
    cfg = ZenohConfig()
    shm_key = "transport/shared_memory/enabled"
    assert zenohservice._zenoh_config(cfg).get_json(shm_key) == "false"
    assert recorded_logs.infos == [
        (
            "Zenoh shared memory disabled",
            {"memlock_bytes": limit, "required_bytes": REQUIRED_MEMLOCK_BYTES},
        )
    ]
    wire = cfg.to_wire()
    assert wire["shm"] is False
    assert make_zenoh_config(wire).get_json(shm_key) == "false"
    assert make_zenoh_config({}).get_json(shm_key) == "false"


@pytest.mark.parametrize(
    ("system", "memlock", "n_workers"),
    [
        ("linux", REQUIRED_MEMLOCK_BYTES, 4),
        ("linux", resource.RLIM_INFINITY, 16),
        ("darwin", 8 * 1024 * 1024, 8),
    ],
)
def test_transport_optimization_stays_enabled_when_budget_is_met_or_non_linux(
    zenoh_defaults: None,
    monkeypatch: pytest.MonkeyPatch,
    recorded_logs: _RecordingLogger,
    system: str,
    memlock: int,
    n_workers: int,
) -> None:
    monkeypatch.setattr(sys, "platform", system)
    monkeypatch.setattr(resource, "getrlimit", lambda _: (memlock, memlock))
    monkeypatch.setattr(global_config, "n_workers", n_workers)

    zconfig = zenohservice._zenoh_config(ZenohConfig())

    assert zconfig.get_json("transport/shared_memory/enabled") == "true"
    assert "shm" not in ZenohConfig().to_wire()
    assert zconfig.get_json("transport/shared_memory/transport_optimization/enabled") == "true"
    assert recorded_logs.infos == []


def test_shm_off_skips_memlock_fallback_log(
    zenoh_defaults: None, monkeypatch: pytest.MonkeyPatch, recorded_logs: _RecordingLogger
) -> None:
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setattr(resource, "getrlimit", lambda _: (8 * 1024 * 1024, 8 * 1024 * 1024))
    monkeypatch.setattr(global_config, "n_workers", 4)

    zconfig = zenohservice._zenoh_config(ZenohConfig(shm=False))

    assert zconfig.get_json("transport/shared_memory/enabled") == "false"
    assert recorded_logs.infos == []


def _run_mesh_peer(peer: int, endpoints: list[str], barrier: threading.Barrier) -> None:
    # Only this child inherits the lower limit. Four active peers can exceed
    # 64 MiB even when the initial worker count is two.
    cap = 64 * 1024 * 1024
    soft, hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)
    if soft == resource.RLIM_INFINITY or soft > cap:
        resource.setrlimit(resource.RLIMIT_MEMLOCK, (cap, hard))
    global_config.update(transport="zenoh", n_workers=2, zenoh_shm=True)
    cfg = ZenohConfig(
        mode="peer",
        listen=[endpoints[peer]],
        connect=endpoints[:peer],
        multicast=False,
        gossip=True,
        connect_timeout=10,
    )
    other_peers = [other_peer for other_peer in range(len(endpoints)) if other_peer != peer]
    n_messages = 12
    received: dict[int, list[int]] = {other_peer: [] for other_peer in other_peers}
    done = threading.Event()

    def receive(sample: zenoh.Sample) -> None:
        sender = int(str(sample.key_expr).rsplit("/", 1)[1])
        received[sender].append(int.from_bytes(sample.payload.to_bytes()[:2], "big"))
        if all(len(messages) >= n_messages for messages in received.values()):
            done.set()

    # Exercise both the worker and the simulator's launch configuration.
    zconfig = zenohservice._zenoh_config(cfg) if peer % 2 else make_zenoh_config(cfg.to_wire())
    with zenoh.open(zconfig) as session:
        sub = session.declare_subscriber(f"dimos/test/shm_mesh/{peer}/*", receive)
        pubs = [
            session.declare_publisher(
                f"dimos/test/shm_mesh/{other_peer}/{peer}",
                reliability=zenoh.Reliability.RELIABLE,
                congestion_control=zenoh.CongestionControl.BLOCK,
            )
            for other_peer in other_peers
        ]
        deadline = time.monotonic() + 10
        while not all(pub.matching_status.matching for pub in pubs):
            assert time.monotonic() < deadline, f"peer {peer} did not match every subscriber"
            time.sleep(0.02)
        barrier.wait(timeout=15)
        for seq in range(n_messages):
            payload = seq.to_bytes(2, "big") + bytes(8190)
            for pub in pubs:
                pub.put(payload)
        assert done.wait(10), (peer, received)
        assert all(messages == list(range(n_messages)) for messages in received.values())
        barrier.wait(timeout=15)
        sub.undeclare()


@pytest.mark.skipif(platform.system() != "Linux", reason="Linux RLIMIT_MEMLOCK regression")
def test_four_peers_deliver_large_messages_under_64mb_memlock(
    unused_tcp_port_factory: Callable[[], int],
) -> None:
    endpoints = [f"tcp/127.0.0.1:{unused_tcp_port_factory()}" for _ in range(4)]
    ctx = multiprocessing.get_context("spawn")
    barrier = ctx.Barrier(len(endpoints))
    processes = []
    try:
        for peer in range(len(endpoints)):
            process = ctx.Process(target=_run_mesh_peer, args=(peer, endpoints, barrier))
            process.start()
            processes.append(process)
        for process in processes:
            process.join(timeout=40)
            assert process.exitcode == 0, f"{process.name}: exit code {process.exitcode}"
    finally:
        for process in processes:
            if process.is_alive():
                process.kill()
            process.join()
            process.close()


def test_different_modes_produce_different_keys() -> None:
    peer = ZenohConfig(mode="peer")
    client = ZenohConfig(mode="client")
    assert peer.session_key != client.session_key


def test_codec_round_trip_sheds_the_session(session_pool) -> None:
    """A service travels to its worker over the codec and re-acquires on the far side."""
    svc = ZenohService(session_pool=session_pool)
    svc.start()
    clone = decode(encode(svc))

    assert clone._session is None
    assert clone._session_pool is zenohservice.default_session_pool
    assert clone.config.session_key == svc.config.session_key

    clone._session_pool = session_pool  # keep the test on its own pool
    clone.start()
    assert clone.session is not None
    clone.stop()


def test_deepcopy_is_a_fresh_unstarted_service(session_pool) -> None:
    svc = ZenohService(session_pool=session_pool)
    svc.start()
    clone = copy.deepcopy(svc)
    assert clone._session is None
    assert clone.config == svc.config


def test_pubsub_round_trip_rebuilds_its_runtime(session_pool) -> None:
    pubsub = decode(encode(ZenohPubSubBase(session_pool=session_pool)))
    assert pubsub._publishers == {}
    assert pubsub._subscribers == []
    assert pubsub._drain_stops == []


def test_start_creates_session(session_pool) -> None:
    svc = ZenohService(session_pool=session_pool)
    svc.start()
    assert svc.session is not None


def test_two_services_share_session(session_pool) -> None:
    svc1 = ZenohService(session_pool=session_pool)
    svc2 = ZenohService(session_pool=session_pool)
    svc1.start()
    svc2.start()
    assert svc1.session is svc2.session


def test_a_link_wait_does_not_block_another_pooled_session(
    zenoh_defaults, session_pool, pool_threads, connect_wait, mocker
):
    ready_session = mocker.Mock(spec=zenoh.Session)
    pending_session = mocker.Mock(spec=zenoh.Session)
    mocker.patch.object(zenohservice.zenoh, "open", side_effect=[ready_session, pending_session])
    ready_config = ZenohConfig()
    assert session_pool.acquire(ready_config) is ready_session
    mocker.patch.object(zenohservice, "_await_connect", side_effect=connect_wait.wait)

    pending = pool_threads.submit(
        session_pool.acquire, ZenohConfig(connect=["tcp/192.0.2.10:7447"])
    )
    assert connect_wait.entered.wait(timeout=_THREAD_TIMEOUT)
    ready = pool_threads.submit(session_pool.acquire, ready_config)

    assert ready.result(timeout=_THREAD_TIMEOUT) is ready_session
    assert not pending.done()
    connect_wait.release.set()
    assert pending.result(timeout=_THREAD_TIMEOUT) is pending_session


def test_concurrent_callers_share_one_link_wait(
    zenoh_defaults, session_pool, pool_threads, connect_wait, mocker
):
    session = mocker.Mock(spec=zenoh.Session)
    opened = mocker.patch.object(zenohservice.zenoh, "open", return_value=session)
    waited = mocker.patch.object(zenohservice, "_await_connect", side_effect=connect_wait.wait)
    config = ZenohConfig()
    second_started = threading.Event()

    def acquire_again():
        second_started.set()
        return session_pool.acquire(config)

    first = pool_threads.submit(session_pool.acquire, config)
    assert connect_wait.entered.wait(timeout=_THREAD_TIMEOUT)
    second = pool_threads.submit(acquire_again)
    assert second_started.wait(timeout=_THREAD_TIMEOUT)
    # Python 3.10 raises its own class here, not the builtin TimeoutError.
    with pytest.raises(FutureTimeoutError):
        second.result(timeout=0.1)

    connect_wait.release.set()
    assert first.result(timeout=_THREAD_TIMEOUT) is session
    assert second.result(timeout=_THREAD_TIMEOUT) is session
    opened.assert_called_once()
    waited.assert_called_once_with(session, config)


@pytest.mark.parametrize("error_type", [zenoh.ZError, KeyboardInterrupt])
def test_a_failed_link_wait_reaches_every_caller(
    zenoh_defaults, session_pool, pool_threads, connect_wait, mocker, error_type
):
    session = mocker.Mock(spec=zenoh.Session)
    mocker.patch.object(zenohservice.zenoh, "open", return_value=session)
    waited = mocker.patch.object(zenohservice, "_await_connect", side_effect=connect_wait.wait)
    error = error_type("link inspection failed")
    connect_wait.outcome.side_effect = error
    config = ZenohConfig()

    first = pool_threads.submit(session_pool.acquire, config)
    assert connect_wait.entered.wait(timeout=_THREAD_TIMEOUT)
    second = pool_threads.submit(session_pool.acquire, config)
    connect_wait.release.set()

    assert first.exception(timeout=_THREAD_TIMEOUT) is error
    assert second.exception(timeout=_THREAD_TIMEOUT) is error
    waited.assert_called_once_with(session, config)


@pytest.mark.parametrize(
    "error", [None, zenoh.ZError("link inspection failed"), KeyboardInterrupt()]
)
def test_close_all_waits_for_link_initialization_even_when_it_fails(
    zenoh_defaults, session_pool, pool_threads, connect_wait, mocker, error
):
    session = mocker.Mock(spec=zenoh.Session)
    closed = threading.Event()
    session.close.side_effect = closed.set
    mocker.patch.object(zenohservice.zenoh, "open", return_value=session)
    mocker.patch.object(zenohservice, "_await_connect", side_effect=connect_wait.wait)
    connect_wait.outcome.side_effect = error
    close_started = threading.Event()

    def close_pool():
        close_started.set()
        session_pool.close_all()

    acquire = pool_threads.submit(session_pool.acquire, ZenohConfig())
    assert connect_wait.entered.wait(timeout=_THREAD_TIMEOUT)
    close = pool_threads.submit(close_pool)
    assert close_started.wait(timeout=_THREAD_TIMEOUT)
    assert not closed.wait(timeout=0.1)

    connect_wait.release.set()
    assert acquire.exception(timeout=_THREAD_TIMEOUT) is error
    close.result(timeout=_THREAD_TIMEOUT)
    session.close.assert_called_once_with()


def test_reopening_a_session_performs_a_fresh_link_wait(zenoh_defaults, session_pool, mocker):
    first = mocker.Mock(spec=zenoh.Session)
    reopened = mocker.Mock(spec=zenoh.Session)
    mocker.patch.object(zenohservice.zenoh, "open", side_effect=[first, reopened])
    waited = mocker.patch.object(zenohservice, "_await_connect")
    config = ZenohConfig()

    assert session_pool.acquire(config) is first
    assert session_pool.acquire(config) is first
    waited.assert_called_once_with(first, config)
    session_pool.close_all()

    assert session_pool.acquire(config) is reopened
    assert session_pool.acquire(config) is reopened
    assert waited.call_args_list == [mocker.call(first, config), mocker.call(reopened, config)]
    first.close.assert_called_once_with()


def test_acquire_after_fork_raises(session_pool, mocker) -> None:
    mocker.patch("dimos.protocol.service.zenohservice.zenoh.open", return_value=mocker.MagicMock())
    config = ZenohConfig()
    session_pool.acquire(config)

    mocker.patch("os.getpid", return_value=os.getpid() + 1)
    with pytest.raises(RuntimeError, match="does not survive fork"):
        session_pool.acquire(config)


def test_stop_does_not_close_shared_session(session_pool) -> None:
    svc1 = ZenohService(session_pool=session_pool)
    svc2 = ZenohService(session_pool=session_pool)
    svc1.start()
    svc2.start()
    svc1.stop()
    # svc2's session should still be valid
    assert svc2.session is not None


def test_session_before_start_raises(session_pool) -> None:
    svc = ZenohService(session_pool=session_pool)
    with pytest.raises(RuntimeError, match="not initialized"):
        svc.session  # noqa: B018


def test_start_is_idempotent(session_pool) -> None:
    svc = ZenohService(session_pool=session_pool)
    svc.start()
    session1 = svc.session
    svc.start()
    session2 = svc.session
    assert session1 is session2
