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

from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from pathlib import Path
import threading
from typing import Any

import pytest

from dimos.core.domain_id import default_domain_id
from dimos.core.global_config import global_config
from dimos.protocol.rpc.zenohrpc import ZenohRPC
from dimos.protocol.service.zenohservice import ZenohSessionPool
from dimos.utils.testing.domain_process import run_domain_probe


@pytest.fixture
def session_pool() -> Iterator[ZenohSessionPool]:
    pool = ZenohSessionPool()
    try:
        yield pool
    finally:
        pool.close_all()


def _rpc_keys(method: str, domain: str | None = None) -> list[str]:
    rpc = ZenohRPC(domain=domain)
    key = rpc.call_address(method)["key"]
    assert rpc.call_address("/" + method)["key"] == key
    return [rpc.domain, rpc.key_prefix, key]


def test_rpc_keys_use_the_process_domain(tmp_path: Path) -> None:
    generated = default_domain_id(tmp_path)
    method = "Coordinator/ping"
    for env, domain, prefix in [
        ({}, generated, f"dimos-domains/{generated}/rpc/"),
        ({"DIMOS_DOMAIN_ID": ""}, "", "dimos/rpc/"),
        ({"ZENOH_DOMAIN": "office-2.a_b"}, "office-2.a_b", "dimos-domains/office-2.a_b/rpc/"),
    ]:
        assert run_domain_probe(_rpc_keys, method, cwd=tmp_path, env=env) == [
            domain,
            prefix,
            prefix + method,
        ]


def test_explicit_empty_domain_overrides_global_config(tmp_path: Path) -> None:
    assert run_domain_probe(
        _rpc_keys, "hosts/h1/describe", "", cwd=tmp_path, env={"ZENOH_DOMAIN": "office2"}
    ) == ["", "dimos/rpc/", "dimos/rpc/hosts/h1/describe"]


@pytest.mark.parametrize("bad_domain", ["a/b", "*", "alpha beta", "dom$1"])
def test_rejects_invalid_domain(bad_domain: str, session_pool: ZenohSessionPool) -> None:
    with pytest.raises(ValueError, match="Invalid domain id"):
        ZenohRPC(session_pool=session_pool, domain=bad_domain)


def test_domains_isolate_sync_and_nowait_rpcs(session_pool: ZenohSessionPool) -> None:
    alpha_nowait = threading.Event()
    beta_nowait = threading.Event()

    with ExitStack() as cleanup:
        alpha_srv = ZenohRPC(session_pool=session_pool, domain="alpha")
        beta_srv = ZenohRPC(session_pool=session_pool, domain="beta")
        default_srv = ZenohRPC(session_pool=session_pool, domain="")
        alpha_cli = ZenohRPC(session_pool=session_pool, domain="alpha")
        beta_cli = ZenohRPC(session_pool=session_pool, domain="beta")
        default_cli = ZenohRPC(session_pool=session_pool, domain="")
        gamma_cli = ZenohRPC(session_pool=session_pool, domain="gamma")
        for endpoint in (
            alpha_srv,
            beta_srv,
            default_srv,
            alpha_cli,
            beta_cli,
            default_cli,
            gamma_cli,
        ):
            endpoint.start()
            cleanup.callback(endpoint.stop)

        cleanup.callback(alpha_srv.serve_rpc(lambda: "from-alpha", "Coordinator/ping"))
        cleanup.callback(beta_srv.serve_rpc(lambda: "from-beta", "Coordinator/ping"))
        cleanup.callback(default_srv.serve_rpc(lambda: "from-default", "Coordinator/ping"))
        cleanup.callback(alpha_srv.serve_rpc(alpha_nowait.set, "Worker/notify"))
        cleanup.callback(beta_srv.serve_rpc(beta_nowait.set, "Worker/notify"))

        alpha_res, unsub_a = alpha_cli.call_sync("Coordinator/ping", ([], {}), rpc_timeout=2.0)
        unsub_a()
        beta_res, unsub_b = beta_cli.call_sync("Coordinator/ping", ([], {}), rpc_timeout=2.0)
        unsub_b()
        default_res, unsub_d = default_cli.call_sync("Coordinator/ping", ([], {}), rpc_timeout=2.0)
        unsub_d()

        assert alpha_res == "from-alpha"
        assert beta_res == "from-beta"
        assert default_res == "from-default"

        with pytest.raises(TimeoutError):
            gamma_cli.call_sync("Coordinator/ping", ([], {}), rpc_timeout=0.2)

        beta_cli.call_nowait("Worker/notify", ([], {}))
        assert beta_nowait.wait(timeout=2.0)
        assert not alpha_nowait.is_set()


def test_domain_is_snapshotted_at_construction(tmp_path: Path) -> None:
    run_domain_probe(_check_existing_client, cwd=tmp_path, env={"ZENOH_DOMAIN": "alpha"})


def _check_existing_client() -> None:
    with ExitStack() as cleanup:
        session_pool = ZenohSessionPool()
        cleanup.callback(session_pool.close_all)
        server = ZenohRPC(session_pool=session_pool)
        client = ZenohRPC(session_pool=session_pool)
        server.start()
        cleanup.callback(server.stop)
        client.start()
        cleanup.callback(client.stop)

        global_config.update(zenoh_domain="beta")
        cleanup.callback(server.serve_rpc(lambda: "still-alpha", "Coordinator/ping"))

        result, unsub = client.call_sync("Coordinator/ping", ([], {}), rpc_timeout=2.0)
        unsub()
        assert result == "still-alpha"

        beta_client = ZenohRPC(session_pool=session_pool)
        beta_client.start()
        cleanup.callback(beta_client.stop)
        with pytest.raises(TimeoutError):
            beta_client.call_sync("Coordinator/ping", ([], {}), rpc_timeout=0.2)


def test_serve_rpc_unsubscribe_is_idempotent(session_pool: ZenohSessionPool) -> None:
    rpc = ZenohRPC(session_pool=session_pool, domain="unsub-idempotent")
    rpc.start()
    try:
        unsub = rpc.serve_rpc(lambda: "ok", "Demo/ping")
        unsub()
        unsub()
        assert rpc._queryables == []
    finally:
        rpc.stop()


def test_serve_rpc_unsubscribe_after_stop_is_noop(session_pool: ZenohSessionPool) -> None:
    rpc = ZenohRPC(session_pool=session_pool, domain="unsub-after-stop")
    rpc.start()
    unsub = rpc.serve_rpc(lambda: "ok", "Demo/ping")
    rpc.stop()
    unsub()
    assert rpc._queryables == []


def test_serve_rpc_concurrent_unsubscribe(session_pool: ZenohSessionPool) -> None:
    rpc = ZenohRPC(session_pool=session_pool, domain="unsub-concurrent")
    rpc.start()
    try:
        unsub = rpc.serve_rpc(lambda: "ok", "Demo/ping")
        n_threads = 8
        barrier = threading.Barrier(n_threads, timeout=5.0)

        def race() -> None:
            barrier.wait()
            unsub()

        submitted = False
        with ThreadPoolExecutor(max_workers=n_threads) as pool:
            try:
                futures = [pool.submit(race) for _ in range(n_threads)]
                submitted = True
            finally:
                if not submitted:
                    barrier.abort()
            for future in futures:
                future.result(timeout=5.0)

        assert rpc._queryables == []
    finally:
        rpc.stop()


def test_serve_rpc_after_stop_does_not_leak_queryable(session_pool: ZenohSessionPool) -> None:
    server = ZenohRPC(session_pool=session_pool, domain="serve-after-stop")
    client = ZenohRPC(session_pool=session_pool, domain="serve-after-stop")
    server.start()
    client.start()
    try:
        server.stop()
        unsub = server.serve_rpc(lambda: "leaked", "Demo/ping")
        assert server._queryables == []
        unsub()

        with pytest.raises(TimeoutError):
            client.call_sync("Demo/ping", ([], {}), rpc_timeout=0.2)
    finally:
        client.stop()


def test_serve_rpc_racing_with_stop_undeclares_queryable(
    session_pool: ZenohSessionPool, monkeypatch: pytest.MonkeyPatch
) -> None:
    server = ZenohRPC(session_pool=session_pool, domain="serve-stop-race")
    client = ZenohRPC(session_pool=session_pool, domain="serve-stop-race")
    server.start()
    client.start()
    try:
        real_session = server.session

        class RacingSession:
            def declare_queryable(self, *args: Any, **kwargs: Any) -> Any:
                queryable = real_session.declare_queryable(*args, **kwargs)
                server.stop()
                return queryable

        monkeypatch.setattr(server, "_session", RacingSession())
        unsub = server.serve_rpc(lambda: "raced", "Demo/ping")
        assert server._queryables == []
        unsub()

        with pytest.raises(TimeoutError):
            client.call_sync("Demo/ping", ([], {}), rpc_timeout=0.2)
    finally:
        server.stop()
        client.stop()


def test_serve_rpc_racing_with_stop_and_restart_undeclares_stale_queryable(
    session_pool: ZenohSessionPool, monkeypatch: pytest.MonkeyPatch
) -> None:
    server = ZenohRPC(session_pool=session_pool, domain="serve-restart-race")
    client = ZenohRPC(session_pool=session_pool, domain="serve-restart-race")
    server.start()
    client.start()
    try:
        real_session = server.session

        class RestartingSession:
            def declare_queryable(self, *args: Any, **kwargs: Any) -> Any:
                queryable = real_session.declare_queryable(*args, **kwargs)
                server.stop()
                server.start()
                return queryable

        monkeypatch.setattr(server, "_session", RestartingSession())
        stale_unsub = server.serve_rpc(lambda: "stale", "Demo/ping")
        assert server._queryables == []
        stale_unsub()

        fresh_unsub = server.serve_rpc(lambda: "fresh", "Demo/ping")
        try:
            result, call_unsub = client.call_sync("Demo/ping", ([], {}), rpc_timeout=2.0)
            call_unsub()
            assert result == "fresh"
        finally:
            fresh_unsub()
    finally:
        server.stop()
        client.stop()


def test_on_query_drops_query_when_stopping(
    session_pool: ZenohSessionPool, monkeypatch: pytest.MonkeyPatch
) -> None:
    server = ZenohRPC(session_pool=session_pool, domain="drop-when-stopping")
    server.start()
    captured: list[object] = []
    real_session = server.session

    class CapturingSession:
        def declare_queryable(self, key: str, callback: Any, **kwargs: Any) -> Any:
            captured.append(callback)
            return real_session.declare_queryable(key, callback, **kwargs)

    monkeypatch.setattr(server, "_session", CapturingSession())
    server.serve_rpc(lambda: "ok", "Demo/ping")
    server.stop()

    dropped = False

    class FakeQuery:
        def drop(self) -> None:
            nonlocal dropped
            dropped = True

    on_query = captured[0]
    assert callable(on_query)
    on_query(FakeQuery())
    assert dropped is True
