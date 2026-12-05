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
from contextlib import ExitStack
import threading

import pytest

from dimos.core.global_config import global_config
from dimos.protocol.rpc.zenohrpc import ZenohRPC
from dimos.protocol.service.zenohservice import ZenohSessionPool


@pytest.fixture
def session_pool() -> Iterator[ZenohSessionPool]:
    pool = ZenohSessionPool()
    try:
        yield pool
    finally:
        pool.close_all()


def test_default_key_prefix_uses_dimos_rpc(session_pool: ZenohSessionPool) -> None:
    rpc = ZenohRPC(session_pool=session_pool)

    assert rpc.domain == ""
    assert rpc.key_prefix == "dimos/rpc/"
    assert rpc._rpc_key("Coordinator/ping") == "dimos/rpc/Coordinator/ping"
    assert rpc._rpc_key("/Coordinator/ping") == "dimos/rpc/Coordinator/ping"


def test_inherits_global_zenoh_domain(
    monkeypatch: pytest.MonkeyPatch, session_pool: ZenohSessionPool
) -> None:
    monkeypatch.setattr(global_config, "zenoh_domain", "office-2.a_b")
    rpc = ZenohRPC(session_pool=session_pool)

    assert rpc.domain == "office-2.a_b"
    assert rpc.key_prefix == "dimos-domains/office-2.a_b/rpc/"
    assert rpc._rpc_key("Coordinator/ping") == "dimos-domains/office-2.a_b/rpc/Coordinator/ping"


def test_explicit_empty_domain_overrides_global_config(
    monkeypatch: pytest.MonkeyPatch, session_pool: ZenohSessionPool
) -> None:
    monkeypatch.setattr(global_config, "zenoh_domain", "office2")
    rpc = ZenohRPC(session_pool=session_pool, domain="")

    assert rpc.domain == ""
    assert rpc.key_prefix == "dimos/rpc/"
    assert rpc._rpc_key("hosts/h1/describe") == "dimos/rpc/hosts/h1/describe"


@pytest.mark.parametrize("bad_domain", ["a/b", "*", "alpha beta", "dom$1"])
def test_rejects_invalid_domain(bad_domain: str, session_pool: ZenohSessionPool) -> None:
    with pytest.raises(ValueError, match="Invalid zenoh domain"):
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


def test_domain_is_snapshotted_at_construction(
    monkeypatch: pytest.MonkeyPatch, session_pool: ZenohSessionPool
) -> None:
    monkeypatch.setattr(global_config, "zenoh_domain", "alpha")
    with ExitStack() as cleanup:
        server = ZenohRPC(session_pool=session_pool)
        client = ZenohRPC(session_pool=session_pool)
        server.start()
        cleanup.callback(server.stop)
        client.start()
        cleanup.callback(client.stop)

        monkeypatch.setattr(global_config, "zenoh_domain", "beta")
        cleanup.callback(server.serve_rpc(lambda: "still-alpha", "Coordinator/ping"))

        result, unsub = client.call_sync("Coordinator/ping", ([], {}), rpc_timeout=2.0)
        unsub()
        assert result == "still-alpha"

        beta_client = ZenohRPC(session_pool=session_pool)
        beta_client.start()
        cleanup.callback(beta_client.stop)
        with pytest.raises(TimeoutError):
            beta_client.call_sync("Coordinator/ping", ([], {}), rpc_timeout=0.2)
