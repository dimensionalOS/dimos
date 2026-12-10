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

from collections.abc import Callable
from contextlib import ExitStack
from typing import Any
from unittest.mock import create_autospec

import pytest
from pytest_mock import MockerFixture

from dimos.core.coordination.coordinator_rpc import (
    CoordinatorAlreadyRunningError,
    CoordinatorRPC,
)
from dimos.core.global_config import global_config
from dimos.protocol.rpc.spec import RPCSpec


def _before_retry() -> None:
    """Spec for the `before_retry` hook `CoordinatorRPC.connect` accepts."""


def test_connect_retries_when_coordinator_becomes_ready(mocker) -> None:
    rpc = mocker.Mock()
    rpc.call_sync.side_effect = [
        TimeoutError("coordinator not ready"),
        ("pong", mocker.Mock()),
    ]
    backend = mocker.Mock(return_value=rpc)
    mocker.patch(
        "dimos.core.coordination.coordinator_rpc.rpc_backend",
        return_value=backend,
    )
    mocker.patch(
        "dimos.core.coordination.coordinator_rpc.time.monotonic",
        side_effect=[10.0, 10.0, 10.25],
    )

    client = CoordinatorRPC.connect(timeout=1.0)

    assert client.rpc is rpc
    assert rpc.call_sync.call_count == 2
    assert [call.kwargs["rpc_timeout"] for call in rpc.call_sync.call_args_list] == [
        0.25,
        0.25,
    ]
    rpc.stop.assert_not_called()


def test_connect_stops_transport_after_retry_budget_expires(mocker) -> None:
    rpc = mocker.Mock()
    rpc.call_sync.side_effect = TimeoutError("coordinator not ready")
    backend = mocker.Mock(return_value=rpc)
    mocker.patch(
        "dimos.core.coordination.coordinator_rpc.rpc_backend",
        return_value=backend,
    )
    mocker.patch(
        "dimos.core.coordination.coordinator_rpc.time.monotonic",
        side_effect=[10.0, 10.0, 11.0],
    )

    with pytest.raises(TimeoutError, match="did not respond within 1.0 seconds"):
        CoordinatorRPC.connect(timeout=1.0)

    rpc.stop.assert_called_once_with()


def test_connect_runs_before_retry_after_each_unanswered_ping(mocker: MockerFixture) -> None:
    rpc = create_autospec(RPCSpec, spec_set=True, instance=True)
    rpc.call_sync.side_effect = [
        TimeoutError("coordinator not ready"),
        TimeoutError("coordinator not ready"),
        ("pong", lambda: None),
    ]
    mocker.patch(
        "dimos.core.coordination.coordinator_rpc.rpc_backend",
        autospec=True,
        spec_set=True,
        return_value=create_autospec(RPCSpec, spec_set=True, return_value=rpc),
    )
    mocker.patch(
        "dimos.core.coordination.coordinator_rpc.time.monotonic",
        autospec=True,
        spec_set=True,
        side_effect=[10.0, 10.0, 10.25, 10.5],
    )
    before_retry = create_autospec(_before_retry, spec_set=True)

    client = CoordinatorRPC.connect(timeout=1.0, before_retry=before_retry)

    assert client.rpc is rpc
    assert before_retry.call_count == 2
    rpc.stop.assert_not_called()


def test_connect_gives_up_when_before_retry_raises(mocker: MockerFixture) -> None:
    rpc = create_autospec(RPCSpec, spec_set=True, instance=True)
    rpc.call_sync.side_effect = TimeoutError("coordinator not ready")
    mocker.patch(
        "dimos.core.coordination.coordinator_rpc.rpc_backend",
        autospec=True,
        spec_set=True,
        return_value=create_autospec(RPCSpec, spec_set=True, return_value=rpc),
    )
    before_retry = create_autospec(
        _before_retry, spec_set=True, side_effect=RuntimeError("dimos exited with 1")
    )

    with pytest.raises(RuntimeError, match="dimos exited with 1"):
        CoordinatorRPC.connect(timeout=60.0, before_retry=before_retry)

    before_retry.assert_called_once_with()
    rpc.stop.assert_called_once_with()


def test_serve_and_connect_use_selected_rpc_name(mocker) -> None:
    server_rpc = mocker.Mock()
    client_rpc = mocker.Mock()
    client_rpc.call_sync.return_value = ("pong", mocker.Mock())
    backend = mocker.Mock(side_effect=[server_rpc, client_rpc])
    mocker.patch(
        "dimos.core.coordination.coordinator_rpc.rpc_backend",
        return_value=backend,
    )
    ensure = mocker.patch.object(CoordinatorRPC, "_ensure_no_existing_service")
    coordinator = mocker.Mock()
    name = "runs/run-1/hosts/host-a/coordinator"

    server = CoordinatorRPC.serve(coordinator, name=name)
    client = CoordinatorRPC.connect(timeout=1.0, name=name)
    result = client.call("ping")

    ensure.assert_called_once_with(server_rpc, name)
    server_rpc.serve_module_rpc.assert_called_once_with(coordinator, name=name)
    assert server.name == name
    assert client.name == name
    assert result == "pong"
    assert client_rpc.call_sync.call_args_list == [
        mocker.call(f"{name}/ping", ([], {}), rpc_timeout=0.25),
        mocker.call(f"{name}/ping", ([], {}), rpc_timeout=None),
    ]


class _FakeCoordinator:
    def __init__(self, label: str) -> None:
        self._label = label

    def ping(self) -> str:
        return "pong"

    def whoami(self) -> str:
        return self._label

    @property
    def rpcs(self) -> dict[str, Callable[..., Any]]:
        return {
            "ping": self.ping,
            "whoami": self.whoami,
        }


def test_zenoh_domains_isolate_default_coordinator_rpc(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(global_config, "transport", "zenoh")
    with ExitStack() as cleanup:
        monkeypatch.setattr(global_config, "zenoh_domain", "alpha")
        alpha_server = CoordinatorRPC.serve(_FakeCoordinator("alpha"))
        cleanup.callback(alpha_server.stop)

        # A second coordinator on a different domain coexists without colliding.
        monkeypatch.setattr(global_config, "zenoh_domain", "beta")
        beta_server = CoordinatorRPC.serve(_FakeCoordinator("beta"))
        cleanup.callback(beta_server.stop)

        # Clients attach strictly to their own domain.
        monkeypatch.setattr(global_config, "zenoh_domain", "alpha")
        alpha_client = CoordinatorRPC.connect(timeout=2.0)
        cleanup.callback(alpha_client.stop)
        assert alpha_client.call("whoami") == "alpha"

        monkeypatch.setattr(global_config, "zenoh_domain", "beta")
        beta_client = CoordinatorRPC.connect(timeout=2.0)
        cleanup.callback(beta_client.stop)
        assert beta_client.call("whoami") == "beta"

        # A third domain (and the default domain) cannot see alpha or beta.
        monkeypatch.setattr(global_config, "zenoh_domain", "gamma")
        with pytest.raises(TimeoutError):
            CoordinatorRPC.connect(timeout=0.3)

        monkeypatch.setattr(global_config, "zenoh_domain", "")
        with pytest.raises(TimeoutError):
            CoordinatorRPC.connect(timeout=0.3)

        # Duplicate Coordinator inside the SAME domain is still rejected.
        monkeypatch.setattr(global_config, "zenoh_domain", "alpha")
        with pytest.raises(CoordinatorAlreadyRunningError, match="domain 'alpha'"):
            CoordinatorRPC.reserve(CoordinatorRPC.NAME)
