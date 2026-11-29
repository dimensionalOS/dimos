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

import atexit

from IPython.core.completer import provisionalcompleter
from IPython.core.interactiveshell import InteractiveShell
import pytest
from pytest_mock import MockerFixture
from traitlets.config import Config

from dimos.core.coordination.blueprints import DisabledModuleProxy
from dimos.core.coordination.python_worker import Actor
from dimos.core.demos.stress_test_module import StressTestModule
from dimos.core.module import Module
from dimos.core.rpc_client import AsyncSpecProxy, RPCClient
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.rpc.spec import ORCHESTRATION_METHODS, RPCSpec


@pytest.fixture
def proxy(mocker):
    transport = mocker.Mock(spec=RPCSpec)
    return RPCClient(None, StressTestModule, rpc=transport), transport


@pytest.fixture
def ipython(proxy, tmp_path):
    client, _ = proxy
    shell = InteractiveShell(
        user_ns={"motion": client},
        ipython_dir=str(tmp_path),
        config=Config({"HistoryManager": {"enabled": False}}),
    )
    try:
        yield shell
    finally:
        shell.cleanup()
        atexit.unregister(shell.atexit_operations)
        shell.atexit_operations()


def test_dir_exposes_only_rpcs_without_transport_calls(proxy):
    client, transport = proxy

    names = dir(client)

    assert names == sorted(StressTestModule.rpcs)
    assert transport.mock_calls == []


def test_old_names_only_rpc_descriptors_hide_lifecycle_methods(mocker):
    backend = mocker.Mock(spec=RPCSpec)
    names = {"ping", *ORCHESTRATION_METHODS}
    client = RPCClient(None, None, "old", names, rpc=backend)
    assert dir(client) == ["ping"]
    assert all(not hasattr(client, name) for name in ORCHESTRATION_METHODS)
    assert backend.mock_calls == []


def test_plain_method_override_is_a_clear_error(mocker: MockerFixture) -> None:
    plain_start = type("PlainStart", (Module,), {"start": lambda self: None})
    actor = Actor(None, plain_start, worker_id=0)
    client = RPCClient(actor, plain_start, rpc=mocker.Mock(spec=RPCSpec))

    with pytest.raises(AttributeError, match="reserved for orchestration"):
        client.start  # noqa: B018


def test_ipython_completes_rpc_without_transport_calls(ipython, proxy):
    _, transport = proxy

    with provisionalcompleter():
        completions = list(ipython.Completer.completions("motion.ec", len("motion.ec")))

    assert "echo" in {completion.text for completion in completions}
    assert transport.mock_calls == []


def test_ipython_completes_only_rpcs_without_transport_calls(ipython, proxy):
    _, transport = proxy

    with provisionalcompleter():
        completions = list(ipython.Completer.completions("motion.", len("motion.")))

    assert {completion.text.lstrip(".") for completion in completions} == set(StressTestModule.rpcs)
    assert transport.mock_calls == []


def test_async_spec_proxy_roundtrip_keeps_its_async_methods() -> None:
    proxy = AsyncSpecProxy(DisabledModuleProxy("SomeSpec"), frozenset({"foo"}))
    restored = decode(encode(proxy))
    assert type(restored) is AsyncSpecProxy
    assert object.__getattribute__(restored, "_async_methods") == frozenset({"foo"})
    assert isinstance(object.__getattribute__(restored, "_inner"), DisabledModuleProxy)
