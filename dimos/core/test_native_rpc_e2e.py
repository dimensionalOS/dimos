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

"""Python calls the rpcs of a rust module (the SDK's rpc_counter example) over each transport."""

from __future__ import annotations

from collections.abc import Iterator
import json
from pathlib import Path
import shutil
import subprocess
import time

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.global_config import global_config
from dimos.core.native_module import NativeModule, NativeModuleConfig, native_rpc
from dimos.core.transport_factory import rpc_backend

pytestmark = pytest.mark.native_e2e

SDK = DIMOS_PROJECT_ROOT / "native" / "rust" / "dimos-module"


@pytest.fixture(scope="module")
def counter_binary() -> Path:
    if shutil.which("cargo") is None:
        pytest.skip("building the rust example needs cargo")
    built = subprocess.run(
        ["cargo", "build", "--example", "rpc_counter", "--message-format=json"],
        cwd=SDK,
        check=True,
        capture_output=True,
        text=True,
    )
    for line in built.stdout.splitlines():
        msg = json.loads(line)
        if msg.get("reason") == "compiler-artifact" and msg["target"]["name"] == "rpc_counter":
            return Path(msg["executable"])
    raise AssertionError("cargo built no rpc_counter executable")


class CounterConfig(NativeModuleConfig):
    stdin_config: bool = True


class Counter(NativeModule):
    config: CounterConfig

    @native_rpc
    def add(self, amount: float) -> float: ...

    @native_rpc
    def describe(self, label: str, digits: int) -> str: ...

    @native_rpc
    def fail(self, message: str) -> None: ...


def wait_until_served(module: Counter, timeout: float = 30.0) -> None:
    """The process subscribes after it starts, so an early call would go unheard."""
    deadline = time.monotonic() + timeout
    while True:
        try:
            module.rpc.call_sync(f"{module._rpc_address}/add", ((0,), {}), rpc_timeout=0.5)
            return
        except TimeoutError:
            if time.monotonic() > deadline:
                raise


@pytest.fixture(params=["lcm", "zenoh"])
def counter(request, counter_binary: Path, monkeypatch) -> Iterator[Counter]:
    monkeypatch.setattr(global_config, "transport", request.param)
    module = Counter(executable=str(counter_binary))
    module.start()
    try:
        wait_until_served(module)
        yield module
    finally:
        module.stop()


def test_calls_reach_the_rust_module_and_keep_its_state(counter: Counter) -> None:
    assert counter.add(2) == 2.0
    assert counter.add(amount=0.5) == 2.5
    assert counter.describe("count", digits=1) == "count=2.5"


def test_a_handler_error_raises_on_the_caller(counter: Counter) -> None:
    with pytest.raises(RuntimeError, match="out of cheese"):
        counter.fail("out of cheese")


def test_bad_arguments_raise_type_error(counter: Counter) -> None:
    with pytest.raises(TypeError, match="amount"):
        counter.add()
    with pytest.raises(TypeError, match="unexpected keyword argument 'nope'"):
        counter.add(1, nope=2)
    with pytest.raises(TypeError, match="amount"):
        counter.add("lots")


def test_another_process_calls_the_rust_module(counter: Counter) -> None:
    client = rpc_backend()()
    client.start()
    try:
        result, _ = client.call_sync(f"{counter._rpc_address}/add", ((4,), {}))
        assert result == 4.0
        client.call_nowait(f"{counter._rpc_address}/add", ((1,), {}))
        deadline = time.monotonic() + 5
        while counter.add(0) != 5.0:
            assert time.monotonic() < deadline, "the nowait call never landed"
            time.sleep(0.05)
    finally:
        client.stop()
