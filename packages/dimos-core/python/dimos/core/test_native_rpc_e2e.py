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

"""Python starts, calls and stops a rust module (the SDK's rpc_counter example) over each transport."""

from __future__ import annotations

from collections.abc import Iterator
import json
from pathlib import Path
import queue
import shutil
import subprocess
import threading

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.global_config import global_config
from dimos.core.module_events import ModuleEvent, ModuleEventWatcher
from dimos.core.native_module import NativeModule, NativeModuleConfig, native_rpc
from dimos.core.transport_factory import rpc_backend

pytestmark = pytest.mark.native_e2e

SDK = DIMOS_PROJECT_ROOT / "packages" / "dimos-core" / "crates" / "dimos-module"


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
    stop_marker: str
    fail_start: bool = False
    # No limits: a slow machine must not fail a run that would pass.
    default_rpc_timeout: float = threading.TIMEOUT_MAX
    rpc_timeouts: dict[str, float] = {}
    shutdown_timeout: float = threading.TIMEOUT_MAX


class Counter(NativeModule):
    config: CounterConfig

    @native_rpc
    def add(self, amount: float) -> float: ...

    @native_rpc
    def describe(self, label: str, digits: int) -> str: ...

    @native_rpc
    def fail(self, message: str) -> None: ...

    @native_rpc
    def started(self) -> bool: ...


@pytest.fixture(params=["lcm", "zenoh"])
def transport(request, monkeypatch) -> str:
    monkeypatch.setattr(global_config, "transport", request.param)
    return str(request.param)


@pytest.fixture
def stop_marker(tmp_path: Path) -> Path:
    return tmp_path / "stopped"


@pytest.fixture
def counter(transport: str, counter_binary: Path, stop_marker: Path) -> Iterator[Counter]:
    module = Counter(
        executable=str(counter_binary), stop_marker=str(stop_marker), instance_name="counter"
    )
    try:
        # As the coordinator does: build() launches the process, then the module's start rpc is called.
        module.build()
        client = rpc_backend()()
        client.start()
        try:
            client.call_sync("counter/start", ((), {}))
        finally:
            client.stop()
        yield module
    finally:
        module.stop()


def test_start_runs_the_rust_start_before_returning(counter: Counter) -> None:
    assert counter.started() is True


def test_the_start_of_a_rust_module_is_published(counter: Counter) -> None:
    events: queue.Queue[ModuleEvent] = queue.Queue()
    watcher = ModuleEventWatcher(events.put, "counter")
    watcher.start()
    try:
        started = events.get(timeout=10)
    finally:
        watcher.stop()
    assert (started.event, started.name) == ("module_started", "counter")


def test_the_stop_rpc_runs_the_rust_stop_and_replies(counter: Counter, stop_marker: Path) -> None:
    counter.add(3)
    # The stop rpc Python's stop() sends: its reply arrives once the Rust stop has run.
    result, _ = counter.rpc.call_sync("counter/stop", ((), {}))
    assert result is None
    assert stop_marker.read_text() == "stopped at 3"


def test_a_failing_rust_start_raises_from_start(
    transport: str, counter_binary: Path, stop_marker: Path
) -> None:
    module = Counter(executable=str(counter_binary), stop_marker=str(stop_marker), fail_start=True)
    try:
        with pytest.raises(RuntimeError, match="refusing to start"):
            module.start()
    finally:
        module.stop()
    assert not stop_marker.exists(), "stop runs only after a successful start"


class CounterMissingAStub(NativeModule):
    config: CounterConfig

    @native_rpc
    def add(self, amount: float) -> float: ...


def test_start_raises_when_the_rpcs_registered_differ_from_the_stubs(
    transport: str, counter_binary: Path, stop_marker: Path
) -> None:
    module = CounterMissingAStub(executable=str(counter_binary), stop_marker=str(stop_marker))
    try:
        with pytest.raises(RuntimeError, match="serves rpcs"):
            module.start()
        # A retry relaunches and checks again, never reusing the process that failed.
        with pytest.raises(RuntimeError, match="serves rpcs"):
            module.start()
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
        result, _ = client.call_sync("counter/add", ((4,), {}))
        assert result == 4.0
    finally:
        client.stop()


@pytest.fixture(scope="module")
def cpp_probe_binary() -> Path:
    if shutil.which("nix") is None:
        pytest.skip("building the C++ example needs nix")
    built = subprocess.run(
        [
            "nix",
            "build",
            f"path:{DIMOS_PROJECT_ROOT / 'native' / 'cpp'}#examples",
            "--no-link",
            "--print-out-paths",
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return Path(built.stdout.strip()) / "bin" / "lifecycle_probe"


class ProbeConfig(NativeModuleConfig):
    stdin_config: bool = True
    marker: str
    # No limits: a slow machine must not fail a run that would pass.
    default_rpc_timeout: float = threading.TIMEOUT_MAX
    rpc_timeouts: dict[str, float] = {}
    shutdown_timeout: float = threading.TIMEOUT_MAX


class CppProbe(NativeModule):
    config: ProbeConfig


def test_a_cpp_module_serves_its_start_and_stop(
    transport: str, cpp_probe_binary: Path, tmp_path: Path
) -> None:
    marker = tmp_path / "marker"
    module = CppProbe(executable=str(cpp_probe_binary), marker=str(marker), instance_name="probe")
    try:
        module.build()
        assert not marker.exists(), "build launches it, start runs it"
        module.start()
    finally:
        module.stop()
    # stop answers only after the module tore down.
    assert marker.read_text() == "handled, stopped"


def test_a_cpp_module_stopped_before_start_never_runs(
    transport: str, cpp_probe_binary: Path, tmp_path: Path
) -> None:
    marker = tmp_path / "marker"
    module = CppProbe(executable=str(cpp_probe_binary), marker=str(marker), instance_name="probe")
    module.build()
    module.stop()
    assert marker.read_text() == "stopped"
