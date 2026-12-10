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

"""A python native module's @rpc methods, called through its wrapper like any rpc."""

from __future__ import annotations

import ast
from collections.abc import Iterator
import inspect
from pathlib import Path
import sys

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.core import rpc as module_rpc
from dimos.core.global_config import global_config
from dimos.core.native_module import NativeModuleConfig
from dimos.native_python import process as native_python
from dimos.native_python.module import PythonNativeModule
from dimos.native_python.process import NativeProcess, rpc


class CounterProcess(NativeProcess):
    total = 0.0

    def start(self) -> None:
        if self.config.get("fail_start"):
            raise RuntimeError("refusing to start")

    def stop(self) -> None:
        Path(self.config["stop_marker"]).write_text(f"stopped at {self.total:g}")

    @rpc
    def add(self, amount: float) -> float:
        self.total += amount
        return self.total

    @rpc
    def describe(self, label: str, digits: int = 2) -> str:
        return f"{label}={self.total:.{digits}f}"

    @rpc
    def fail(self, message: str) -> None:
        raise ValueError(message)

    def not_an_rpc(self) -> None: ...


class CounterConfig(NativeModuleConfig):
    stdin_config: bool = True
    stop_marker: str
    fail_start: bool = False


class Counter(PythonNativeModule):
    config: CounterConfig
    process_class = CounterProcess


@pytest.fixture
def executable(tmp_path: Path) -> str:
    script = tmp_path / "counter"
    script.write_text(
        f'#!/bin/sh\nexec "{sys.executable}" -c '
        '"from dimos.native_python.test_python_native_module import CounterProcess; CounterProcess.main()"\n'
    )
    script.chmod(0o755)
    return str(script)


@pytest.fixture
def stop_marker(tmp_path: Path) -> Path:
    return tmp_path / "stopped"


def make_counter(executable: str, stop_marker: Path, **config) -> Counter:
    return Counter(
        executable=executable,
        stop_marker=str(stop_marker),
        extra_env={"PYTHONPATH": str(DIMOS_PROJECT_ROOT)},
        instance_name="counter",
        **config,
    )


@pytest.fixture
def counter(monkeypatch, executable: str, stop_marker: Path) -> Iterator[Counter]:
    monkeypatch.setattr(global_config, "transport", "zenoh")
    module = make_counter(executable, stop_marker)
    try:
        module.build()
        module.start()
        yield module
    finally:
        module.stop()


def test_the_wrapper_gets_each_process_rpc_with_its_signature() -> None:
    assert Counter.native_rpc_names() == ["add", "describe", "fail"]
    assert str(inspect.signature(Counter.describe)) == str(
        inspect.signature(CounterProcess.describe)
    )


def test_rpcs_run_in_the_process(counter: Counter) -> None:
    assert counter.add(2) == 2
    assert counter.add(amount=1.5) == 3.5
    assert counter.describe("total", digits=1) == "total=3.5"


def test_an_rpc_error_raises_in_the_caller(counter: Counter) -> None:
    with pytest.raises(ValueError, match="no thanks"):
        counter.fail("no thanks")
    assert counter.add(1) == 1, "the process keeps serving after an error"


def test_stop_runs_the_stop_hook(counter: Counter, stop_marker: Path) -> None:
    counter.add(3)
    counter.stop()
    assert stop_marker.read_text() == "stopped at 3"


def test_a_failing_start_raises_from_start(monkeypatch, executable: str, stop_marker: Path) -> None:
    monkeypatch.setattr(global_config, "transport", "zenoh")
    module = make_counter(executable, stop_marker, fail_start=True)
    try:
        module.build()
        with pytest.raises(RuntimeError, match="refusing to start"):
            module.start()
    finally:
        module.stop()
    assert not stop_marker.exists(), "stop runs only after a successful start"


def test_the_sdk_is_standalone_and_py39() -> None:
    """It runs in processes with their own python 3.9 and no dimos: stdlib, zenoh and cbor2 only."""
    source = Path(native_python.__file__).read_text()
    tree = ast.parse(source)
    imported = {
        alias.name
        for node in ast.walk(tree)
        if isinstance(node, ast.Import)
        for alias in node.names
    }
    imported |= {
        node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom) and node.module
    }
    third_party = {name.split(".")[0] for name in imported} - set(sys.stdlib_module_names)
    assert third_party == {"cbor2", "zenoh"}
    assert not any(isinstance(node, ast.Match) for node in ast.walk(tree))
    assert "from __future__ import annotations" in source


class CounterWithItsOwnDescribe(PythonNativeModule):
    config: CounterConfig
    process_class = CounterProcess
    started_in_python = False

    @module_rpc
    def describe(self, label: str, digits: int = 2) -> str:
        return f"{label} from the wrapper"

    def start(self) -> None:
        super().start()
        # Runs after the process's start hook, so the process already answers.
        self.started_in_python = self.add(0) == 0


def test_a_wrapper_overrides_a_process_rpc_and_keeps_its_own_start(
    monkeypatch, executable: str, stop_marker: Path
) -> None:
    monkeypatch.setattr(global_config, "transport", "zenoh")
    module = CounterWithItsOwnDescribe(
        executable=executable,
        stop_marker=str(stop_marker),
        extra_env={"PYTHONPATH": str(DIMOS_PROJECT_ROOT)},
        instance_name="counter_override",
    )
    try:
        module.build()
        module.start()
        assert module.started_in_python
        assert module.describe("x") == "x from the wrapper"
        assert module.add(2) == 2
    finally:
        module.stop()
