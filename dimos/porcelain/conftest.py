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
from pathlib import Path

import pytest

from dimos.core import run_registry
from dimos.core.demos.stress_test_module import StressTestModule
from dimos.porcelain.dimos import Dimos
from dimos.porcelain.remote_module_source import RemoteModuleSource


@pytest.fixture(autouse=True)
def isolated_run_registry(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A live run in the real registry would pin these tests' domain and zenoh session to it."""
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")


def _connect_in_process() -> Dimos:
    """Connect over LCM without consulting the run registry.

    For tests where the coordinator and the client live in the same
    process and there is no `RunEntry` on disk.
    """
    instance = Dimos()
    instance._source = RemoteModuleSource()
    return instance


@pytest.fixture
def app():
    instance = Dimos()
    try:
        yield instance
    finally:
        instance.stop()


@pytest.fixture
def running_app() -> Iterator[Dimos]:
    """A running stack with one skill provider for local and attached clients."""
    instance = Dimos(n_workers=1)
    instance.run(StressTestModule)
    try:
        yield instance
    finally:
        instance.stop()


@pytest.fixture
def client(running_app: Dimos) -> Iterator[Dimos]:
    """LCM @rpc client paired with the per-test `running_app`."""
    running_app._coordinator.start_rpc_service()
    instance = _connect_in_process()
    try:
        yield instance
    finally:
        if instance.is_running:
            instance.stop()
