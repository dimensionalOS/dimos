# Copyright 2026-2027 Dimensional Inc.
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

"""Grid tests for StreamModule — same e2e logic across all pipeline styles."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path
import threading

import pytest
from reactivex.scheduler import ThreadPoolScheduler

from dimos.core.module import ModuleConfig
from dimos.core.packages import MissingPackageError
from dimos.core.stream import In, Out
from dimos.core.transport import pLCMTransport
from dimos.memory import module as memory_module
from dimos.memory.module import MemoryModuleConfig, RecorderConfig, StreamModule
from dimos.memory.stream import Stream
from dimos.memory.transform import Transformer
from dimos.memory.type.observation import Observation


class Double(Transformer[int, int]):
    def __init__(self, factor: int = 2) -> None:
        self.factor = factor

    def __call__(self, upstream: Iterator[Observation[int]]) -> Iterator[Observation[int]]:
        for obs in upstream:
            yield obs.derive(data=obs.data * self.factor)


class StaticStreamModule(StreamModule[int, int]):
    """Pipeline as a static Stream chain on the class."""

    pipeline = Stream().transform(Double())
    numbers: In[int]
    doubled: Out[int]


class StaticTransformerModule(StreamModule[int, int]):
    """Pipeline as a bare Transformer on the class."""

    pipeline = Double()
    numbers: In[int]
    doubled: Out[int]


class MethodPipelineConfig(ModuleConfig):
    factor: int = 2


class MethodPipelineModule(StreamModule[int, int]):
    """Pipeline as a method with access to self.config."""

    config: MethodPipelineConfig

    def pipeline(self, stream: Stream[int]) -> Stream[int]:
        return stream.transform(Double(factor=self.config.factor))

    numbers: In[int]
    doubled: Out[int]


module_cases = [
    pytest.param(StaticStreamModule, id="static-stream"),
    pytest.param(StaticTransformerModule, id="static-transformer"),
    pytest.param(MethodPipelineModule, id="method-pipeline"),
]


@pytest.mark.parametrize("name", ["SemanticSearch", "SemanticSearchConfig"])
def test_legacy_semantic_search_export_names_missing_package(uninstall, name):
    uninstall("dimos-models", "dimos.memory.semantic_search")
    with pytest.raises(
        MissingPackageError, match=rf"{name} needs dimos-models: pip install dimos-models==1.2.3"
    ):
        getattr(memory_module, name)


@pytest.mark.parametrize("module_cls", module_cases)
def test_blueprint_ports(module_cls: type[StreamModule]) -> None:
    """All pipeline styles produce a blueprint with the correct In/Out ports."""
    bp = module_cls.blueprint()

    assert len(bp.blueprints) == 1
    atom = bp.blueprints[0]
    stream_names = {s.name for s in atom.streams}
    assert "numbers" in stream_names
    assert "doubled" in stream_names


@pytest.fixture
def pipeline_scheduler(monkeypatch):
    scheduler = ThreadPoolScheduler(max_workers=1)
    monkeypatch.setattr("dimos.utils.threadpool.scheduler", scheduler)
    try:
        yield scheduler
    finally:
        scheduler.executor.shutdown(wait=True)


@pytest.mark.parametrize("module_cls", module_cases)
def test_runtime_wiring(module_cls, pipeline_scheduler, retry_until):
    """Each pipeline style transforms input-port data into output-port data."""
    module = module_cls()
    module.numbers.transport = pLCMTransport("/test/stream_module/numbers")
    module.doubled.transport = pLCMTransport("/test/stream_module/doubled")
    received = []
    done = threading.Event()

    with module:
        unsubscribe = module.doubled.subscribe(lambda msg: (received.append(msg), done.set()))
        try:
            # The live pipeline subscribes on its scheduler. Retry until it is
            # listening, without a fixed startup sleep or relying on replay.
            retry_until(done, lambda: module.numbers.transport.publish(42))
            assert set(received) == {84}
        finally:
            unsubscribe()


def test_relative_db_path_is_resolved_from_the_write_root(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(memory_module, "WRITE_ROOT", tmp_path)

    assert RecorderConfig().db_path == tmp_path / "recording.db"
    assert MemoryModuleConfig(db_path="runs/a.db").db_path == tmp_path / "runs/a.db"
    assert MemoryModuleConfig(db_path="/abs/a.db").db_path == Path("/abs/a.db")
