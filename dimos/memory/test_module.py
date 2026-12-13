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

"""Grid tests for StreamModule — same e2e logic across all pipeline styles."""

from __future__ import annotations

import asyncio
from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sqlite3
import threading

import pytest
from reactivex.scheduler import ThreadPoolScheduler

from dimos.control._control_test_helpers import LocalTransport
from dimos.core.module import ModuleConfig
from dimos.core.stream import In, Out
from dimos.core.transport import pLCMTransport
from dimos.memory import module as memory_module
from dimos.memory.module import MemoryModuleConfig, Recorder, RecorderConfig, StreamModule
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.stream import Stream
from dimos.memory.transform import Transformer
from dimos.memory.type.observation import Observation
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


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


class NumberRecorder(Recorder):
    values: In[int]


@pytest.fixture
def recorder(tmp_path):
    instance = NumberRecorder(
        db_path=tmp_path / "recording.db", record_tf=False, poseless_streams=["values"]
    )
    instance.set_transport("values", LocalTransport())
    try:
        instance.start()
        yield instance
    finally:
        instance.stop()


def test_recorder_does_not_append_when_pose_resolution_finishes_during_store_close(
    recorder, mocker
):
    """Force the live failure's interleaving before subscriptions are cancelled."""
    entered = threading.Event()
    gate = asyncio.Event()
    drained = threading.Event()
    loop = recorder._loop

    async def resolve_pose(*args):
        entered.set()
        await gate.wait()
        return None

    mocker.patch.object(recorder, "_resolve_pose", side_effect=resolve_pose)
    errors = mocker.patch.object(recorder, "_log_async_handler_exception")
    close = recorder.store.stop

    def close_and_finish_pose():
        close()
        loop.call_soon_threadsafe(gate.set)
        # A second callback turn puts the barrier after the resumed handler.
        loop.call_soon_threadsafe(lambda: loop.call_soon(drained.set))
        assert drained.wait(5)

    mocker.patch.object(recorder.store, "stop", side_effect=close_and_finish_pose)
    recorder.values.transport.publish(17)
    assert entered.wait(5)
    recorder.stop()
    errors.assert_not_called()
    with SqliteStore(path=recorder.config.db_path, read_only=True) as db:
        assert list(db.streams["values"]) == []


def test_recorder_finishes_an_active_append_before_closing_store(recorder, mocker):
    entered = threading.Event()
    release = threading.Event()
    closing = threading.Event()
    stopping = threading.Event()
    stream = recorder.store.streams["values"]
    append = stream.append
    close = recorder.store.stop

    def paused_append(*args, **kwargs):
        entered.set()
        assert release.wait(5)
        return append(*args, **kwargs)

    def observed_close():
        closing.set()
        close()

    def stop():
        stopping.set()
        recorder.stop()

    mocker.patch.object(stream, "append", side_effect=paused_append)
    mocker.patch.object(recorder.store, "stop", side_effect=observed_close)
    errors = mocker.patch.object(recorder, "_log_async_handler_exception")
    recorder.values.transport.publish(23)
    with ThreadPoolExecutor(max_workers=1) as executor:
        try:
            assert entered.wait(5)
            future = executor.submit(stop)
            assert stopping.wait(5)
            # Closing the database while the writer is held would lose this row.
            assert not closing.wait(0.1)
        finally:
            release.set()
        future.result(timeout=5)
    errors.assert_not_called()
    with SqliteStore(path=recorder.config.db_path, read_only=True) as db:
        assert [row.data for row in db.streams["values"]] == [23]


@pytest.mark.parametrize("poseless", [True, False])
def test_raw_tf_recording_only_builds_a_lookup_buffer_for_pose_queries(tmp_path, mocker, poseless):
    recorder = NumberRecorder(
        db_path=tmp_path / "tf.db", record_tf=True, poseless_streams=["values"] if poseless else []
    )
    for port in ("values", "tf"):
        recorder.set_transport(port, LocalTransport())
    lookup = mocker.patch.object(recorder, "_create_tfbuffer")
    try:
        recorder.start()
        recorder.tf.transport.publish(
            TFMessage(Transform(ts=10, frame_id="world", child_frame_id="base"))
        )
        if poseless:
            lookup.assert_not_called()
        else:
            lookup.assert_called_once_with(recorder.tf)
    finally:
        recorder.stop()
    with SqliteStore(path=recorder.config.db_path, read_only=True) as db:
        assert [row.ts for row in db.streams["tf"]] == [10]


@pytest.fixture
def tf_recorder(tmp_path):
    instance = NumberRecorder(
        db_path=tmp_path / "tf.db", record_tf=True, poseless_streams=["values"]
    )
    for port in ("values", "tf"):
        instance.set_transport(port, LocalTransport())
    try:
        instance.start()
        yield instance
    finally:
        instance.stop()


def test_recorder_rejects_late_tf_callback_before_attempting_a_write(tf_recorder, mocker):
    recorder = tf_recorder
    frame = TFMessage(Transform(ts=10, frame_id="world", child_frame_id="base"))
    recorder.tf.transport.publish(frame)
    append = mocker.spy(recorder.store.streams["tf"], "append")
    close = recorder.store.stop

    def close_with_late_tf():
        close()
        recorder.tf.transport.publish(frame)

    mocker.patch.object(recorder.store, "stop", side_effect=close_with_late_tf)
    recorder.stop()
    append.assert_not_called()
    with SqliteStore(path=recorder.config.db_path, read_only=True) as db:
        assert [row.ts for row in db.streams["tf"]] == [10]


def test_recorder_does_not_hide_unrelated_tf_database_errors(tf_recorder, mocker):
    mocker.patch.object(
        tf_recorder.store.streams["tf"],
        "append",
        side_effect=sqlite3.ProgrammingError("invalid schema"),
    )
    with pytest.raises(sqlite3.ProgrammingError, match="invalid schema"):
        tf_recorder.tf.transport.publish(
            TFMessage(Transform(ts=10, frame_id="world", child_frame_id="base"))
        )
