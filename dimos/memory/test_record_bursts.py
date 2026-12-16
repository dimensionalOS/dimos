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


"""Small command streams can be recorded on a dedicated receiver without coalescing."""

from pathlib import Path
from threading import Event
from unittest.mock import patch

import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.core.stream import In
from dimos.memory.module import Recorder, RecorderConfig
from dimos.memory.store.sqlite import SqliteStore


class CommandRecorder(Recorder):
    command: In[int]


def test_inline_recording_requires_poseless_input() -> None:
    with pytest.raises(ValueError, match="poseless"):
        RecorderConfig(inline_streams=["command"])


@pytest.mark.parametrize("inline", [False, True])
def test_command_burst_during_busy_loop(tmp_path: Path, inline: bool) -> None:
    # Hold the dispatch loop across one burst. This avoids scheduler-dependent sleeps.
    db_path = tmp_path / "commands.db"
    recorder = CommandRecorder(
        db_path=db_path,
        record_tf=False,
        poseless_streams=["command"],
        inline_streams=["command"] if inline else [],
    )
    receiver = LocalTransport()
    recorder.set_transport("command", receiver)
    busy, release, drained = Event(), Event(), Event()

    def hold_loop() -> None:
        busy.set()
        release.wait(5)

    try:
        recorder.start()
        loop = recorder._loop
        assert loop is not None
        loop.call_soon_threadsafe(hold_loop)
        assert busy.wait(5)
        for command in range(5):
            receiver.publish(command)
        loop.call_soon_threadsafe(lambda: loop.call_soon(drained.set))
        release.set()
        assert drained.wait(5)
    finally:
        release.set()
        recorder.stop()
    assert not receiver.subscribers
    with SqliteStore(path=db_path, read_only=True) as db:
        rows = list(db.streams["command"])
        assert [row.data for row in rows] == (list(range(5)) if inline else [4])
        assert all(row.tags["reception_ts"] <= row.ts for row in rows)


def test_late_inline_callback_is_rejected_before_store_disposal(tmp_path: Path) -> None:
    recorder = CommandRecorder(
        db_path=tmp_path / "close.db",
        record_tf=False,
        poseless_streams=["command"],
        inline_streams=["command"],
    )
    receiver = LocalTransport()
    recorder.set_transport("command", receiver)
    try:
        recorder.start()
        receiver.publish(7)
        stop = recorder.store.stop

        def late_command() -> None:
            stop()
            receiver.publish(8)

        with (
            patch.object(recorder.store, "stop", side_effect=late_command),
            patch.object(recorder.store.streams["command"], "append") as append,
        ):
            recorder.stop()
            append.assert_not_called()
    finally:
        recorder.stop()
    with SqliteStore(path=recorder.config.db_path, read_only=True) as db:
        assert [row.data for row in db.streams["command"]] == [7]
