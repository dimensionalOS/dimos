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

from collections.abc import Iterator
from pathlib import Path
from typing import Any

import pytest

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.memory.replay_module import replay_module
from dimos.memory.store.base import Store
from dimos.memory.store.mcap import McapStore
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.utils.time_window import RecordingWindow, recording_start
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped


@pytest.fixture(params=["memory", "sqlite", "mcap"])
def recording(request: pytest.FixtureRequest, tmp_path: Path) -> Iterator[Store]:
    streams: dict[str, list[float]] = {
        "empty": [],
        "odom": [10.02, 10.00, 10.01],
        "camera": [10.025, 10.006, 10.014],
    }
    store: Store
    if request.param == "mcap":
        mcap_writer = pytest.importorskip("mcap.writer")
        path = tmp_path / "recording.mcap"
        with path.open("wb") as output:
            writer = mcap_writer.Writer(output)
            writer.start(profile="dimos")
            for name, timestamps in streams.items():
                channel = writer.register_channel(
                    topic=name,
                    message_encoding="lcm",
                    schema_id=0,
                    metadata={
                        "dimos.payload_type": "dimos.msgs.geometry_msgs.PoseStamped.PoseStamped",
                        "dimos.observation_time": "publish_time",
                    },
                )
                for i, ts in enumerate(timestamps):
                    writer.add_message(
                        channel_id=channel,
                        log_time=(20 + i) * 1_000_000_000,
                        publish_time=round(ts * 1_000_000_000),
                        data=PoseStamped(ts=ts, frame_id=str(i)).lcm_encode(),
                    )
            writer.finish()
        with McapStore(path=str(path)) as store:
            yield store
    else:
        store = (
            SqliteStore(path=str(tmp_path / "recording.db"))
            if request.param == "sqlite"
            else MemoryStore()
        )
        with store:
            for name, timestamps in streams.items():
                stream = store.stream(name, PoseStamped)
                for i, ts in enumerate(timestamps):
                    stream.append(PoseStamped(ts=ts, frame_id=str(i)), ts=ts)
            yield store


def test_recording_start_is_the_earliest_source_timestamp(recording: Store) -> None:
    assert recording_start(recording) == 10.0


def _window(recording: Store, name: str, seek: float, duration: float | None) -> list[Any]:
    window = RecordingWindow.from_store(recording, seek, duration)
    return list(window.apply(recording.stream(name)).order_by("ts"))


def test_seek_uses_earliest_source_timestamp(recording: Store) -> None:
    rows = _window(recording, "odom", 0.005, None)
    assert [(o.ts, o.data.frame_id) for o in rows] == [(10.01, "2"), (10.02, "0")]


def test_seek_uses_shared_recording_start(recording: Store) -> None:
    rows = _window(recording, "camera", 0.005, None)
    assert [o.ts for o in rows] == [10.006, 10.014, 10.025]


def test_duration_uses_earliest_source_timestamp(recording: Store) -> None:
    assert [o.ts for o in _window(recording, "odom", 0.0, 0.015)] == [10.0, 10.01]


@pytest.mark.parametrize("publish", [False, True])
def test_replay_merges_interleaved_chunks_at_exact_epoch_ticks(
    tmp_path: Path, publish: bool
) -> None:
    writer_module = pytest.importorskip("mcap.writer")
    path = tmp_path / "ticks.mcap"
    origin = 1_766_000_000_123_456_789
    metadata = {"dimos.observation_time": "publish_time"} if publish else {}
    with path.open("wb") as output:
        writer = writer_module.Writer(output, chunk_size=4096)
        writer.start(profile="dimos")
        channel = writer.register_channel(
            "dimos/pose/geometry_msgs.PoseStamped", "lcm", 0, metadata
        )
        # More than one sort run. All five selected rows round to the same
        # float epoch second, including the two distinct writes at +2 ns.
        for index, delta in enumerate([*range(0, 8200, 2), 2, *range(1, 8200, 2)]):
            tick = origin + delta
            msg = PoseStamped(ts=1.0, frame_id="tie" if index == 4100 else str(delta))
            writer.add_message(channel, origin + index if publish else tick, msg.lcm_encode(), tick)
        writer.finish()
    module = replay_module(str(path))(dataset=str(path), seek=1e-9, duration=4e-9, buffer_size=1)
    seen: list[str] = []
    module.outputs["pose"].subscribe(lambda msg: seen.append(msg.frame_id))
    with module:
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    assert module._error is None
    assert seen == ["1", "2", "tie", "3", "4"]
