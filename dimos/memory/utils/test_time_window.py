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

import pytest

from dimos.memory.store.base import Store
from dimos.memory.utils.time_window import RecordingWindow


@pytest.mark.parametrize(
    ("seek", "duration", "expected_early", "expected_late"),
    [
        (1.0, 0.5, [101.0, 101.25], [101.25]),
        (0.0, 1.0, [100.0, 100.5], []),
        (1.5, None, [101.5, 102.0], [101.5, 102.0]),
        (0.0, 0.0, [], []),
        (3.0, 1.0, [], []),
    ],
)
def test_window_is_measured_from_the_recording_start(
    session: Store,
    seek: float,
    duration: float | None,
    expected_early: list[float],
    expected_late: list[float],
) -> None:
    early = session.stream("early", str)
    late = session.stream("late", str)
    for ts in (100.0, 100.5, 101.0, 101.25, 101.5, 102.0):
        early.append("early", ts=ts)
    for ts in (101.25, 101.5, 102.0):
        late.append("late", ts=ts)

    window = RecordingWindow.from_store(session, seek, duration)

    assert [obs.ts for obs in window.apply(early)] == expected_early
    assert [obs.ts for obs in window.apply(late)] == expected_late


def test_no_seek_or_duration_leaves_the_stream_untouched(session: Store) -> None:
    stream = session.stream("lidar", str)
    stream.append("scan", ts=100.0)

    assert RecordingWindow.from_store(session, 0.0, None).apply(stream) is stream


def test_empty_recording_has_no_window(session: Store) -> None:
    stream = session.stream("lidar", str)

    assert RecordingWindow.from_store(session, 1.0, 2.0).apply(stream) is stream


def test_adjacent_fractional_clips_share_one_epoch_boundary(session: Store) -> None:
    origin = 1_700_000_000.0
    stream = session.stream("camera", int)
    for index, offset in enumerate((0.0, 0.4, 0.4 + 0.2)):
        stream.append(index, ts=origin + offset)

    def clip(seek: float) -> list[int]:
        window = RecordingWindow.from_store(session, seek, 0.2)
        return [obs.data for obs in window.apply(stream)]

    assert clip(0.4) == [1]
    assert clip(0.4 + 0.2) == [2]


def test_stream_metadata_queries_respect_selected_stream(session: Store) -> None:
    stream = session.stream("nums", int)
    for value in (1, 2, 3):
        stream.append(value, ts=float(value))

    filtered = stream.filter(lambda obs: obs.data == 2)
    assert filtered.first_ts() == 2.0
    assert filtered.time_bounds() == (2.0, 2.0)
    assert not filtered.has_timestamp_outside(2.0)
    assert filtered.has_timestamp_outside(1.0)

    never = stream.filter(lambda _obs: False)
    assert never.first_ts() is None
    assert never.time_bounds() is None
    assert not never.has_timestamp_outside(1.0)

    empty = stream.limit(0)
    assert empty.first_ts() is None
    assert empty.time_bounds() is None
    assert not empty.has_timestamp_outside(1.0)

    zero_window = RecordingWindow.from_store(session, 0.0, 0.0).apply(stream)
    assert not zero_window.exists()
    assert zero_window.limit(1).first_ts() is None
    assert zero_window.time_bounds() is None

    head = stream.limit(1)
    assert head.first_ts() == 1.0
    assert head.time_bounds() == (1.0, 1.0)
    assert not head.has_timestamp_outside(1.0)
    assert head.has_timestamp_outside(2.0)

    desc_page = stream.order_by("ts", desc=True).offset(1).limit(1)
    assert desc_page.first_ts() == 2.0
    assert desc_page.time_bounds() == (2.0, 2.0)
    assert not desc_page.has_timestamp_outside(2.0)

    pred_page = stream.filter(lambda obs: obs.data >= 2).offset(1).limit(1)
    assert pred_page.first_ts() == 3.0
    assert pred_page.time_bounds() == (3.0, 3.0)
    assert not pred_page.has_timestamp_outside(3.0)

    unordered = session.stream("unordered", int)
    for value, ts in ((1, 20.0), (2, 10.0), (3, 30.0)):
        unordered.append(value, ts=ts)
    assert unordered.limit(1).first_ts() == 20.0
    assert unordered.limit(1).time_bounds() == (20.0, 20.0)
    assert not unordered.limit(1).has_timestamp_outside(20.0)
    assert unordered.offset(1).limit(1).time_bounds() == (10.0, 10.0)

    doubled = stream.map_data(lambda obs: obs.data * 2)
    assert doubled.limit(0).first_ts() is None
    assert doubled.limit(0).time_bounds() is None
    assert not doubled.limit(1).has_timestamp_outside(1.0)
    assert doubled.order_by("ts", desc=True).limit(1).first_ts() == 3.0
    assert doubled.filter(lambda obs: obs.data == 4).time_bounds() == (2.0, 2.0)
