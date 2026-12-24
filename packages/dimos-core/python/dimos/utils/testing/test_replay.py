# Copyright 2025-2026 Dimensional Inc.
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

from pathlib import Path
import re
from types import SimpleNamespace
from typing import Any

import pytest
from reactivex import operators as ops

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.types.timestamped import to_timestamp
from dimos.utils.data import get_data
from dimos.utils.testing.legacy_pickle import LegacyPickleStore

pytestmark = pytest.mark.self_hosted


def _pose(raw: dict[str, Any]) -> PoseStamped:
    """A raw Go2 odometry frame of the recording as a core message."""
    pose = raw["data"]["pose"]
    return PoseStamped(
        ts=to_timestamp(raw["data"]["header"]["stamp"]),
        frame_id="world",
        position=[pose["position"][axis] for axis in "xyz"],
        orientation=[pose["orientation"][axis] for axis in "xyzw"],
    )


def _cloud(raw: dict[str, Any]) -> PointCloud2:
    """A raw Go2 lidar frame of the recording as a core message."""
    data = raw["data"]
    return PointCloud2.from_numpy(data["data"]["points"], frame_id="world", timestamp=data["stamp"])


def test_timed_sensor_replay() -> None:
    get_data("bee487130eb662bca73c7d84f14eaea0/unitree_office_walk")
    odom_store = LegacyPickleStore("bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom")

    itermsgs = []
    for msg in odom_store.iterate():
        itermsgs.append(msg)
        if len(itermsgs) > 9:
            break

    assert len(itermsgs) == 10

    print("\n")

    timed_msgs = []

    for msg in odom_store.stream().pipe(ops.take(10), ops.to_list()).run():
        timed_msgs.append(msg)

    assert len(timed_msgs) == 10

    for i in range(10):
        print(itermsgs[i], timed_msgs[i])
        assert itermsgs[i] == timed_msgs[i]


def test_iterate_ts_no_seek() -> None:
    """Test iterate_ts without seek (start_timestamp=None)"""
    odom_store = LegacyPickleStore(
        "bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom", autocast=_pose
    )

    # Test without seek
    ts_msgs = []
    for ts, msg in odom_store.iterate_ts():
        ts_msgs.append((ts, msg))
        if len(ts_msgs) >= 5:
            break

    assert len(ts_msgs) == 5
    # Check that we get tuples of (timestamp, data)
    for ts, msg in ts_msgs:
        assert isinstance(ts, float)
        assert isinstance(msg, PoseStamped)


def test_iterate_ts_with_from_timestamp() -> None:
    """Test iterate_ts with from_timestamp (absolute timestamp)"""
    odom_store = LegacyPickleStore("bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom")

    # First get all messages to find a good seek point
    all_msgs = []
    for ts, msg in odom_store.iterate_ts():
        all_msgs.append((ts, msg))
        if len(all_msgs) >= 10:
            break

    # Seek to timestamp of 5th message
    seek_timestamp = all_msgs[4][0]

    # Test with from_timestamp
    seeked_msgs = []
    for ts, msg in odom_store.iterate_ts(from_timestamp=seek_timestamp):
        seeked_msgs.append((ts, msg))
        if len(seeked_msgs) >= 5:
            break

    assert len(seeked_msgs) == 5
    # First message should be at or after seek timestamp
    assert seeked_msgs[0][0] >= seek_timestamp
    # Should match the data from position 5 onward
    assert seeked_msgs[0][1] == all_msgs[4][1]


def test_iterate_ts_with_relative_seek() -> None:
    """Test iterate_ts with seek (relative seconds after first timestamp)"""
    odom_store = LegacyPickleStore("bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom")

    # Get first few messages to understand timing
    all_msgs = []
    for ts, msg in odom_store.iterate_ts():
        all_msgs.append((ts, msg))
        if len(all_msgs) >= 10:
            break

    # Calculate relative seek time (e.g., 0.5 seconds after start)
    first_ts = all_msgs[0][0]
    seek_seconds = 0.5
    expected_start_ts = first_ts + seek_seconds

    # Test with relative seek
    seeked_msgs = []
    for ts, msg in odom_store.iterate_ts(seek=seek_seconds):
        seeked_msgs.append((ts, msg))
        if len(seeked_msgs) >= 5:
            break

    # First message should be at or after expected timestamp
    assert seeked_msgs[0][0] >= expected_start_ts
    # Make sure we're actually skipping some messages
    assert seeked_msgs[0][0] > first_ts


def test_stream_with_seek() -> None:
    """Test stream method with seek parameters"""
    odom_store = LegacyPickleStore("bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom")

    # Test stream with relative seek
    msgs_with_seek = []
    for msg in odom_store.stream(seek=0.2).pipe(ops.take(5), ops.to_list()).run():
        msgs_with_seek.append(msg)

    assert len(msgs_with_seek) == 5

    # Test stream with from_timestamp
    # First get a reference timestamp
    first_msgs = []
    for msg in odom_store.stream().pipe(ops.take(3), ops.to_list()).run():
        first_msgs.append(msg)

    # Now test from_timestamp (would need actual timestamps from iterate_ts to properly test)
    # This is a basic test to ensure the parameter is accepted
    msgs_with_timestamp = []
    for msg in (
        odom_store.stream(from_timestamp=1000000000.0).pipe(ops.take(3), ops.to_list()).run()
    ):
        msgs_with_timestamp.append(msg)


def test_duration_with_loop() -> None:
    """Test duration parameter with looping in TimedSensorReplay"""
    odom_store = LegacyPickleStore("bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom")

    # Collect timestamps from a small duration window
    collected_ts = []
    duration = 0.3  # 300ms window

    # First pass: collect timestamps in the duration window
    for ts, _msg in odom_store.iterate_ts(duration=duration):
        collected_ts.append(ts)
        if len(collected_ts) >= 100:  # Safety limit
            break

    # Should have some messages but not too many
    assert len(collected_ts) > 0
    assert len(collected_ts) < 20  # Assuming ~30Hz data

    # Test looping with duration - should repeat the same window
    loop_count = 0
    prev_ts = None

    for ts, _msg in odom_store.iterate_ts(duration=duration, loop=True):
        if prev_ts is not None and ts < prev_ts:
            # We've looped back to the beginning
            loop_count += 1
            if loop_count >= 2:  # Stop after 2 full loops
                break
        prev_ts = ts

    assert loop_count >= 2  # Verify we actually looped


def test_first_methods() -> None:
    """Test first() and first_timestamp() methods"""

    # Test SensorReplay.first()
    lidar_replay = LegacyPickleStore(
        "f4958965334660c4765553afa38081f0/office_lidar", autocast=_cloud
    )

    print("first file", lidar_replay.files[0])
    # Verify the first file ends with 000.pickle using regex
    assert re.search(r"000\.pickle$", str(lidar_replay.files[0])), (
        f"Expected first file to end with 000.pickle, got {lidar_replay.files[0]}"
    )

    first_msg = lidar_replay.first()
    assert first_msg is not None
    assert isinstance(first_msg, PointCloud2)

    # Verify it's the same type as first item from iterate()
    first_from_iterate = next(lidar_replay.iterate())
    print("DONE")
    assert type(first_msg) is type(first_from_iterate)
    assert abs(first_msg.ts - first_from_iterate.ts) < 1.0  # Within 1 second tolerance

    # Test TimedSensorReplay.first_timestamp()
    odom_store = LegacyPickleStore(
        "bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom", autocast=_pose
    )
    first_ts = odom_store.first_timestamp()
    assert first_ts is not None
    assert isinstance(first_ts, float)

    # Verify it matches the timestamp from iterate_ts
    ts_from_iterate, _ = next(odom_store.iterate_ts())
    assert first_ts == ts_from_iterate

    # Test that first() returns just the data
    first_data = odom_store.first()
    assert first_data is not None
    assert isinstance(first_data, PoseStamped)


def test_find_closest() -> None:
    """Test find_closest method in TimedSensorReplay"""
    odom_store = LegacyPickleStore(
        "bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom", autocast=_pose
    )

    # Get some reference timestamps
    timestamps = []
    for ts, _msg in odom_store.iterate_ts():
        timestamps.append(ts)
        if len(timestamps) >= 10:
            break

    # Test exact match
    target_ts = timestamps[5]
    result = odom_store.find_closest(target_ts)
    assert result is not None
    assert isinstance(result, PoseStamped)

    # Test between timestamps
    mid_ts = (timestamps[3] + timestamps[4]) / 2
    result = odom_store.find_closest(mid_ts)
    assert result is not None

    # Test with tolerance
    far_future = timestamps[-1] + 100.0
    result = odom_store.find_closest(far_future, tolerance=1.0)
    assert result is None  # Too far away

    result = odom_store.find_closest(timestamps[0] - 0.001, tolerance=0.01)
    assert result is not None  # Within tolerance

    # Test find_closest_seek
    result = odom_store.find_closest_seek(0.5)  # 0.5 seconds from start
    assert result is not None
    assert isinstance(result, PoseStamped)

    # Test with negative seek (before start)
    result = odom_store.find_closest_seek(-1.0)
    assert result is not None  # Should still return closest (first frame)


def test_pickle_closest_accepts_out_of_order_timestamps(tmp_path: Path) -> None:
    from unittest.mock import patch

    store = LegacyPickleStore[SimpleNamespace](tmp_path)
    for ts in (11.0, 14.0, 10.0):
        store.save(SimpleNamespace(ts=ts))
    reopened = LegacyPickleStore[SimpleNamespace](tmp_path)
    with patch("dimos.utils.testing.legacy_pickle.open", wraps=open) as reads:
        assert reopened.find_closest(10.5, tolerance=1.0) == SimpleNamespace(ts=10.0)
        assert reads.call_count == 3
        assert reopened.find_closest(11.0, tolerance=0.0) == SimpleNamespace(ts=11.0)
        assert reads.call_count == 4

    store.save(SimpleNamespace(ts=float("nan")))
    store.save(SimpleNamespace(ts=9.0))
    assert reopened.find_closest(9.25, tolerance=0.25) == SimpleNamespace(ts=9.0)
    assert reopened.find_closest(12.0, tolerance=0.0) is None
    assert reopened.find_closest(9.0, tolerance=float("nan")) is None


def test_pickle_closest_requires_a_finite_distance(tmp_path: Path) -> None:
    store = LegacyPickleStore[SimpleNamespace](tmp_path)
    store.save(SimpleNamespace(ts=1e308))
    assert store.find_closest(-1e308) is None
