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

from collections.abc import Iterator
import json
import subprocess
import sys
from typing import Any
import uuid

import numpy as np
from numpy.typing import NDArray
import pytest
from pytest import MonkeyPatch

from dimos.simulation.engines.mujoco_shm import ManipShmReader, ManipShmWriter
from dimos.simulation.mujoco.shared_memory import ShmReader, ShmWriter

_frame_1 = np.array([[0.0, 1.0, 2.0], [3.5, -4.25, 5.125]], dtype=np.float32)
_frame_2 = np.array([[6.0, 7.0, 8.0]], dtype=np.float32)


@pytest.fixture
def shm_pair() -> Iterator[tuple[ShmWriter, ShmReader]]:
    writer = ShmWriter()
    reader = ShmReader(writer.shm.to_names())
    yield writer, reader
    reader.cleanup()
    writer.cleanup()


def test_lidar_round_trip(shm_pair: tuple[ShmWriter, ShmReader]) -> None:
    writer, reader = shm_pair
    assert writer.read_lidar() == (None, 0)

    reader.write_lidar(_frame_1, 12.5)

    lidar, seq = writer.read_lidar()
    assert seq == 1
    assert lidar is not None
    got, ts = lidar
    assert ts == 12.5
    assert got.dtype == np.float32
    np.testing.assert_array_equal(got, _frame_1)


def test_command_round_trip(shm_pair: tuple[ShmWriter, ShmReader]) -> None:
    writer, reader = shm_pair
    assert reader.read_command() is None

    writer.write_command(np.array([1.0, 2.0, 3.0]), np.array([4.0, 5.0, 6.0]))

    command = reader.read_command()
    assert command is not None
    linear, angular = command
    np.testing.assert_array_equal(linear, [1.0, 2.0, 3.0])
    np.testing.assert_array_equal(angular, [4.0, 5.0, 6.0])
    assert reader.read_command() is None  # the same command again


def test_torn_lidar_read_is_retried(
    shm_pair: tuple[ShmWriter, ShmReader], monkeypatch: MonkeyPatch
) -> None:
    """A frame written while the reader copies must not leak into the result."""
    writer, reader = shm_pair
    reader.write_lidar(_frame_1, 1.0)
    copy = writer._copy_lidar
    copies = 0

    def racing_copy() -> tuple[NDArray[Any], float] | None:
        nonlocal copies
        copies += 1
        if copies == 1:
            reader.write_lidar(_frame_2, 2.0)  # the simulator overtakes the copy
        return copy()

    monkeypatch.setattr(writer, "_copy_lidar", racing_copy)

    lidar, seq = writer.read_lidar()
    assert seq == 2
    assert lidar is not None
    got, ts = lidar
    assert ts == 2.0
    np.testing.assert_array_equal(got, _frame_2)
    assert copies == 2


def test_frame_being_written_is_not_delivered(shm_pair: tuple[ShmWriter, ShmReader]) -> None:
    writer, reader = shm_pair
    reader.write_lidar(_frame_1, 1.0)

    with reader._writing(4):  # the simulator is half-way through frame 2
        assert writer.read_lidar() == (None, 0)

    assert writer.read_lidar()[1] == 2


def test_run_flag_round_trip(shm_pair: tuple[ShmWriter, ShmReader]) -> None:
    writer, reader = shm_pair
    assert not writer.is_ready()
    assert not reader.should_run()
    assert not reader.should_stop()

    reader.signal_ready()
    writer.signal_run()

    assert writer.is_ready()
    assert reader.should_run()
    assert not reader.should_stop()

    writer.signal_stop()
    assert reader.should_stop()


def _read_sim_segment(layout: str, key: str) -> None:
    reader = ManipShmReader(key) if layout == "arm" else ShmReader(json.loads(key))
    try:
        buf = reader.shm.as_list()[0].buf
        assert buf is not None and buf[0] == 42
    finally:
        reader.cleanup()
    assert all(segment.buf is None for segment in reader.shm.as_list())


def _run_sim_owner(layout: str) -> None:
    owner: ManipShmWriter | ShmWriter
    if layout == "arm":
        key = uuid.uuid4().hex[:12]
        # Leave the previous generation named, as after an interrupted shutdown.
        previous = ManipShmWriter(key)
        for segment in previous.shm.as_list():
            segment.close()
        owner = ManipShmWriter(key)
    else:
        owner = ShmWriter()
        key = json.dumps(owner.shm.to_names())
    try:
        buf = owner.shm.as_list()[0].buf
        assert buf is not None
        buf[0] = 42
        # An independent reader must leave the names available to a later attach.
        subprocess.run(
            [
                sys.executable,
                "-c",
                "import sys; "
                "from dimos.simulation.mujoco.test_shared_memory import _read_sim_segment; "
                "_read_sim_segment(*sys.argv[1:])",
                layout,
                key,
            ],
            check=True,
            timeout=30,
        )
        # This reader shares the owner's tracker and must leave its registration intact.
        _read_sim_segment(layout, key)
    finally:
        owner.cleanup()


@pytest.mark.parametrize("layout", ["arm", "unitree"])
def test_only_the_sim_owner_tracks_its_segments(layout: str) -> None:
    # The tracker reports asynchronous errors on stderr when this process exits.
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; "
            "from dimos.simulation.mujoco.test_shared_memory import _run_sim_owner; "
            "_run_sim_owner(sys.argv[1])",
            layout,
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, result.stderr
    assert "resource_tracker" not in result.stderr, result.stderr
