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

import math
import threading

import pytest

from dimos.sim2.pacing import Waker, WallClock

DT = 2_000_000
WALL = 1_700_000_000_000_000_000


class FakeClock:
    def __init__(self) -> None:
        self.elapsed_ns = 0

    def monotonic_ns(self) -> int:
        return 5_000_000_000 + self.elapsed_ns

    def time_ns(self) -> int:
        return WALL + self.elapsed_ns


def clock(speed=1.0, max_burst_ns=100_000_000):
    fake = FakeClock()
    return fake, WallClock(DT, max_burst_ns, speed, fake.monotonic_ns, fake.time_ns)


def test_stamps_start_at_wall_time_and_steps_catch_up_to_it():
    fake, wall = clock()
    wall.rebase(0)
    assert wall.start_ns == WALL
    assert wall.steps_due(0) == 0
    assert wall.wait_s(0) == pytest.approx(0.002)
    fake.elapsed_ns = 7_000_000
    assert wall.steps_due(0) == 3
    assert not wall.rebased()
    assert wall.start_ns + 3 * DT <= fake.time_ns()
    assert wall.wait_s(3 * DT) == pytest.approx(0.001)


def test_a_world_far_behind_drops_the_excess_and_is_rebased_onto_wall_time_before_its_burst():
    fake, wall = clock(max_burst_ns=10_000_000)
    wall.rebase(0)
    fake.elapsed_ns = 1_000_000_000
    assert wall.steps_due(0) == 5
    assert wall.dropped_ns == 1_000_000_000 - 5 * DT
    # Already rebased as the burst starts: it covers only the last 10 ms, so its first stamp is 10 ms ago.
    assert wall.rebased()
    assert wall.start_ns == fake.time_ns() - 5 * DT
    assert not wall.rebased()
    assert wall.steps_due(5 * DT) == 0


def test_a_rebase_after_a_pause_counts_no_sim_time_for_it():
    fake, wall = clock()
    wall.rebase(0)
    fake.elapsed_ns = 3_000_000_000
    wall.rebase(0)
    assert wall.steps_due(0) == 0
    assert wall.start_ns == fake.time_ns()


def test_stamps_stay_on_the_step_grid_and_never_go_backwards():
    fake, wall = clock()
    fake.elapsed_ns = 1_234_567
    wall.rebase(0)
    assert wall.start_ns % DT == 0
    before = wall.start_ns
    fake.elapsed_ns -= 1_000_000
    wall.rebase(0)
    assert wall.start_ns == before


def test_slower_speed_runs_the_world_slower_so_its_stamps_fall_behind_wall_time():
    fake, wall = clock(speed=0.5)
    wall.rebase(0)
    fake.elapsed_ns = 40_000_000
    steps = wall.steps_due(0)
    assert steps == 10
    assert not wall.rebased()
    assert fake.time_ns() - (wall.start_ns + steps * DT) == 20_000_000


def test_invalid_settings_are_refused():
    with pytest.raises(ValueError):
        WallClock(0, max_burst_ns=0)
    with pytest.raises(ValueError):
        WallClock(DT, speed=0, max_burst_ns=0)
    with pytest.raises(ValueError):
        WallClock(DT, max_burst_ns=-1)


def test_waker_returns_at_once_when_nothing_is_due():
    waker = Waker()
    try:
        waker.wait(0)
        waker.wait(-1.0)
    finally:
        waker.close()


def test_a_wake_ends_a_wait_however_long_it_asks_for():
    waker = Waker()
    try:
        # A wake before the wait ends it at once, and is used up by it.
        waker.wake()
        waker.wait(math.inf)
        # A wake from another thread ends a wait already sleeping.
        sleeping = threading.Thread(target=waker.wait, args=(math.inf,))
        sleeping.start()
        waker.wake()
        sleeping.join()
    finally:
        waker.close()


def test_a_wake_after_close_is_harmless():
    waker = Waker()
    waker.close()
    waker.wake()
