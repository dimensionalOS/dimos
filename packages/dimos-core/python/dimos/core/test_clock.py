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

import asyncio
from concurrent.futures import ThreadPoolExecutor
from threading import Event

import pytest

from dimos.core.clock import Clock
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.protocol.tf.tf import TF


def tick(ms, epoch=0, source="world"):
    return SampleHeader(
        clock_id=source, source_id="physics", epoch=epoch, time_ns=ms * 1_000_000, sequence=ms
    )


def test_clock_starts_at_zero_and_rejects_reordering_and_foreign_sources():
    clock = Clock(True)
    assert not clock.ready
    assert clock.advance(tick(0))
    assert clock.ready and clock.time() == 0
    assert clock.advance(tick(20))
    assert not clock.advance(tick(19))
    assert not clock.advance(tick(20))
    assert not clock.advance(tick(500, source="other"))
    assert clock.time() == 0.02


def test_timer_skips_missed_ticks_and_can_stop_while_paused():
    clock = Clock(True)
    clock.advance(tick(0))
    stop = Event()
    ticks = clock.ticks(0.02, stop)
    assert next(ticks) == 0
    clock.advance(tick(61))
    assert next(ticks) == 0.061
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(next, ticks, None)
        stop.set()
        clock.wake()
        assert pending.result(timeout=2) is None


async def test_sleep_is_driven_by_ticks_and_cancels_on_close():
    clock = Clock(True)
    clock.advance(tick(0))
    timer = asyncio.create_task(clock.sleep_async(0.1))
    await asyncio.sleep(0)
    clock.advance(tick(99))
    await asyncio.sleep(0)
    assert not timer.done()
    clock.advance(tick(100))
    await asyncio.wait_for(timer, 2)
    paused = asyncio.create_task(clock.sleep_async(1))
    await asyncio.sleep(0)
    clock.close()
    with pytest.raises(asyncio.CancelledError):
        await paused


def test_epoch_clears_tf_and_rejects_packets_from_before_reset():
    clock = Clock(True)
    tf = TF()
    tf.bind_clock(clock)
    clock.advance(tick(500))
    tf.publish(Transform(frame_id="a", child_frame_id="b", ts=0.5))
    assert tf.get("a", "a").ts == 0.5
    assert tf.get("a", "b").ts == 0.5
    assert clock.advance(tick(0, epoch=1))
    assert not clock.advance(tick(600))
    assert tf.get("a", "b", warn=False) is None
    assert tf.get("a", "a").ts == 0


def test_module_override_keeps_live_clock_in_simulated_graph(request):
    graph = GlobalConfig(use_sim_time=True)
    robot = Module(g=graph)
    request.addfinalizer(robot.stop)
    live = Module(g=graph, use_sim_time=False)
    request.addfinalizer(live.stop)
    robot.clock.advance(tick(30))
    assert robot.time() == 0.03
    assert live.time() > 1_000_000_000
