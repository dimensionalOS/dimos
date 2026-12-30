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
import uuid

import pytest
from reactivex.subject import Subject

from dimos.core.clock import Clock
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module
from dimos.core.stream import Out
from dimos.core.transport_factory import make_transport
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.protocol.tf.tf import TF
from dimos.utils.testing.waiting import wait_until


def tick(ms, sequence=None, source=1):
    return SampleHeader(
        source_id=source, time_ns=ms * 1_000_000, sequence=ms if sequence is None else sequence
    )


def test_clock_starts_at_zero_and_rejects_reordering_and_foreign_sources():
    clock = Clock(True)
    assert not clock.ready
    assert clock.advance(tick(0))
    assert clock.ready and clock.time() == 0
    assert clock.advance(tick(20))
    assert not clock.advance(tick(19))
    assert not clock.advance(tick(20))
    assert not clock.advance(tick(500, source=2))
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
        try:
            stop.set()
            clock.wake()
            assert pending.result(timeout=2) is None
        finally:
            clock.close()


async def test_sleep_is_driven_by_ticks_and_cancels_on_close():
    clock = Clock(True)
    clock.advance(tick(0))
    timer = asyncio.create_task(clock.sleep_async(0.1))
    await asyncio.sleep(0)
    clock.advance(tick(99))
    await asyncio.sleep(0)
    await asyncio.sleep(0)
    assert not timer.done()
    clock.advance(tick(100))
    await asyncio.wait_for(timer, 2)
    paused = asyncio.create_task(clock.sleep_async(1))
    await asyncio.sleep(0)
    clock.close()
    with pytest.raises(asyncio.CancelledError):
        await paused


def test_rewind_clears_tf_and_rejects_packets_from_before_reset():
    clock = Clock(True)
    tf = TF()
    tf.bind_clock(clock)
    clock.advance(tick(500))
    tf.publish(Transform(frame_id="a", child_frame_id="b", ts=0.5))
    assert tf.get("a", "a").ts == 0.5
    assert tf.get("a", "b").ts == 0.5
    assert clock.advance(tick(0, sequence=501))
    assert not clock.advance(tick(600, sequence=499))
    assert tf.get("a", "b", warn=False) is None
    assert tf.get("a", "a").ts == 0


@pytest.mark.parametrize("backend", ["lcm", "zenoh"])
def test_module_override_keeps_live_clock_in_simulated_graph(request, backend):
    graph = GlobalConfig(use_sim_time=True, transport=backend)
    robot = Module(g=graph)
    request.addfinalizer(robot.stop)
    live = Module(g=graph, use_sim_time=False)
    request.addfinalizer(live.stop)
    live.start()
    for ms in (30, 10):
        # A late retry from the previous publisher must not reach the new subscription.
        robot.config.g.clock_topic = f"ticks_{uuid.uuid4().hex[:8]}"
        publisher = make_transport(robot.config.g.clock_topic, SampleHeader, g=robot.config.g)
        request.addfinalizer(publisher.stop)
        publisher.start()
        robot.start()
        assert not robot.clock.ready

        def received(ms=ms, publisher=publisher):
            if robot.time() == ms / 1000:
                return True
            publisher.broadcast(None, tick(ms))
            return False

        wait_until(received, timeout=3)
        assert live.time() > 1_000_000_000
        robot.stop()


def test_restart_waits_for_previous_rpc_and_loop_to_close(request, mocker):
    module = Module(use_sim_time=True)
    request.addfinalizer(module.stop)
    module.start()
    module.clock.advance(tick(30))
    old_loop = module._loop_thread
    closing, release, restarting = Event(), Event(), Event()
    close_rpc = module._close_rpc

    def blocked_close():
        closing.set()
        assert release.wait(5)
        close_rpc()

    def restart():
        restarting.set()
        module.start()

    mocker.patch.object(module, "_close_rpc", side_effect=blocked_close)
    with ThreadPoolExecutor(max_workers=2) as pool:
        stopping = pool.submit(module.stop)
        try:
            assert closing.wait(2)
            starting = pool.submit(restart)
            assert restarting.wait(2)
            assert not starting.done()
        finally:
            release.set()
        stopping.result(timeout=3)
        starting.result(timeout=3)
    assert not old_loop.is_alive()
    assert module._loop_thread.is_alive()
    assert module.rpc is not None
    assert not module.clock.ready
    assert module.clock.advance(tick(10))


def test_stop_runs_cancelled_dispatcher_cleanup_before_restart(request):
    module = Module()
    request.addfinalizer(module.stop)
    module.start()
    messages = Subject()
    started, cleaned = Event(), Event()

    async def consume(_):
        try:
            started.set()
            await asyncio.Event().wait()
        finally:
            cleaned.set()

    module.process_observable(messages, consume)
    messages.on_next(1)
    assert started.wait(2)
    module.stop()
    assert cleaned.is_set()


def test_declared_clock_output_does_not_replace_private_clock(request):
    class Source(Module):
        clock: Out[SampleHeader]

    source = Source(use_sim_time=True)
    request.addfinalizer(source.stop)
    assert source.outputs["clock"] is source.clock
    source.start()
    assert source.time() == 0


@pytest.mark.parametrize("simulated", [True, False])
def test_first_binding_is_not_a_reset_and_host_shutdown_interrupts_wait(mocker, simulated):
    clock = Clock(simulated)
    blocked = Event()
    wait = clock._cv.wait

    def waiting(timeout=None):
        blocked.set()
        return wait(timeout)

    mocker.patch.object(clock._cv, "wait", side_effect=waiting)
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(clock.sleep, 0.01 if simulated else 5, Event())
        try:
            assert blocked.wait(timeout=2)
            if simulated:
                assert clock.advance(tick(10, sequence=4))
                assert not future.result(timeout=2)
            else:
                clock.close()
                assert future.result(timeout=2)
                assert next(clock.ticks(1, Event()), None) is None
        finally:
            clock.close()


async def test_rewind_cancels_the_previous_episode_sleep():
    clock = Clock(True)
    clock.advance(tick(300))
    timer = asyncio.create_task(clock.sleep_async(0.1))
    await asyncio.sleep(0)
    clock.advance(tick(0, sequence=301))
    with pytest.raises(asyncio.CancelledError):
        await asyncio.wait_for(timer, timeout=2)
