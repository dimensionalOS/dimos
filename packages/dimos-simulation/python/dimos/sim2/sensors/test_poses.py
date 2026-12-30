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

from contextlib import ExitStack
from queue import Queue
import threading
import uuid

import pytest
from reactivex.subject import Subject

from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.poses import _PoseSensorModule


@pytest.fixture
def sensor(mocker):
    scene = UsdModel.from_layer('#usda 1.0\ndef Xform "world" {}\n')
    module = CameraRenderModule(
        scene=scene, renderer=mocker.Mock(), cameras=("camera",), rpc_name=uuid.uuid4().hex
    )
    with ExitStack() as cleanup:
        source = Subject()
        cleanup.callback(source.dispose)
        mocker.patch.object(
            module.observations, "subscribe", side_effect=lambda cb: source.subscribe(cb).dispose
        )
        cleanup.callback(module.stop)
        module.start()
        yield module, source


@pytest.fixture
def sensor_input(sensor, mocker):
    module, source = sensor
    received = []
    consuming, release, drained = threading.Event(), threading.Event(), threading.Event()

    def acquire(sample, *, latest):
        received.append(sample.header.time_ns)
        if len(received) == 1:
            consuming.set()
            assert release.wait(5)
        if latest and sample.header.time_ns > 0:
            drained.set()

    mocker.patch.object(module, "acquire", side_effect=acquire)
    with ExitStack() as cleanup:
        _PoseSensorModule._configure(module, [])
        blocked, unblock = threading.Event(), threading.Event()

        async def busy_loop():
            blocked.set()
            assert unblock.wait(5)

        future = module.spawn(busy_loop())
        cleanup.callback(lambda: future.result(timeout=5))
        cleanup.callback(unblock.set)
        cleanup.callback(release.set)
        assert blocked.wait(5)
        yield module, source, received, consuming, release, drained


def test_sensor_retains_ordered_samples_while_dispatch_and_acquisition_are_busy(sensor_input):
    module, source, received, consuming, release, drained = sensor_input
    source.on_next(WorldState(header=SampleHeader(time_ns=0)))
    assert consuming.wait(5)
    for tick in range(1, 51):
        source.on_next(WorldState(header=SampleHeader(time_ns=tick * 2_000_000)))
    release.set()
    assert drained.wait(5)
    assert received == [tick * 2_000_000 for tick in range(51)]
    assert module.statistics()["dropped_inputs"] == 0


def test_sensor_bounds_backlog_and_reports_each_overflow(sensor_input):
    module, source, received, consuming, release, drained = sensor_input
    source.on_next(WorldState(header=SampleHeader(time_ns=0)))
    assert consuming.wait(5)
    for tick in range(1, 131):
        source.on_next(WorldState(header=SampleHeader(time_ns=tick * 2_000_000)))
    release.set()
    assert drained.wait(5)
    assert received == [0, *[tick * 2_000_000 for tick in range(3, 131)]]
    assert module.statistics()["dropped_inputs"] == 2


@pytest.mark.parametrize("stage", ["open_sensor", "acquire"])
def test_sensor_reports_worker_failure_to_module_watchers(sensor, stage, mocker):
    module, source = sensor
    events = Queue()
    module.watch_modules(events.put, rpc_name=module.config.rpc_name)
    error = RuntimeError("render failed")
    mocker.patch.object(module, stage, side_effect=error)

    _PoseSensorModule._configure(module, [])
    source.on_next(WorldState())

    event = events.get(timeout=5)
    assert (event.event, event.error) == ("module_crashed", "RuntimeError: render failed")
    assert module.statistics()["error"] == repr(error)
