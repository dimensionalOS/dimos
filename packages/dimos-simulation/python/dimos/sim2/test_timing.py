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

"""A 160 ms host pause with fixed 2 ms MuJoCo steps. No device or model downloads."""

from collections import deque
from contextlib import ExitStack
from threading import Event

import numpy as np
import pytest

from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.tf.tf import TF
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep, _scan_timing
from dimos.sim2.state import source_id, timestamp, wall_time_ns
from dimos.utils.testing.waiting import wait_until

MS = 1_000_000
ORIGIN = 1_700_000_000_000_000_000
TOOL = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool"


def run_with_pause(sim, command, mocker):
    """Run the real pacing loop with a virtual host clock and drain its publisher queue."""
    clock = mocker.patch("dimos.sim2.modules.sim.time")
    mocker.patch("dimos.sim2.physics.interface.time", clock)
    clock.monotonic.return_value = 0.0
    clock.time_ns.return_value = ORIGIN
    frames = []
    expirations = []

    step = sim._step

    def observe_step():
        # A step past its pacing deadline need not wait. Inspect every physics step.
        step()
        state = sim._observations.get_nowait()
        frames.append(WorldState.lcm_decode(state.lcm_encode()))
        if sim.status()["expired_targets"]:
            expirations.append(state.header.time_ns)
        if state.header.time_ns >= 100 * MS or len(frames) >= 51:
            sim._done.set()

    def wait(delay):
        # The wakeup after the 40 ms observation arrives 160 ms late.
        elapsed = round(delay * 1e9) + (160 * MS if len(frames) == 21 else 0)
        clock.time_ns.return_value += elapsed
        clock.monotonic.return_value += elapsed / 1e9

    mocker.patch.object(sim, "_step", side_effect=observe_step)
    mocker.patch.object(sim._wake, "wait", side_effect=wait)
    sim.submit(command(sim._header("test"), ttl=0.1))
    sim._run()
    status = sim.status()
    assert status["error"] == ""
    assert status["late_steps"] == 1
    assert status["accepted_commands"] == status["expired_targets"] == 1
    assert expirations == [100 * MS]
    assert [s.header.time_ns for s in frames] == list(range(0, 101 * MS, 2 * MS))
    assert wall_time_ns(frames[0]) == ORIGIN
    assert wall_time_ns(frames[21]) - wall_time_ns(frames[20]) == pytest.approx(
        (160 + 2 / sim.config.playback_rate) * MS, abs=1
    )
    return frames


@pytest.mark.parametrize(
    ("use_sim_time", "rate"), [(False, 1.0), (True, 1.0), (True, 0.5), (True, 0.35)]
)
async def test_host_pause_does_not_consume_a_scan_or_expire_a_target(
    mujoco_usd, world, command, mocker, use_sim_time, rate
):
    with ExitStack() as cleanup:
        sim = SimModule(
            playback_rate=rate, use_sim_time=use_sim_time, scene=world, backend=MujocoBackend
        )
        cleanup.callback(sim.stop)
        sim._scene = world
        frames = run_with_pause(sim, command, mocker)
        imu = SimImuModule(
            usd=world,
            sensor=ImuConfig(f"{TOOL}/imu", hz=50),
            publish_sim_time=True,
            use_sim_time=use_sim_time,
        )
        cleanup.callback(imu.dispose)
        imu._simulation = sim
        imu.build()
        transforms = TF()
        mocker.patch.object(imu, "_tf", transforms)
        encoder = SimJointEncoderModule(
            sensor=EncoderConfig(None, hz=50), publish_sim_time=True, use_sim_time=use_sim_time
        )
        cleanup.callback(encoder.dispose)
        lidar = SimLidarModule(
            usd=world,
            sensor=LidarConfig(f"{TOOL}/lidar"),
            raycaster=MujocoRaycaster,
            use_sim_time=use_sim_time,
        )
        cleanup.callback(lidar.dispose)
        lidar.open_sensor(world)
        cleanup.callback(lidar.close_sensor)

        imus, joints, control_imus, control_joints, scans = [], [], [], [], []
        for port, output in (
            (imu.imu, imus),
            (encoder.joint_state, joints),
            (imu.sim_imu, control_imus),
            (encoder.sim_joint_state, control_joints),
            (lidar.lidar, scans),
        ):
            cleanup.callback(port.subscribe(output.append))

        # Process queued samples after the run. A worker's current wall time
        # must never replace a sample's original acquisition timestamp.
        for state in frames:
            await imu.handle_observations(state)
            await encoder.handle_observations(state)
            lidar.acquire(state)
            if state.header.time_ns % (20 * MS) == 0:
                stamp = (state.header.time_ns if use_sim_time else wall_time_ns(state)) / 1e9
                assert transforms.get("world", f"{TOOL}/imu", stamp, 0.000001) is not None

        for readings in (control_imus, control_joints):
            assert [r.ts for r in readings] == [0, 0.02, 0.04, 0.06, 0.08, 0.1]
        for readings in (imus, joints):
            assert [r.ts for r in readings] == [
                (s.header.time_ns if use_sim_time else wall_time_ns(s)) / 1e9 for s in frames[::10]
            ]
        assert [r.position for r in joints] == [r.position for r in control_joints]
        assert len(scans) == 1
        assert scans[0].ts == imus[0].ts
        assert type(scans[0]).lcm_decode(scans[0].lcm_encode()).ts == scans[0].ts
        sweep = np.ptp(scans[0].offset_times_u32())
        if use_sim_time:
            assert 90 * MS < sweep <= 100 * MS
        else:
            assert sweep > 240 * MS


def test_blocked_consumer_does_not_extend_target_or_stop_physics(mujoco_usd, world, command):
    sim = SimModule(scene=world, use_sim_time=True, backend=MujocoBackend)
    blocked, release = Event(), Event()

    def stalled_policy(sample):
        if not blocked.is_set():
            blocked.set()
            release.wait(5)
            # Its first inference finished too late to apply.
            late = command(sample.header, ttl=0.1)
            late.header.source_id = source_id("policy")
            sim.submit(late)

    unsubscribe = sim.observations.subscribe(stalled_policy)
    try:
        sim.submit(command(sim._header("test"), ttl=0.1))
        sim._scene = world
        sim._start_physics()
        assert blocked.wait(2)
        start = sim.status()["time_ns"]
        wait_until(lambda: sim.status()["time_ns"] >= start + 200 * MS, timeout=3)
        status = sim.status()
        assert status["accepted_commands"] == status["expired_targets"] == 1
        assert status["dropped_observations"] > 0
        release.set()
        wait_until(lambda: sim.status()["rejected_commands"] == 1, timeout=2)
        assert sim.status()["accepted_commands"] == 1
        assert "command validity" in sim.status()["last_rejection"]
    finally:
        release.set()
        unsubscribe()
        sim.stop()


def scan_window(*wall_ms):
    states = deque()
    for tick, wall in enumerate(wall_ms):
        states.append(
            WorldState(
                header=SampleHeader(sequence=tick, time_ns=tick * 10 * MS),
                timestamp=timestamp(ORIGIN + wall * MS),
            )
        )
    return states


def test_late_observations_do_not_shift_sweep_boundaries():
    sweep = LidarSweep(LidarConfig("lidar"), lambda _: None)
    starts = []
    for ms in range(0, 313, 6):
        sample = WorldState(
            header=SampleHeader(sequence=ms // 6, time_ns=ms * MS),
            timestamp=timestamp(ORIGIN + ms * MS),
        )
        start = sweep.due(sample)
        if start is not None:
            starts.append(start)
            timing = sweep.timing(start, np.array([0, 99 * MS]))
            assert timing is not None
            stamp, offsets = timing
            assert stamp == (ORIGIN + start) / 1e9
            np.testing.assert_array_equal(offsets, [0, 99 * MS])
    assert starts == [0, 100 * MS, 200 * MS]


def test_scan_start_and_offsets_follow_the_recorded_samples_at_variable_speed():
    window = scan_window(0, 20, 190, 200)
    result = _scan_timing(window, 5 * MS, np.array([0, 5, 10, 15, 20]) * MS)
    assert result is not None
    start, offsets = result
    assert start == (ORIGIN + 10 * MS) / 1e9
    np.testing.assert_array_equal(offsets, np.array([0, 10, 95, 180, 185]) * MS)


@pytest.mark.parametrize("bad_stamp", [-256, 5000])
def test_unrepresentable_scan_is_dropped_and_the_next_one_recovers(bad_stamp):
    window = scan_window(0, bad_stamp, 5010, 5020)
    offsets = np.array([0, 5, 10]) * MS
    assert _scan_timing(window, 0, offsets) is None
    result = _scan_timing(window, 20 * MS, offsets)
    assert result is not None
    assert result[0] == (ORIGIN + 5010 * MS) / 1e9
    np.testing.assert_array_equal(result[1], offsets)


def test_empty_first_scan_remains_a_timed_scan():
    cloud = PointCloud2.from_numpy(
        np.empty((0, 3)), timestamp=0.0, offset_times=np.empty(0, dtype=np.uint32)
    )
    decoded = PointCloud2.lcm_decode(cloud.lcm_encode())
    assert decoded.ts == 0
    assert decoded.offset_times_u32().size == 0


@pytest.mark.parametrize("hits", [[], [0, 19 * MS]])
def test_clock_correction_after_the_last_hit_but_inside_the_sweep_drops_scan(hits):
    window = scan_window(0, 10, 20, 5)
    offsets = np.array(hits, dtype=np.int64)
    assert _scan_timing(window, 0, offsets, duration_ns=30 * MS) is None
    assert _scan_timing(window, 0, offsets, duration_ns=20 * MS) is not None


def test_queued_later_clock_correction_does_not_invalidate_completed_firings():
    timing = _scan_timing(scan_window(0, 10, 20, 5), 0, np.array([0, 19 * MS]))
    assert timing is not None
    np.testing.assert_array_equal(timing[1], [0, 19 * MS])
