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

"""A 160 ms host pause with fixed 2 ms MuJoCo steps, on the wall clock every stamp is. No device or model downloads."""

from collections import deque
from contextlib import ExitStack
from itertools import pairwise

import numpy as np
import pytest

from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.protocol.tf.tf import TF
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.pacing import Waker
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep, _scan_timing
from dimos.sim2.state import measured_ns, unix_time

MS = 1_000_000
ORIGIN = 1_700_000_000_000_000_000
TOOL = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool"


def run_with_pause(sim, command, mocker):
    """Run the real pacing loop with a virtual host clock and drain its publisher queue."""
    clock = mocker.patch("dimos.sim2.modules.sim.time")
    clock.monotonic.return_value = 0.0
    clock.time_ns.return_value = ORIGIN
    frames = []
    expirations = []

    def wait(delay):
        state = sim._observations.get_nowait()
        frames.append(WorldState.lcm_decode(state.lcm_encode()))
        if sim.status()["expired_targets"]:
            expirations.append(state.header.time_ns)
        if len(frames) >= 51:
            sim._done.set()
        # The wakeup after the 40 ms observation arrives 160 ms late.
        elapsed = round(delay * 1e9) + (160 * MS if len(frames) == 21 else 0)
        clock.time_ns.return_value += elapsed
        clock.monotonic.return_value += elapsed / 1e9

    # Every pacing wait advances the virtual clock instead of sleeping.
    mocker.patch.object(Waker, "wait", lambda waker, seconds: wait(max(0.0, seconds)))
    sim._waker = Waker()
    # A header at the run's start: the command applies at once.
    sim.submit(command(SampleHeader(time_ns=ORIGIN), ttl=0.1))
    sim._run()
    status = sim.status()
    assert status["error"] == ""
    assert status["late_steps"] == 1
    assert status["accepted_commands"] == status["expired_targets"] == 1
    # Physics takes every step, but the pause is in every stamp: the target's 100 ms of wall time ran out during it.
    assert [s.header.sequence for s in frames] == list(range(51))
    assert all(measured_ns(s) == s.header.time_ns for s in frames)
    gaps = [b.header.time_ns - a.header.time_ns for a, b in pairwise(frames)]
    assert gaps[20] == pytest.approx(162 * MS, abs=MS)
    assert max(gaps[:20] + gaps[21:]) < 3 * MS
    assert expirations[0] == frames[21].header.time_ns
    return frames


async def test_a_host_pause_is_in_every_stamp_and_expires_a_target_on_wall_time(
    mujoco_usd, world, command, mocker
):
    with ExitStack() as cleanup:
        # Fixed steps, paced to the virtual host clock.
        sim = SimModule(scene=world, backend=MujocoBackend, wall_time=False)
        cleanup.callback(sim.stop)
        sim._scene = world
        frames = run_with_pause(sim, command, mocker)
        imu = SimImuModule(usd=world, sensor=ImuConfig(f"{TOOL}/imu", hz=50), publish_sim_time=True)
        cleanup.callback(imu.dispose)
        imu._simulation = mocker.Mock(get_world_usd=mocker.Mock(return_value=world.usd))
        imu.build()
        transforms = TF()
        # Hardware publishes its edges straight onto its tf port.
        mocker.patch.object(imu.tf, "publish", side_effect=transforms.receive_tfmessage)
        encoder = SimJointEncoderModule(sensor=EncoderConfig(None, hz=50), publish_sim_time=True)
        cleanup.callback(encoder.dispose)
        lidar = SimLidarModule(
            usd=world, sensor=LidarConfig(f"{TOOL}/lidar"), raycaster=MujocoRaycaster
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
        for reading in imus:
            assert transforms.get("world", f"{TOOL}/imu", reading.ts, 0.000001) is not None

        # Every reading carries its frame's wall-clock capture, so the pause is in them too, sim streams included.
        expected = [(ORIGIN + ms * MS) / NS_PER_SECOND for ms in (0, 20, 40, 202, 220, 240)]
        for readings in (imus, joints, control_imus, control_joints):
            assert [r.ts for r in readings] == pytest.approx(expected, abs=1e-6)
        assert [r.position for r in joints] == [r.position for r in control_joints]
        # The pause left 160 ms of wall time without poses, so the sweep over it is dropped, not cast from stale ones.
        assert scans == []


def scan_window(*wall_ms):
    states = deque()
    for tick, wall in enumerate(wall_ms):
        states.append(
            WorldState(
                header=SampleHeader(time_ns=tick * 10 * MS),
                timestamp=unix_time(ORIGIN + wall * MS),
            )
        )
    return states


def test_late_observations_do_not_shift_sweep_boundaries():
    sweep = LidarSweep(LidarConfig("lidar"), lambda _: None)
    starts = []
    for ms in range(0, 313, 6):
        sample = WorldState(
            header=SampleHeader(time_ns=ms * MS), timestamp=unix_time(ORIGIN + ms * MS)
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
