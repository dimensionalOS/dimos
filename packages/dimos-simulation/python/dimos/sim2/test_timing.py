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
from dimos.sim2.state import BODY_WIDTH, ORIENTATION, measured_ns, named_world_state, unix_time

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
    assert [frame.header.sequence for frame in frames] == list(range(51))
    assert all(measured_ns(frame) == frame.header.time_ns for frame in frames)
    gaps = [later.header.time_ns - earlier.header.time_ns for earlier, later in pairwise(frames)]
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
        imu = SimImuModule(
            usd=world,
            sensor=ImuConfig(f"{TOOL}/imu", hz=50),
            publish_sim_time=True,
            sim_step_ns=sim.config.dt_ns,
        )
        cleanup.callback(imu.dispose)
        imu._simulation = mocker.Mock(get_world_usd=mocker.Mock(return_value=world.usd))
        imu.build()
        transforms = TF()
        # Hardware publishes its edges straight onto its tf port.
        mocker.patch.object(imu.tf, "publish", side_effect=transforms.receive_tfmessage)
        encoder = SimJointEncoderModule(sensor=EncoderConfig(None, hz=50), publish_sim_time=True)
        cleanup.callback(encoder.dispose)
        lidar = SimLidarModule(
            usd=world,
            sensor=LidarConfig(f"{TOOL}/lidar"),
            raycaster=MujocoRaycaster,
            sim_step_ns=sim.config.dt_ns,
        )
        cleanup.callback(lidar.dispose)
        lidar.build()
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

        # Queued samples are processed after the run: a worker's wall time never replaces a sample's acquisition stamp.
        for state in frames:
            await imu.handle_observations(state)
            await encoder.handle_observations(state)
            lidar.acquire(state)
        # TF is published on wall-clock periods, the IMU on simulation time: each reading has a transform within one TF period.
        for reading in imus:
            assert (
                transforms.get("world", f"{TOOL}/imu", reading.ts, 1 / imu.config.tf_hz) is not None
            )

        # Every reading carries its frame's wall-clock capture, so the pause is in them too, sim streams included.
        expected = [(ORIGIN + ms * MS) / NS_PER_SECOND for ms in (0, 20, 40, 202, 220, 240)]
        for readings in (joints, control_joints):
            assert [reading.ts for reading in readings] == pytest.approx(expected, abs=1e-6)
        # The IMU reads every 20 ms of simulation, whatever the pause did to the wall clock.
        imu_period_ns = round(NS_PER_SECOND / imu.config.sensor.hz)
        imu_expected = [
            frame.header.time_ns / NS_PER_SECOND
            for frame in frames
            if frame.header.sequence * sim.config.dt_ns % imu_period_ns == 0
        ]
        for readings in (imus, control_imus):
            assert [reading.ts for reading in readings] == pytest.approx(imu_expected, abs=1e-6)
        assert [joint.position for joint in joints] == [joint.position for joint in control_joints]
        # Physics took every step, so the sweep over the pause is cast on simulation time, its points stamped across the pause.
        (scan,) = scans
        assert scan.ts == pytest.approx(ORIGIN / NS_PER_SECOND, abs=1e-6)
        assert scan.offset_times_u32().max() > 160 * MS


def scan_window(*wall_ms):
    """Samples 10 ms of simulation apart, measured at ``wall_ms``, as a sweep's pose history holds them."""
    states = deque()
    for tick, wall in enumerate(wall_ms):
        sample = WorldState(
            header=SampleHeader(time_ns=ORIGIN + wall * MS, sequence=tick * 5),
            timestamp=unix_time(ORIGIN + wall * MS),
        )
        states.append((tick * 10 * MS, sample))
    return states


def test_late_observations_do_not_shift_sweep_boundaries(mocker):
    sweep = LidarSweep(LidarConfig("lidar"), lambda _: None)
    sweep.open(mocker.Mock(), 2 * MS)
    starts = []
    for ms in range(0, 313, 6):
        sample = WorldState(
            header=SampleHeader(time_ns=ORIGIN + ms * MS, sequence=ms // 2),
            timestamp=unix_time(ORIGIN + ms * MS),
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
    result = _scan_timing(window, 5 * MS, np.array([0, 5, 10, 15, 20]) * MS, duration_ns=20 * MS)
    assert result is not None
    start, offsets = result
    assert start == (ORIGIN + 10 * MS) / 1e9
    np.testing.assert_array_equal(offsets, np.array([0, 10, 95, 180, 185]) * MS)


@pytest.mark.parametrize("bad_stamp", [-256, 5000])
def test_unrepresentable_scan_is_dropped_and_the_next_one_recovers(bad_stamp):
    window = scan_window(0, bad_stamp, 5010, 5020)
    offsets = np.array([0, 5, 10]) * MS
    assert _scan_timing(window, 0, offsets, duration_ns=10 * MS) is None
    result = _scan_timing(window, 20 * MS, offsets, duration_ns=10 * MS)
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
    timing = _scan_timing(scan_window(0, 10, 20, 5), 0, np.array([0, 19 * MS]), duration_ns=19 * MS)
    assert timing is not None
    np.testing.assert_array_equal(timing[1], [0, 19 * MS])


class PoseRecorder:
    """A raycaster that records which sample (by sequence) each group of rays is cast from; every ray hits at 1 m."""

    def __init__(self):
        self.cast_from = []

    def set_poses(self, sample):
        self.cast_from.append(sample.header.sequence)

    def cast(self, origins, directions, exclude_body=None):
        return np.ones(len(origins)), -directions


def lidar_sweeps(wall_ns):
    """The sweep starts, their stamps and the samples their rays are cast from, for 300 ms of 2 ms steps measured at ``wall_ns(step)``."""
    rows = np.zeros((1, BODY_WIDTH))
    rows[0, ORIENTATION] = (0, 0, 0, 1)
    recorder = PoseRecorder()
    sweep = LidarSweep(LidarConfig("lidar", publish_truth=False), lambda _: None)
    sweep.open(recorder, 2 * MS)
    starts, stamps = [], []
    for step in range(151):
        header = SampleHeader(time_ns=wall_ns(step), sequence=step)
        sample = named_world_state(
            WorldState(header=header, timestamp=unix_time(wall_ns(step))), ["lidar"], rows
        )
        start = sweep.due(sample)
        if start is not None:
            raw, _ = sweep.cast(start)
            starts.append(start)
            stamps.append(raw.ts)
    return starts, stamps, recorder.cast_from


def test_a_jittery_wall_clock_moves_no_sweep_and_no_pose_a_sweep_is_cast_from():
    jitter = np.random.default_rng(0).integers(0, 19 * MS // 10, 151)
    steady = lidar_sweeps(lambda step: ORIGIN + step * 2 * MS)
    jittery = lidar_sweeps(lambda step: ORIGIN + step * 2 * MS + int(jitter[step]))
    # Sweeps start every 100 ms of simulation, each cast from the same steps whatever the wall clock did.
    assert steady[0] == jittery[0] == [0, 100 * MS, 200 * MS]
    assert steady[2] == jittery[2]
    # Only the published stamps follow the wall clock.
    assert steady[1] == pytest.approx([(ORIGIN + start) / NS_PER_SECOND for start in steady[0]])
    assert jittery[1] == pytest.approx(
        [(ORIGIN + start + int(jitter[start // (2 * MS)])) / NS_PER_SECOND for start in steady[0]]
    )
