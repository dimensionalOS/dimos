# Copyright 2026-2027 Dimensional Inc.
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

from contextlib import ExitStack

import numpy as np

from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.backend.mujoco.backend import MujocoBackend
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.sim2.state import timestamp, wall_time_ns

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

    def wait(delay):
        state = sim._observations.get_nowait()
        frames.append(WorldState.lcm_decode(state.lcm_encode()))
        if sim.status()["expired_targets"]:
            expirations.append(wall_time_ns(state))
        if wall_time_ns(state) - ORIGIN >= 100 * MS or len(frames) >= 51:
            sim._done.set()
        # The wakeup after the 40 ms observation arrives 1.16 s late.
        elapsed = round(delay * 1e9) + (1160 * MS if len(frames) == 21 else 0)
        clock.time_ns.return_value += elapsed
        clock.monotonic.return_value += elapsed / 1e9

    mocker.patch.object(sim._done, "wait", side_effect=wait)
    # Not yet loaded: submit against the anchor _load() will read off the mocked clock.
    sim.submit(command(WorldState(timestamp=timestamp(ORIGIN)), ttl=0.1))
    sim._run()
    status = sim.status()
    assert status["error"] == ""
    assert status["late_steps"] == 1
    assert status["accepted_commands"] == status["expired_targets"] == 1
    assert expirations == [ORIGIN + 100 * MS]
    assert [wall_time_ns(s) - ORIGIN for s in frames] == list(range(0, 101 * MS, 2 * MS))
    assert wall_time_ns(frames[0]) == ORIGIN
    # The simulation's own clock is deterministic: a real host pause never shifts it.
    assert wall_time_ns(frames[21]) - wall_time_ns(frames[20]) == 2 * MS
    return frames


async def test_host_pause_does_not_consume_a_scan_or_expire_a_target(
    mujoco_usd, world, command, mocker
):
    with ExitStack() as cleanup:
        sim = SimModule(scene=world, backend=MujocoBackend)
        cleanup.callback(sim.stop)
        sim._scene = world
        frames = run_with_pause(sim, command, mocker)
        imu = SimImuModule(usd=world, sensor=ImuConfig(f"{TOOL}/imu", hz=50), publish_sim_time=True)
        cleanup.callback(imu.dispose)
        imu.world = sim
        imu.build()
        # Hardware publishes fixed mounts at startup. Only moving edges follow readings.
        moving = mocker.patch.object(imu.tf, "publish")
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
        assert len(moving.call_args_list) == len(imus)
        for call, reading in zip(moving.call_args_list, imus, strict=True):
            assert {edge.ts for edge in call.args[0].transforms} == {reading.ts}

        # publish_sim_time's stream is the same clock as the regular one now.
        for readings in (control_imus, control_joints, imus, joints):
            assert [r.ts for r in readings] == [wall_time_ns(s) / 1e9 for s in frames[::10]]
        assert [r.position for r in joints] == [r.position for r in control_joints]
        assert len(scans) == 1
        assert scans[0].ts == imus[0].ts
        # Firing times spread across nearly the whole scan period, not bunched at one instant.
        assert np.ptp(scans[0].offset_times_u32()) > 90 * MS


def test_late_observations_do_not_shift_sweep_boundaries():
    sweep = LidarSweep(LidarConfig("lidar"), lambda _: None)
    starts = []
    for ms in range(0, 313, 6):
        sample = WorldState(sequence=ms // 6, timestamp=timestamp(ORIGIN + ms * MS))
        start = sweep.due(sample)
        if start is not None:
            starts.append(start)
            timing = sweep.timing(start, np.array([0, 99 * MS]))
            assert timing is not None
            stamp, offsets = timing
            assert stamp == start / 1e9
            np.testing.assert_array_equal(offsets, [0, 99 * MS])
    assert starts == [ORIGIN, ORIGIN + 100 * MS, ORIGIN + 200 * MS]
