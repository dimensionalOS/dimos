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

"""A 160 ms host pause with fixed 2 ms MuJoCo steps, on the wall clock every stamp is. No device or model downloads."""

from contextlib import ExitStack
from itertools import pairwise

import pytest

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.protocol.tf.tf import TF
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.pacing import Waker
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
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
            expirations.append(measured_ns(state))
        if len(frames) >= 51:
            sim._done.set()
        # The wakeup after the 40 ms observation arrives 160 ms late.
        elapsed = round(delay * 1e9) + (160 * MS if len(frames) == 21 else 0)
        clock.time_ns.return_value += elapsed
        clock.monotonic.return_value += elapsed / 1e9

    # Every pacing wait advances the virtual clock instead of sleeping.
    mocker.patch.object(Waker, "wait", lambda waker, seconds: wait(max(0.0, seconds)))
    sim._waker = Waker()
    # A sample with no entity paths yet (no world loaded): the command applies at once.
    sim.submit(command(WorldState(timestamp=unix_time(ORIGIN)), ttl=0.1))
    sim._run()
    status = sim.status()
    assert status["error"] == ""
    assert status["late_steps"] == 1
    assert status["accepted_commands"] == status["expired_targets"] == 1
    # Physics takes every step, but the pause is in every stamp: the target's 100 ms of wall time ran out during it.
    assert [frame.sequence for frame in frames] == list(range(51))
    gaps = [measured_ns(later) - measured_ns(earlier) for earlier, later in pairwise(frames)]
    assert gaps[20] == pytest.approx(162 * MS, abs=MS)
    assert max(gaps[:20] + gaps[21:]) < 3 * MS
    assert expirations[0] == measured_ns(frames[21])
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
        imus, joints, control_imus, control_joints = [], [], [], []
        for port, output in (
            (imu.imu, imus),
            (encoder.joint_state, joints),
            (imu.sim_imu, control_imus),
            (encoder.sim_joint_state, control_joints),
        ):
            cleanup.callback(port.subscribe(output.append))

        # Queued samples are processed after the run: a worker's wall time never replaces a sample's acquisition stamp.
        for state in frames:
            await imu.handle_observations(state)
            await encoder.handle_observations(state)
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
            measured_ns(frame) / NS_PER_SECOND
            for frame in frames
            if frame.sequence * sim.config.dt_ns % imu_period_ns == 0
        ]
        for readings in (imus, control_imus):
            assert [reading.ts for reading in readings] == pytest.approx(imu_expected, abs=1e-6)
        assert [joint.position for joint in joints] == [joint.position for joint in control_joints]
