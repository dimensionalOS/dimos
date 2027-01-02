# Copyright 2027 Dimensional Inc.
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

"""Prescribe only the measured base and predict the motion of the mechanism."""

from hashlib import sha256

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.sim2.state import model_revision
from dimos.sysid.frames import FrameMotion
from dimos.sysid.identification import Parameter, identify, score
from dimos.sysid.mujoco import MeasuredFrame, Motion


def test_imu_to_moving_mount_uses_relative_velocity_and_sensor_offset() -> None:
    # A spinning support with a carriage moving radially. The IMU is at
    # the centre. Gravity and specific force cancel at the sensor.
    times = np.array([0.0, 0.02, 0.051, 0.08])
    world = Rotation.from_euler("x", 0.4) * Rotation.from_euler("z", 2 * times[:, None])
    gravity = np.array([0, 0, -9.81])
    rates = np.tile([0.0, 0.0, 2.0], (len(times), 1))
    imu = FrameMotion.from_imu(times, world, world.inv().apply(-gravity), rates, gravity)
    offset = np.zeros_like(rates)
    offset[:, 0] = 0.3 + times
    mount = imu.at_frame(
        offset,
        Rotation.from_euler("y", times[:, None]),
        np.tile([1.0, 0, 0], (len(times), 1)),
        np.tile([0, 1.0, 0], (len(times), 1)),
    )
    # Centripetal and Coriolis acceleration, with angular acceleration
    # from the changing direction of the carriage's pitch axis.
    local = world.inv().apply(mount.linear_acceleration)
    np.testing.assert_allclose(local[:, 0], -4 * offset[:, 0])
    np.testing.assert_allclose(local[:, 1], 4)
    np.testing.assert_allclose(local[:, 2], 0, atol=1e-14)
    np.testing.assert_allclose(mount.angular_acceleration, world.apply([-2, 0, 0]), atol=1e-13)
    np.testing.assert_allclose(mount.angular_velocity, world.apply([0, 1, 2]))


def test_frame_resampling_uses_recorded_times_and_shortest_rotation() -> None:
    times = np.array([0.0, 0.01, 0.03])
    rotation = Rotation.from_euler("z", [[170], [179], [-175]], degrees=True)
    accel = np.zeros((3, 3))
    accel[:, 0] = [1, 3, 7]
    measured = FrameMotion(times, rotation, accel, accel, accel)
    sample = measured.sample(np.array([0.005, 0.02]))
    np.testing.assert_allclose(sample.linear_acceleration[:, 0], [2, 5])
    np.testing.assert_allclose(
        sample.orientation.as_matrix(),
        Rotation.from_euler("z", [[174.5], [182.0]], degrees=True).as_matrix(),
    )
    np.testing.assert_array_equal(measured.orientation_only().angular_velocity, 0)


_MECHANISM = """
<mujoco>
    <option timestep="0.002" integrator="{integrator}"/>
    <default><geom contype="0" conaffinity="0"/></default>
    <worldbody>
        <body name="base" pos=".2 .1 -.3" quat=".8 .3 -.2 .1">
            {free}
            <geom type="box" size=".1 .12 .19" mass="4"/>
            <body name="link" pos=".2 .1 .1">
                <joint name="hinge" axis="1 1 0" damping="{damping}"/>
                <geom type="box" pos="0 .14 0" size=".03 .14 .09" mass="1.5"/>
            </body>
        </body>
    </worldbody>
    <actuator><motor joint="hinge"/></actuator>
</mujoco>
"""


def _free_motion(integrator: str):
    """Apply a wrench to a floating base. Observe the response of the hinge."""
    xml = _MECHANISM.format(free="<freejoint/>", damping=0.25, integrator=integrator)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    data.qpos[3:7] = Rotation.from_rotvec([0.2, 0.9, -0.6]).as_quat(scalar_first=True)
    data.qpos[7] = 0.35
    data.qvel[3:] = [0.3, -0.4, 0.15, 0.8]
    data.xfrc_applied[1] = [3, 0, 50, 0.7, -0.9, 0.2]
    dt = model.opt.timestep
    ticks = np.arange(500)
    inputs = 0.5 * np.sin(ticks[:, None] * 0.023)
    quat = np.empty((len(ticks), 4))
    velocity = np.empty((len(ticks) + 1, 6))
    velocity[0] = data.qvel[:6]
    actual = np.empty(len(ticks))
    for k, control in enumerate(inputs):
        quat[k] = data.qpos[3:7]
        data.ctrl[:] = control
        mujoco.mj_step(model, data)
        velocity[k + 1] = data.qvel[:6]
        actual[k] = data.qpos[7]

    # The free joint stores world linear velocity and local angular velocity.
    # Take the integrated change in velocity, including implicit damping.
    rotation = Rotation.from_quat(quat, scalar_first=True)
    acceleration = np.diff(velocity, axis=0) / dt
    frame = FrameMotion(
        ticks * dt,
        rotation,
        acceleration[:, :3],
        rotation.apply(velocity[:-1, 3:]),
        rotation.apply(acceleration[:, 3:]),
    )
    return frame, inputs, ((ticks + 1) * dt, actual)


@pytest.mark.parametrize("integrator", ["Euler", "implicitfast"])
def test_predicted_hinge_matches_independent_free_body_simulation(integrator: str) -> None:
    frame, inputs, observed = _free_motion(integrator)
    xml = _MECHANISM.format(free="", damping=0.25, integrator=integrator)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    data.qpos[0], data.qvel[0] = 0.35, 0.8
    motion = Motion(
        model,
        data,
        inputs,
        {"hinge": observed},
        model_revision=model_revision(xml),
        capture_sha256=sha256(observed[1].tobytes()).hexdigest(),
        simulate=MeasuredFrame("base", frame),
    )
    assert score([motion])["hinge"] < 1e-12
    fit = identify([motion], [Parameter(("hinge",), "damping", 0.1, 0, 1)], unit="hinge")
    assert fit.calibration.values[0].value == pytest.approx(0.25, abs=1e-6)
