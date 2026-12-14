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

"""Equivalent G1 command fields must produce the same simulator actuator forces."""

from contextlib import closing

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command
from dimos.sim2.physics import mujoco as backend_module
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets


@pytest.fixture
def servo(mocker):
    # Replace only USD compilation. Command application, MuJoCo dynamics and
    # force limiting are real, without downloading a robot or starting workers.
    spec = mujoco.MjSpec.from_string("""
    <mujoco><compiler angle="radian"/><option gravity="0 0 0"/>
      <worldbody><body name="motor">
        <joint name="joint" range="-1 1" actuatorfrcrange="-35 35"/>
        <geom type="sphere" size="0.1" mass="1"/>
      </body></worldbody>
      <actuator><general joint="joint" biastype="affine"
        gainprm="1" biasprm="0 -1 -1"/></actuator>
    </mujoco>""")
    mocker.patch.object(backend_module, "compile_world", return_value=spec)
    world = UsdModel.from_layer('#usda 1.0\ndef Xform "world" {}\n')
    with closing(MujocoBackend(world, [])) as backend:
        yield backend


@pytest.mark.parametrize(
    "q, dq, kp, kd, tau",
    [
        (2.0, 0.0, 40.0, 2.0, 0.0),
        (-2.0, 0.0, 40.0, 2.0, 0.0),
        (0.2, 4.0, 20.0, 2.0, 1.0),
        (0.2, 0.0, 0.0, 2.0, 8.0),
        (1.1, 0.0, 40.0, 0.0, 0.0),
    ],
)
def test_bounded_fields_preserve_actuator_force_including_total_force_saturation(
    servo, q, dq, kp, kd, tau
):
    position, velocity, effort = bounded_pd_command(
        np.array([q]),
        np.array([dq]),
        np.array([kp]),
        np.array([kd]),
        np.array([tau]),
        np.array([[-1.0, 1.0]]),
        np.array([[-30.0, 30.0]]),
        np.array([[-35.0, 5.0]]),
    )
    bounded = JointTargets(
        "motor",
        ("joint",),
        position=tuple(position),
        velocity=tuple(velocity),
        effort=tuple(effort),
        kp=(kp,),
        kd=(kd,),
    )
    for measured_q, measured_dq in ((0.0, 0.0), (0.8, 2.0), (-0.7, -3.0)):
        servo.data.qpos[:] = measured_q
        servo.data.qvel[:] = measured_dq
        # Compare with the unconstrained PD equation independently. A live
        # action with an out-of-range position must fail at the backend.
        native_force = np.array([kp * (q - measured_q) + kd * (dq - measured_dq) + tau])
        native_total = np.clip(native_force, -35, 35)
        servo.advance(0, [bounded])
        np.testing.assert_allclose(servo.data.actuator_force, native_force, atol=1e-12, rtol=0)
        np.testing.assert_allclose(servo.data.qfrc_actuator, native_total, atol=1e-12, rtol=0)
        assert np.max(np.abs(servo.data.qfrc_actuator)) <= 35.0
    assert -1 <= position[0] <= 1
    assert -30 <= velocity[0] <= 30
    assert -35 <= effort[0] <= 5
