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

"""Excite each actuator of a two-link arm, then predict a coupled motion."""

from hashlib import sha256

import mujoco
import numpy as np

from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.sim2.state import model_revision
from dimos.sysid.calibration import Property
from dimos.sysid.excitation import Excitation, Tone
from dimos.sysid.identification import Fit, Parameter, identify, score
from dimos.sysid.mujoco import Motion

_ARM = """
<mujoco>
  <option timestep="0.002"/>
  <default>
    <joint damping="0.15" armature="0.01" frictionloss="0.1"/>
    <position kp="30" kv="1"/>
  </default>
  <worldbody>
    <body>
      <joint name="shoulder"/>
      <inertial pos=".12 0 0" mass="1" diaginertia=".002 .01 .01"/>
      <body pos=".24 0 0">
        <joint name="elbow"/>
        <inertial pos=".1 0 0" mass=".5" diaginertia=".001 .003 .003"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position joint="shoulder"/>
    <position joint="elbow"/>
  </actuator>
</mujoco>
"""
TRUTH: dict[Property, tuple[float, float]] = {
    "damping": (0.32, 0.09),
    "armature": (0.023, 0.006),
    "frictionloss": (0.18, 0.07),
}


def _record(path: JointTrajectory) -> Motion:
    """Step the hidden plant with held commands and record the joint encoders."""
    reference = mujoco.MjModel.from_xml_string(_ARM)
    state = mujoco.MjData(reference)
    for field, values in TRUTH.items():
        getattr(reference, f"dof_{field}")[:] = values
    mujoco.mj_setConst(reference, state)

    dt = reference.opt.timestep
    ticks = np.rint([point.time_from_start / dt for point in path.points]).astype(np.int64)
    targets = np.array([point.positions for point in path.points])
    controls = np.repeat(targets[:-1], np.diff(ticks), axis=0)
    angles = np.empty_like(controls)
    for i, command in enumerate(controls):
        state.ctrl[:] = command
        mujoco.mj_step(reference, state)
        angles[i] = state.qpos

    times = ticks[1:] * dt
    nominal = mujoco.MjModel.from_xml_string(_ARM)
    return Motion(
        nominal,
        mujoco.MjData(nominal),
        controls,
        {name: (times, angles[ticks[1:] - 1, i]) for i, name in enumerate(path.joint_names)},
        capture_sha256=sha256(controls.tobytes() + angles.tobytes()).hexdigest(),
        model_revision=model_revision(_ARM),
    )


def experiment() -> tuple[Fit, Motion]:
    plan = Excitation({"shoulder": 0.0, "elbow": 0.0}, period_ns=10_000_000, intervals=250)
    tones = [Tone(0.19, 0.7), Tone(0.07, 2.4)]
    sweeps = plan.independent({name: tones for name in plan.hold})
    training = [_record(path) for path in sweeps.values()]
    validation = _record(
        plan.trajectory({"shoulder": [Tone(0.15, 1.1)], "elbow": [Tone(-0.2, 1.6)]})
    )
    model = training[0].model
    parameters = [
        Parameter((name,), field, float(getattr(model, f"dof_{field}")[i]), 0, np.inf)
        for field in TRUTH
        for i, name in enumerate(plan.hold)
    ]
    return identify(training, parameters, unit="two-link arm"), validation


def main() -> None:
    fit, test = experiment()
    for entry in fit.calibration.values:
        print(f"{entry.target} {entry.property} = {entry.value:.6f}")
    print("Held-out RMSE in radians", score([test], fit.calibration))


if __name__ == "__main__":
    main()
