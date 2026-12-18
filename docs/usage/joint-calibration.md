# Calibrating joint dynamics in Sim2

A fitted device and a controller have separate revisions. The same candidate can run
on the authored plant, a particular measured installation or another compatible unit.
The room and the device USD remain editable. Loading a profile changes only the
compiled simulation. No hardware commands or controller gain changes are involved.

Use the `sim` extra with MuJoCo 4 and its USD reader. The executable example in
[`test_identification.py`](../../dimos/sim2/mujoco/test_identification.py) generates
a physical response in a second simulator, identifies it, reloads it and scores
a new command sequence. No robot, downloads or agent are needed for that test.

## Prepare recordings

Pick a specific question. For example, can one coefficient predict elbow motion
under a different sequence of targets? Keep the actual model, load, pose convention,
controller gains, timing assumptions and measurement units with the experiment.
Use separate capture files for fitting and evaluation. Hash each original capture
once and reuse that digest for every window cut from it.

The recording adapter is responsible for clock alignment, shaft conversions and
the mapping to `JointTargets`. Use the command delivered to the driver, including
feedforward, and record where the timestamp was taken. Keep each command until a
new one arrives. Never interpolate targets or use measured efforts as feedforward.
For independently timed axes, assemble the last known target per axis at each change.
Split at gain changes, discontinuities and missing command intervals. Measurements
may have different timestamps on each joint.

The example below assumes one device named `arm` and an observed revolute joint.
All timestamps are seconds relative to the measured initial state. The first
command is already active. The first scored measurement is strictly after zero.

```python
from hashlib import sha256
from pathlib import Path

import numpy as np

from dimos.control.calibration.dynamics import DynamicsCalibration
from dimos.sim2.mujoco.identification import JointReplay, Parameter, identify, score
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets

def motion(sim, capture, q0, dq0, writes, observation_s, angles):
    sim.reset()
    # Initialize the entire mechanism in this fixture once per motion.
    sim.data.qpos[:] = q0
    sim.data.qvel[:] = dq0
    sim.hold(sim.driven_joint_ids)
    commands = [
        JointTargets("arm", ("elbow",), position=(q,), velocity=(v,),
                     kp=(kp,), kd=(kd,), effort=(ff,))
        for t, q, v, kp, kd, ff in writes
    ]
    return JointReplay.prepare(
        sim,
        capture_sha256=sha256(capture.read_bytes()).hexdigest(),
        command_s=np.array([row[0] for row in writes]),
        commands=commands,
        positions={"arm/elbow": (np.asarray(observation_s), np.asarray(angles))},
    )

# scene and devices are the same composed USD and SimulatedRobot list used for evaluation.
nominal = MujocoBackend(scene, devices)
train = motion(nominal, **training_record)
test = motion(nominal, **validation_record)
result = identify(
    nominal, [train],
    [Parameter(("elbow",), "damping", initial=0.1, lower=0.0, upper=2.0)],
    mount="arm", unit="bench A, arm 7",
)
path = Path("arm-7.json")
result.calibration.save(path)
profile = DynamicsCalibration.load(path)
calibrated = MujocoBackend(scene, devices, calibration={"arm": profile})
print(profile.revision, result.sensitivity, result.singular_values)
print(score(nominal, [test]), score(calibrated, [test]))
predicted = test.predict(calibrated)["arm/elbow"]
```

## Interpretation and reuse

- The solver uses MuJoCo's bounded least squares and native rollout. It fits raw
  position residuals. Every observed sample has the same weight. Use separate
  fits for metres and radians or for groups with very different sampling rates.
  Only model predictions are interpolated to the sensor clock.
- A parameter names one or several device-local joints sharing the same value.
  `armature` is reflected inertia or mass, `damping` is viscous drag and
  `frictionloss` is Coulomb resistance. All values are absolute and in SI units.
  Choose experiment-specific bounds. A flat response, an optimum at a bound or
  large residuals on other motions warrant investigation. Sensitivity and singular
  values describe the local Jacobian in these units. They are not confidence intervals.
- Record the plan, engine version, preprocessing, training and evaluation inputs,
  and error on each joint alongside the profile. The profile hashes the model and
  identifies the fitting captures. `score` reports per-joint RMSE on separate
  captures. `predict` also allows inspection of the training trajectories.
- A prepared motion is specific to one composed scene and timestep. The fitted
  profile can move to another matching device mount. Use `""` only for an
  isolated, unmounted, single-model fixture. A mounted hand gets its own entry,
  e.g. `{"arm": arm_profile, "arm/hand": hand_profile}`.
- For a SimModule with mounted devices, use
  `functools.partial(MujocoBackend, calibration=profiles)` as its backend factory.
  A packing evaluation accepts the same mapping in `PackingConfig.calibration`.
  It stores each profile and revision in the run manifest and saves the compiled
  plant for replay. Omitting the mapping retains the nominal plant.
