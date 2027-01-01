# dimos-simulation

The simulators of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating
system for generalist robotics. A MuJoCo world that a robot walks or drives in, simulated
lidars (Livox Mid-360, RoboSense Airy) and depth cameras, procedural scenes built from a
seed, a simulated arm that takes the commands of a real one, and the connections to Habitat
and DimSim.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core[usd]`, `dimos-contracts`, `dimos-control`, `dimos-hardware` and `dimos-mapping`.
The simulated Go2, G1 and M20 are in the packages of those robots.

- `dimos-simulation[onnx]` adds ONNX Runtime, which the learned gaits of the Go2 run on.
  Install `onnxruntime-gpu` in its place for an NVIDIA GPU.
- `dimos-simulation[sim2]` adds MuJoCo's native USD reader on Python 3.11–3.13
  (macOS and Linux x86_64). In a checkout, run
  `uv sync --package dimos-simulation --extra sim2 --python 3.12`.
  The `SimModule` in `dimos.sim2.module` runs the physics backend and publishes a
  timestamped world state. The DimSim backend uses Deno and Rapier.

  `SimModule` runs the clock and schedules actions. The engines under
  `dimos.sim2.physics.backend` implement `PhysicsBackend` in `physics/interface.py`.
  MuJoCo can also run without a module or a wall clock. Pass a composed
  `UsdModel` to `MujocoBackend(scene)`, call `advance(steps, actions)`, then
  `frame()` to sample it. Both paths use the same solver step.

  A streaming MuJoCo subclass can retain the base spec in `_compile_model`
  and swap static geometry in `_integrate`. Transfer state and rebind mounted
  sensors before stepping. The scene revision identifies the composed USD.
  Include external dataset versions and the world origin in that layer if
  they change the scene. A change to the resident window alone keeps its ID.
- The wheel includes small USD scenes and a toy robot. Other models download on first use.
- `HabitatConnection` runs Habitat in a Python of its own, which is built once with Nix. A
  wheel holds no simulator.
- DimSim, the simulator in the browser, runs only from a checkout of the repository.

See the [documentation](https://docs.dimensional.org/) to get started.

## System identification

`dimos.sysid` estimates physical parameters from measured motions. Run a synthetic
tote slide from a checkout with `uv run --package dimos-simulation --python 3.12 python -m dimos.sysid.examples.slide`.
It fits one tote/table pair from three slides, then predicts a slide in the
opposite direction. The known coefficient is 0.27.

For a recorded robot motion, reset an offline `MujocoBackend`, initialize its
position and velocity from the first measurement, and pass the commands the
device accepted. Split the recording at discontinuities or gain or mode changes.
Keep the command in force at the start. Only predictions are interpolated.

```python
from dimos.sysid.identification import Parameter, identify, score
from dimos.sysid.mujoco import Motion

# Repeat per motion for the fit and validation recordings.
motion = Motion.from_sim2(
    plant,
    mount="arm",
    capture_sha256=digest,  # SHA-256 of the source capture
    command_ns=offsets,  # int64 nanoseconds relative to the measured start
    commands=targets,  # JointTargets in device order
    positions={"arm/elbow": (seconds, angles)},  # seconds > 0, radians
)
fit = identify([motion], [Parameter(("elbow",), "damping", 0.1, 0, 2)], unit=serial)
print(fit.rank, fit.sensitivity, fit.active_bounds)
print(score(held_out), score(held_out, fit.calibration))
fit.calibration.save(path)
```

- Use a separate capture for validation. `score` compares capture hashes. The
  caller owns window selection and independence. Residuals have equal weight
  per sample, so use comparable units. Inspect each channel even when pooled
  error falls. Weak sensitivity, rank loss and bounds can indicate that the
  experiment cannot separate the proposed effects.
- A device profile uses local joint or body names and the source device revision.
  Reuse it with `MujocoBackend(scene, devices, calibration={"arm": Calibration.load(path)})`
  using `Calibration` from `dimos.sysid.calibration`. For a whole scene use the
  empty key and compiled names. Pass `partial(MujocoBackend, calibration={"": profile})`
  as the backend factory for `SimModule`. Record the profile revision and the
  backend's `applied` values alongside the USD revision. The wire model revision
  still identifies the USD.
- Use `Motion` directly for a MuJoCo plant with per-tick controls, or pass
  `simulate=` for a feedback controller. The adapter supplies the source revision
  and the capture digest. A different engine implements `Replay.residuals`.
  Joint properties are armature, damping and frictionloss. Body mass scales
  inertia at fixed shape. `sliding_friction` edits a collider's material and
  follows the solver's mixing rule. `pair_friction` edits only an explicitly
  named contact pair. A measured slide alone cannot separate two materials.

### Planning excitation

Use one command channel at a time for identification. Record all encoder
channels, including joints whose targets stay fixed. Mechanical coupling
can move those joints. Reserve a different simultaneous motion for validation.

```python
from dimos.sysid.excitation import Excitation, Tone, VelocitySweep

plan = Excitation({"shoulder": 0.0, "elbow": 0.15}, period_ns=10_000_000, intervals=400)
trials = plan.independent({name: [Tone(0.16, 0.55), Tone(0.055, 3.8)] for name in plan.hold})
validation = plan.trajectory({
    "shoulder": [VelocitySweep(0.12, ramp_s=0.25)],
    "elbow": [Tone(0.135, 0.4, sweep_hz_s=0.95)],
})
```

Each trial is a position-only `JointTrajectory` in the order of `hold`, with
both endpoints at the holding targets. Use radians or metres in the device's
command coordinates. A tone's amplitude is in those units and a velocity
sweep's speed is in units per second. The device integration chooses feasible
motions, executes them through its normal controller and records the commands
and times it accepted. The planner only generates targets.

Run `uv run --package dimos-simulation --python 3.12 python -m dimos.sysid.examples.arm`
to fit damping, armature and friction loss on two simulated joints and score
a separate coordinated motion.

### Replaying an arm on a moving base

Use the measured motion of the mounting frame as a replay input. Keep the
arm's joint motion as the prediction. For example, construct the motion of
a torso from an IMU and the measured waist kinematics.

```python
from dimos.sysid.frames import FrameMotion
from dimos.sysid.mujoco import MeasuredFrame

sensor = FrameMotion.from_imu(times_s, world_from_imu, specific_force, gyro, gravity)
torso = sensor.at_frame(offset, imu_from_torso, relative_velocity, relative_omega)
simulator = MeasuredFrame("torso", torso)
```

Use SciPy rotations and SI vectors. Supply measured gyro and specific force
in IMU axes and gravity in world axes. The offset starts at the IMU origin.
Express both the offset and relative velocities in IMU axes. Rates are
differentiated at the recorded timestamps, so use synchronized measurements
and account for sensor noise. With direct measurements of the mount, construct
`FrameMotion` from its orientation and world vectors instead.

Pass `simulate=simulator` to `Motion` or `Motion.from_sim2`. The MuJoCo replay
uses an isolated model with a fixed root named `torso`. It applies equivalent
loads to that subtree at each step. Use `torso.orientation_only()` to isolate
gravity. The replay does not predict locomotion or reconstruct contacts with
objects outside the model. The split stepping path supports single-stage
integrators. Euler and implicitfast are tested against a moving free root.
