# G1 SONIC controller

SONIC runs the planner, encoder and decoder at a 50 Hz policy rate. It accepts
standard Twist walking commands, selectable gaits, motion clips and optional
upper-body reference targets. No headset or teleop service is required.

The default gait is `SLOW_WALK`. Velocity commands set direction and speed
within that gait; they never select walking or running automatically. With a
walking gait selected, zero input idles while preserving that selection. Use
`set_locomotion_mode` through the `sonic` coordinator task to change modes; `None` restores
`SLOW_WALK`.

For local simulation on macOS:

```bash
uv sync --package app --extra cpu
uv run --no-sync dimos-sonic-models
uv run --no-sync dimos --transport zenoh --simulation mujoco run unitree-g1-sonic-wbc
```

The simulation blueprint selects ONNX CPU inference on macOS, with one thread
per model. Hardware still requires CUDA and rejects `cpu_simulation=true`.
On other hosts simulation uses CUDA by default; CPU-only simulation can be
selected by setting `cpu_simulation=True` in the `sonic` task's `TaskConfig.params`.
Policy timing and motor watchdogs are unchanged.

Use Spatial Desktop for visualization and operator controls. The coordinator's
RPCs are available in its module panel; no separate Controller app is required.
SONIC blueprints do not launch Rerun, its WebSocket server, or scene overlays.
Robot state, camera, point-cloud and navigation streams remain available on Zenoh.

For a CUDA workstation, install the dependencies and NVIDIA assets:

```bash
uv sync --package app --extra cuda \
  --no-install-package onnxruntime --reinstall-package onnxruntime-gpu
source .venv/bin/activate
dimos-sonic-models
dimos-sonic-models --check
dimos --transport zenoh --simulation mujoco run unitree-g1-sonic-wbc
```

The CPU and GPU ONNX Runtime distributions share the same Python package;
excluding the CPU distribution prevents it overwriting the CUDA provider.
Keep these options when syncing this environment again.

Assets live in the dimOS cache (`~/.cache/dimos/sonic` by default), outside
the Git LFS data directory. `SONIC_MODEL_DIR` overrides this location for
both the installer and blueprint. The installer pins the Hugging Face revision and verifies SHA-256 hashes for
the policy, planner and observation configuration. The 13 example motion clips
come from a pinned NVIDIA deployment revision. `--check` performs no downloads.
SONIC v1.1 is the single supported policy bundle.

MuJoCo starts in the SONIC pose and waits for a complete control command before
advancing physics. Simulation arms automatically. Commands from a second shell:

```bash
dimos --transport zenoh shell
```

```python skip
c = app.ControlCoordinator
c.task_invoke("sonic", "status")
c.task_invoke("sonic", "set_locomotion_mode", {"mode": "SLOW_WALK"})
c.task_invoke("sonic", "list_motion_clips")
c.task_invoke("sonic", "play_motion_clip", {"name": "macarena_001__A545"})
c.task_invoke("sonic", "stop_motion_clip")
c.set_estop(True)
```

E-stop latches damping. Releasing a control, resetting runtime state, or arming
again cannot clear it. Hardware also
checks feedback and command freshness in its independent motor publisher.

For JetPack 5 or 6, use `bin/hardware/g1/setup-sonic`. It detects the release and
installs the matching ONNX Runtime and model assets; `--check` checks system
prerequisites only. JetPack 5 uses its native CUDA 11.4 and cuDNN 8; an existing
CUDA 11.8 installation with its compatibility driver is also supported.
The wheel version `1.18.1.11.8` means ONNX Runtime 1.18.1, CUDA major 11,
cuDNN major 8, not a requirement for CUDA 11.8. JetPack 6 requires CUDA 12.6
and cuDNN 9.
Use the setup script's CUDA-only `LD_LIBRARY_PATH` as printed, without appending
`/usr/lib/aarch64-linux-gnu` or an inherited path: those can override the newer
libc and libstdc++ used by Nix-built lidar and mapping modules.
Hardware starts unarmed with policy outputs in dry-run.

Setup also runs a no-motor inference preflight. Run
`bin/hardware/g1/setup-sonic --verify` to repeat it without reinstalling packages.
Stop the blueprint before running this check. It checks model hashes,
loads the production pipeline on CUDA, and compares 30 planner calls against
an unoptimized CPU reference. Failure exits setup before it reports readiness.
This checks numerical consistency, not physical stability or control deadlines.

The JP5 ORT 1.18.1 planner can return corrupted finite values after its first
call with memory patterns enabled. SONIC disables that optimization for the
planner and TF32 for Jetson inference. Startup checks two planner calls, and
every returned plan is checked for valid frame count, finite values and unit
root quaternions before use. A failed check follows the existing control-fault
path; it is not silently normalized into a motion reference.

On the Jetson, install the clock service once from the checkout:

```bash
sudo bash bin/hardware/g1/install-jetson-clocks
```

This applies NVIDIA's `jetson_clocks` now and at each boot, after
`nvpmodel.service` restores the selected power mode. It locks CPU, GPU and EMC
clocks to the maximum allowed by that mode. It preserves the selected power mode
and fan policy. The service runs as root; dimOS runs as your normal user. It does
not start or restart the robot stack and needs no passwordless sudo rule.

Power mode and clock locking are separate: selecting MAXN alone still permits
dynamic clock scaling. A manual `sudo jetson_clocks` lasts until reboot (or a
clock-setting change).

In the 2026-10-18 Orin NX G1 deployment trial, MAXN was already selected. A
publisher-free inference harness used synthetic standing feedback for 250 steps,
with ZED HD720 at 15 FPS, NEURAL LIGHT depth and dimOS Desktop running; Rerun was
disabled. The same harness before and after locking clocks measured:

| Metric | Dynamic clocks | Locked clocks |
| --- | ---: | ---: |
| Effective rate | 45.58 Hz | 50.00 Hz |
| Mean inference step | 15.54 ms | 8.29 ms |
| p95 inference step | 28.19 ms | 13.75 ms |
| Maximum inference step | 33.93 ms | 18.65 ms |

GPU clocks were mostly 510 MHz before and fixed at 918 MHz afterward; CPU limits
were locked to 1,984 MHz. The policy's 50 Hz target gives each step 20 ms. These
numbers measure the deployed inference workload, not this PR's complete blueprint
or physical motion. The harness sent no motor commands. After locking, the
maximum standing start-to-start interval was still 27.36 ms, and a separate
synthetic turning workload had a 36.31 ms maximum inference step. Clock locking
does not establish walking stability or guarantee every control deadline.

Check the service after a reboot with:

```bash
systemctl status dimos-jetson-clocks.service --no-pager
```

`active (exited)` is expected for this one-shot service. SONIC independently reads
the CPU/GPU frequency limits before hardware startup, arming, reactivation and
switching off dry-run. Unlocked or unreadable limits reject the operation with
the command to fix it; simulation and non-Jetson hosts skip the check. The check
does not run in the policy loop. It verifies configured CPU/GPU locks, not the
power budget, EMC, thermal throttling or inference deadlines. A lower power mode
can still be too slow with locked clocks; choose and validate the mode for the
specific robot. An `active` service alone does not prove clocks were left locked.

After checking startup and feedback, the hardware activation RPCs are:

```python skip
c = app.ControlCoordinator
c.task_invoke("sonic", "set_dry_run", {"enabled": False})
c.task_invoke("sonic", "arm")
```

This package integration still requires physical hardware validation. The
three-second hardware ramp interpolates posture before balance control engages.
In a free-standing MuJoCo test the body fell during that interval. The simulator
blueprint starts in the policy pose and sets the ramp duration to zero.

Squat and kneeling request zero translation. Centered sticks stop crawling
while retaining its posture. Face-down mode 7 is unavailable, matching NVIDIA's
selectable motion menu. Floor transitions remain timed; crawl stability and
the earlier hardware instability remain open validation issues.

## Control path

```text
MovementManager.cmd_vel: Twist
    -> G1SonicCoordinator.twist_command
    -> G1SonicWBCTask.on_twist_command()

G1 connection.joint_state: JointState + .imu: Imu
    -> coordinator ConnectionSource
    -> CoordinatorState
    -> G1SonicWBCTask.compute(state)                 50 Hz
    -> JointCommandOutput(all 29 joints)
    -> coordinator arbitration
       hardware    g1_motor_command      MotorCommandArray -> G1WholeBodyConnection
       simulation  g1_position_command   JointState        -> MujocoG1Connection
```

The coordinator owns the tick, task lifecycle, arbitration and command publication.
`G1SonicWBCTask` owns the measured-pose ramp, policy history and fault latch.
`SonicPipeline` runs the existing planner/encoder/decoder. The G1 hardware
connection publishes feedback at 100 Hz and refreshes DDS through one 500 Hz
writer. Every policy tick sends all 29 positions, velocities, stiffnesses,
damping gains and feedforward torques together. For targets outside joint travel,
the task carries the residual stiffness torque into feedforward within the
declared effort limits. The legacy MuJoCo connection accepts positions and
applies its own configured gains.

SONIC claims **all 29 joints**. Arm and VR inputs supply references to the
policy. `joint_command: In[JointState]` accepts named arm
references on `/g1/arm_reference`. `twist_command` is remapped to `cmd_vel`;
walking requests expire after one second while balancing continues. Measured
`/g1/joints` and `/g1/imu` come directly from the connection, without republishing
them through the policy.

The task card declares commands callable through
`c.task_invoke("sonic", method, kwargs)`. `c.set_estop(True)` stops publication;
the connection's deadman latches damping. A policy fault, stop or preemption
also suppresses publication, including the coordinator's usual fallback holds.
Neither new commands nor an E-stop clear can resume a latched task/connection.


`disarm` returns to measured-pose hold and stops balancing. A zero walking
request keeps balancing. Do not mix direct `set_velocity_command` RPCs with
MovementManager navigation or teleoperation. New requests are needed after
disarm, reset or the activation ramp.

Simulation uses the existing `MujocoSimModule` + `MujocoG1Connection`; this
stack does not depend on the separate Sim2 PRs. Hardware and simulation use the
same coordinator/task contract.

## Focused validation

```bash
uv run pytest packages/dimos-unitree/python/dimos/control/tasks/g1_sonic_wbc_task \
  packages/dimos-unitree/python/dimos/robot/unitree/g1/modules/test_sonic_coordinator.py \
  packages/dimos-unitree/python/dimos/robot/unitree/g1/test_wholebody_connection.py packages/dimos-unitree/python/dimos/control/sonic
```

Unit tests exercise task lifecycle, coordinator routing, faults, stale feedback,
command expiry, inference semantics and blueprint composition. Model inference
and physical hardware are substituted in unit tests; those tests do not establish
physical walking stability or hardware safety.

SONIC's decoder produces PD equilibrium targets that can exceed physical joint travel.
The task bounds those targets to the connection model's joint limits before submission;
the coordinator and connection retain their normal command validation. The simulator’s
position-only path cannot exercise the hardware feedforward term.
