# G1 Hiking in Sim2 and on the measured G1

Select `policy=hiking` on the existing `unitree-g1-sonic-wbc` blueprint.
Hiking owns all 29 body motors. SONIC, HGPT and Holosoma remain separate
policy choices. This implementation uses the released standing and stair-preview
ONNX graphs. It adds no trained residual, motion planner or map input.

**Experimental.** The Sim2 trials below passed. Physical gait, emergency-stop
response on the robot, Jetson timing, calibration and stair transfer are
unverified. Start with feedback-only commissioning. Keep the simulation and
robot on separate transports. Do not run competing motor publishers.

## Install

In a fresh checkout with the usual DiMOS build prerequisites, use Python 3.12.
The existing G1 blueprint imports the other policy adapters, USD hardware
modules, Unitree DDS and WebXR even when only Hiking is selected.

```bash
uv sync --frozen --python 3.12 --no-default-groups --extra g1-holosoma --extra web
source .venv/bin/activate
python -m dimos.control.hiking.models
python -m dimos.control.hiking.models --check
```

The installer fetches six files from the
[pinned deployment mirror](https://github.com/Haydenil/Hiking_deploy/tree/01d22aa1768d9eba199c7c98f2c818e6c5fa24a1/hiking-in-the-wild_Data%26Model/data%26model/checkpoints).
Review the [research project](https://project-instinct.github.io/hiking-in-the-wild/)
and the terms for the weights before use. The repository contains no weights.
Both the installer and the offline runtime check SHA-256 digests. To supply an
existing export, set `DIMOS_HIKING_CHECKPOINTS` to the directory containing
`stand_onboard` and `parkour_onboard_preview_stair`. The default is
`~/.cache/dimos/hiking/checkpoints`. No model download occurs at activation.

## Drive in Sim2

```bash
dimos --simulation mujoco --transport zenoh --viewer none --dtop run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=hiking --choice scene=office_555
```

The other scene is `kitchen_living`. Sim2 starts the free G1 with Dex1 hands
in walk mode with a zero velocity request. Wait for fresh depth, then use
Desktop DRIVE or the WebXR controller. The Hiking web server binds to loopback
by default. A remote headset needs an explicitly reachable, trusted endpoint.
The Hiking camera supplies depth only. There is no head or wrist RGB video in
this configuration. Simulation gripper bindings still reach the Dex1 hands.

- Forward and yaw are bounded to 0.5 m/s and ±0.5 rad/s. Reverse or lateral
  input cancels the command. R3 toggles hold and walk. No arm pose tracking
  or navigation is qualified in this configuration.
- Release, `stop_motion`, or 150 ms without fresh velocity input selects the
  standing actor. Physical motion continues during braking. A camera fault
  during walking requires releasing the drive input before resuming.
- The four face buttons together or the shared Desktop stop latch the stop.
  Restart after a latched fault. The A button controls episode recording.
  Use `--choice recording=off` to omit the recorder.
- Inspect `ControlCoordinator.task_invoke("hiking", "status")` for the
  command, control state, depth age, inference time, PD limits and any rejection.

## Physical G1 commissioning

Use a separate, provisioned G1 environment with the measured G1 body and
RealSense dependencies. The build above was exercised on Linux x86-64.
Check the native camera binary matches this checkout. Rebuild an older
RealSense module for the new depth-unit check from the checkout root.

```bash
(cd dimos/hardware/sensors/camera/realsense/rust && nix build -L -f ../../../../../../native/rust dimos-realsense)
dimos --transport zenoh --viewer none --dtop run unitree-g1-sonic-wbc \
  --choice backend=real --choice policy=hiking --choice commissioning=shadow
```

Shadow is the hardware default. It leaves the vendor controller alone and opens
no body command writer. Both hands are feedback-only on hardware. Check the
body network interface (default `eth0`) and select the intended D435 with
`--realsensecamera.serial-number` when needed. Check optical alignment and a
known range against the actual installation. The native camera checks for
1 mm Z16 units. Mechanical alignment and intrinsic calibration still require
measurement.

1. Check `G1Body.command_stream_status()` for fresh, advancing feedback and
   the expected machine mode. With the robot supported and stationary, use
   `arm` in the Hiking task commands to start the preview. Desktop input
   enable and the task's motor authorization are separate.
2. Confirm `depth_ready`, plausible `depth_age_ms`, no fault and at least 50
   consecutive valid preview samples. Inspect `preview.rejection`,
   `max_target_error_rad` and `max_effort_fraction`. Verify preview deliveries
   advance, invalid deliveries stay at zero and `frames_sent` stays zero.
   Shadow always rejects Activate. It previews standing only.
3. Treat live commissioning as a separate supervised test with independent
   physical support, a clear work area and a tested external stop. The explicit
   `commissioning=operator` choice starts unarmed. Arm runs the same preview.
   Activate checks controller ownership without releasing the vendor controller,
   rechecks eligibility and starts a measured-pose ramp of at least three
   seconds. Use the existing G1 hardware procedure to qualify supported
   standing before any walking. No physical deployment is certified here.

## What runs at each tick

The task consumes encoder feedback, the pelvis IMU, the depth image, operator
velocity and buttons. Waist joint rotations and rates transform pelvis
orientation and angular velocity into the torso frame. The policy never gets
simulator odometry, poses, contacts, stair dimensions or heights. The simulator
uses scene state inside the camera and physics backend, and the test reads the
pelvis separately to score the result.

The D435 path takes 480 × 270 unaligned depth at 60 Hz. Sim2 raycasts the
32 × 18 lower central crop directly at 25 Hz. Both supply optical Z to the
same preprocessing and 50 Hz policy. Arrival and capture age are checked
against a 100 ms limit using the encoder clock. The actor uses eight body
samples and eight depth samples spaced five policy ticks apart. At release it
keeps measured body and command history, discards the walking actor's action
and depth history and immediately requests zero. Clearing all body history
caused a delayed braking fall in development.

The task bounds predicted torque at the sampled state to 75% of the smaller
policy and connection limits. It uses DiMOS's PD conversion to represent a
target within 0.20 rad of the measured position plus bounded feedforward
effort with zero requested velocity. Simply clipping the joint target removed
stance torque and caused a fall. The final hardware guard still checks the
0.45 rad limit against fresh measured joints. Motion between measurement and
actuation can increase actual torque.

## Simulated foot contact

The Hiking configuration selects Sim2’s MuJoCo backend with elliptic friction
cones and `impratio=25`. [MuJoCo describes these settings for contact
slip](https://mujoco.readthedocs.io/en/stable/modeling.html#solver-settings).
The default soft contacts let the soles slide under load. At 20 ms motor delay,
with identical policy inputs at startup, the idle robot turned 18.05° in 20 s
with default contacts and 1.64° with this profile. We did not change surface
friction coefficients, weld feet, feed heading to the actor or change other
policies. This setting applies to every contact in the Hiking scene. It needs
validation against physical floors.

## Reproduce the stair trial

On the simulation workstation, include the default test dependencies and
use the verified models. From the activated checkout, run

```bash
uv sync --frozen --python 3.12 --extra g1-holosoma --extra web
export DIMOS_HIKING_CHECKPOINTS="${DIMOS_HIKING_CHECKPOINTS:-$HOME/.cache/dimos/hiking/checkpoints}"
python -m pytest -m self_hosted -s dimos/robot/unitree/g1/test_hiking_plant.py
```

The test steps the actual coordinator, Sim2 G1 and Dex1 plant, camera and ONNX
controllers with a deterministic clock and local transports. The robot stands
for 1 s, receives 0.45 m/s for 6 s, then zero for 4 s. The first step is 1 m
ahead. Four 12 cm risers have 32 cm treads. The delay holds the prior command
during the first part of each 20 ms period. The test checks balance, progress,
rise, delivery error and settling. All 12 combinations passed in development.

| Motor delay | Flat travel | Flat overshoot | Stair travel | Settled rise | Stair overshoot |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0 ms | 3.137 m | 0.210 m | 3.364 m | 0.477 m | 0.291 m |
| 4 ms | 3.150 m | 0.147 m | 3.369 m | 0.476 m | 0.287 m |
| 8 ms | 3.160 m | 0.268 m | 3.394 m | 0.478 m | 0.253 m |
| 12 ms | 3.188 m | 0.440 m | 3.419 m | 0.477 m | 0.230 m |
| 16 ms | 3.240 m | 0.590 m | 3.457 m | 0.477 m | 0.299 m |
| 20 ms | 3.287 m | 0.381 m | 3.483 m | 0.476 m | 0.312 m |

Travel is forward displacement while commanded. Overshoot is the maximum
additional forward displacement after release. Actual speed exceeded the
command in these runs. Peak measured joint error at arrival was 0.324 rad.

Three additional flat runs waited 20 s before a 2 s forward request and 10 s
of settling. At 0, 8 and 20 ms motor delay, peak idle yaw was 1.71°, 1.68°
and 1.64°. Peak target error at delivery was 0.267 rad across these runs.
All 15 simulations ran on MuJoCo 4.1.0 and ONNX Runtime 1.24.1 on CPU.

These deterministic runs cover one staircase and one approach. They give no
success rate for unfamiliar stairs, descent, slipping, payloads, camera
dropouts, jitter or the real robot. A separate live Office 555 run exercised
the WebXR socket, Zenoh and worker processes on flat ground. While the scene
loads, timeouts and dropped pose samples can appear before the first depth
frames. Wait for steady feedback and fresh depth before driving.
