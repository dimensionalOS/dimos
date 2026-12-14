# SONIC with WebXR

`unitree-g1-sonic-wbc` is the SONIC entry point for hardware and sim2. Quest,
Pico, and other compatible browsers use the same controller input. Body
tracking is optional; a headset without trackers can operate grippers,
walking controls and the recorder in the same session. Spatial Desktop sends
headset and controller poses into SONIC's existing VR three-point interface
(encoder mode 1, added in `0d6b96b7c0` on August 20).

```bash
uv sync --locked --no-default-groups --extra sim --extra control --extra unitree --extra unitree-dds
uv run --no-sync dimos-sonic-models
uv run --no-sync dimos --transport zenoh run unitree-g1-sonic-wbc --choice backend=mujoco
```

Use `--choice backend=real` for the G1. Hardware starts unarmed in dry-run mode;
simulation automatically activates SONIC. CPU inference is enabled for macOS
simulation only. Hardware still requires the validated CUDA runtime described
in [SONIC installation](/dimos/robot/unitree/g1/sonic.md).

The default simulated office uses the [Sim2 runtime](/docs/development/sim2/README.md)
with the G1, both Dex1 grippers, a head camera, two wrist cameras, lidar,
WebXR input and optional recording. The physics worker loads the composed
hardware USD once. A separate camera worker shares one renderer across the
three cameras. The camera, IMU and lidar sample at their own rates.
The simulated lidar feeds the same TF-registered ray-tracing
mapper used by Andrew's G1 navigation work (#5640/#5641), publishing an
accumulated `global_map` in the scene's fixed `office_555` frame even with
navigation disabled. Each module gets its own worker, including with the
optional navigation modules enabled.
`--choice recording=off` omits recording. The optional
`--choice navigation=on` adds navigation to the same stack.
The earlier headset-specific launch names have been removed.

Every policy choice uses the existing `G1MotorCoordinator` and an atomic
`motor_command` containing all 29 position, velocity, effort, stiffness and damping
values. SONIC supplies its existing trained gains; body startup gains and plant
selection remain configured as before. Its status reports `command_interface`
and `gain_owner`. This gives the policies a common output contract; runtime
policy handover still requires lifecycle, state/history and transition validation.
Policy selection is currently a launch-time choice.

## Spatial Desktop

Select the checkout containing this work in Desktop and open Spatial Desktop.
Enter VR or mixed reality from its HTTPS address in the headset, arm controls,
and enable headset input in the Headset panel. Cameras, model files, TF and control streams are
discovered from the running modules. The same app forwards optional body
snapshots when the browser supplies them; no second teleoperation page or
headset-specific stack is needed. The embedded `/teleop` WebXR page remains an
alternative client of the same input module and protocol.

For Pico whole-body operation, pair and calibrate the Motion Trackers in the
headset's Motion Tracker app before entering XR. Spatial Desktop's Headset
panel shows how many valid body-joint poses it receives; a zero count means
the browser has not supplied a usable body snapshot. The task's status checks
the required 24 joints and the chronological window before allowing A+X to
select body tracking.

Pico browser support also depends on enterprise activation. NVIDIA's
[current setup guide](https://nvidia.github.io/IsaacCapture/main/device/body_tracking/index.html)
documents support on Pico 4 Ultra Enterprise and says a consumer Pico 4 Ultra
does not grant WebXR `body-tracking` by default, even with calibrated trackers.
Check the headset's actual capability before treating a connected controller
session as a whole-body session.

NVIDIA's [device requirements](https://nvidia.github.io/IsaacCapture/main/overview/ecosystem.html)
list **PICO Browser 4.0.40 or newer** for Motion Tracker body input. Check the
browser version separately from the headset OS. If Spatial diagnostics include
`body-tracking` in `requestedFeatures` but omit it from `enabledFeatures`, the
session has not granted body tracking; A+X cannot enter full-body control.
Update an older browser, confirm tracker pairing and calibration, then enter a
new XR session. A version update is not verified until the session grants the
feature and sends a complete body window.

To capture a declined feature request, exit XR and use Spatial Desktop's
**Control → Headset → Require body tracking on XR entry**, then press **MIXED**
or **VR**. This requests body tracking as required and retains the exact browser
error in the panel and `teleop.sessionRequest` diagnostics, including whether
failure occurred during the session request or renderer setup. It does not arm
robot input. The default keeps body tracking optional for controller-only use.

| Input | Result |
| --- | --- |
| Left thumbstick click | Enter/leave three-point upper-body tracking from planner mode; no grip hold needed. |
| Triggers while gripping | Close the corresponding Dex1 grippers. |
| Left stick | Forward/back and lateral velocity. |
| Right stick | Turning; heading adjustment during body tracking. |
| Release face buttons, then A+X | Enter/leave body tracking when a complete, fresh body window exists. |
| Tap A / Y | Start or save an episode / discard it. The mode and stop chords suppress recording toggles. Spatial Desktop also exposes these controls. |
| A+B+X+Y | Latched damping stop; restart required. |

Controllers and body tracking are input capabilities of one running task.
Full-body poses use the existing SMPL retargeter and SONIC encoder transition.
SONIC remains the sole writer of all twenty-nine body motor commands. Three-point
tracking feeds the existing head/wrist encoder fields; it does not run arm IK.
Before clicking the left stick, look forward and match the robot's arm pose.
That click calibrates heading and aligns the three targets to measured robot FK,
using NVIDIA's wrist and torso virtual-point offsets. Controller motion then follows
continuously. Three-point controller input keeps the torso target at its entry
pose: turning your head does not turn the robot's torso. Wrist positions are
relative to the headset, so translating all three devices together does not
reach the robot's arms toward a new room location. Head translation is an
approximation for root translation, not a measured pelvis pose; head-only
translation therefore changes the hands' relative position. Heading stays fixed
until recalibration, so turn with the joystick rather than rotating your body
in place. Actual torso/leg tracking requires body input.

NVIDIA's three-point producer extracts wrists and **neck**, relative to the
pelvis, from a body skeleton. A headset and two grips cannot recover those same
body measurements. The controller adapter therefore constrains the torso and
uses the explicit root approximation above. Grip orientations are aligned to
robot wrist frames at calibration; raw WebXR grip quaternions are not SMPL wrist
quaternions. This is continuous policy tracking, without clutched arm IK.

A second click returns to planner control. A+X selects full-body
tracking from either planner or three-point mode when body data is available.
To return from full-body to three-point, press A+X, let the transition finish,
then click the left stick to recalibrate. Losing body tracking
returns to the planner and requires a fresh A+X press before re-entry.

The head and controller poses share one XR capture timestamp. The input adapter
forwards each source sample, and the three-point reference joins complete captures
before updating targets. Independent packet arrival may hold the last complete
frame for at most 150 ms from its earliest receipt; missing or repeated samples
cannot extend that lease. Tracking loss requires a new stick click to resume.

Spatial Desktop requests optional body tracking when entering XR, including when
the blueprint has not loaded yet. If its Control panel reports body tracking is
not enabled in the session, exit XR and enter again after loading the updated app.
The browser must grant the feature and the tracker runtime must provide joints.

A complete body window requires all 24 named joints supported by the retargeter.
Headset brand does not select a different path. Having optional trackers does
not imply the browser exposes that complete window; inspect the task's
`webxr` status for availability, buffered frames and rejection reasons.

## Data and recovery

The recorder writes session databases under `~/.local/state/dimos/recordings/`:
camera images, body measurements and policy targets, head/controller poses and buttons,
gripper commands and motor/finger measurements, TF, and episode status. Status
events define saved/discarded intervals. Samples outside those intervals remain
in the session database. Training dataset conversion is a separate operation.

Controller inputs expire after 150 ms in this composition. Three-point tracking joins
timestamp-identical captures and expires when the oldest receipt in the last
complete capture is older than 150 ms. Repeated cached poses cannot extend the lease. After tracking
loss, release and click the left stick to resume; input recovery alone does
not reactivate tracking. Full-body references retain the existing bounded refill
and one-second tracking timeout. Neither
changes the 100 ms motor-feedback and command safeguards. A SONIC fault remains
latched; restart the simulation instead of masking it with hold commands.

`G1WholeBodyCoordinator.task_invoke("sonic", "status")` reports policy timing,
feedback ages, fault reason and WebXR reference state. Synthetic input and
simulation checks do not establish actual headset or physical robot operation.

The body retargeting and encoder-transition approach preserves Tom's
`cc/feat/pico-teleop-sonic` work (#3721). Jeff's hardware composition supplies the USD
and mount relationships. The simulation owns one `SimModule` and
`MujocoBackend`. Mounted devices read `observations` and send scheduled
`ActionCommand` messages on `actions`. G1 DDS motor ownership and watchdogs remain in the existing
whole-body connection, exposed through the G1 hardware module.

## Known issues in this checkpoint

This integration is not qualified for unattended physical teleoperation.

- Three-point timeout and explicit exit still clear the VR reference immediately.
  A recorded physical session contained a 3.50 rad shoulder target jump between
  commands 19 ms apart at this handoff. The controller-frame correction does not
  fix that discontinuity. A held-reference state and controlled transition remain
  required; the direct VR RPC's separate expiry needs the same treatment.
- A right Dex1 gripper stopped responding after sustained contact torque while
  opening commands continued. Motor protection is suspected, but the vendor DDS
  interface does not expose a fault code. Bounded holding effort and diagnostics
  from the existing serial service remain unfinished.
- Headset capture timestamps were approximately 796 seconds ahead of robot
  reception in that session. Dataset export needs clock normalization before
  those captures can be aligned with camera and motor samples.
- Selecting a locomotion mode does not yet release a playing/held motion clip's
  reference ownership. Stop the clip explicitly before changing source.

The controller adapter's head/room-translation correction passed 148 focused
tests, 28 adapter tests on the G1 runtime, and a short actual-model sim2 check.
These checks do not establish sustained physical reliability or full-body Pico
tracking, which was unavailable in the recorded session.

The same G1 meta blueprint also supports `policy=humanoid_gpt`; see [Humanoid-GPT](/docs/usage/humanoid-gpt.md) for its input contract and controls.
