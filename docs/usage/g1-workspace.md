# G1 workspace transfer

This is one instrumented task. Pick a small rimmed tote, carry it along
a reviewed aisle and place it on another worktop. The G1 implementation
uses GlobalMocap and the two Dex1-1 grippers. In Spatial Desktop choose
onboard LiDAR and head depth or the fixed RGB-D station. This procedure
has three distinct results.

* The simulator experiment measures delivery, grip and posture under
  controlled perturbations. A separate observer scores physical contacts.
* The interactive blueprint exercises the same provider with wall-clock
  streams and operator input.
* The hardware configuration qualifies observation and command delivery
  for a stationary supported stand. **A passing simulation does not enable
  the transport or qualify the robot to carry anything.**

## Run the experiment

From the repository root with the locked environment and the model files
available, choose a new output directory. The long simulation uses the
standard eval runner, MuJoCo, offscreen rendering and native inference.
It can run without a Desktop session, robot or camera.

```bash
uv sync --locked --extra g1-holosoma --extra scene-video --no-default-groups
source .venv/bin/activate
dimos-holosoma-models --variant global_mocap
dimos-sonic-models --planner-only
python -m dimos.control.holosoma.preflight
python -m dimos.evals.suites.g1_workspace ./workspace-run
```

The two model commands download assets. Add `--check` to verify local copies.
See [Holosoma](/docs/usage/holosoma.md) for the upstream source revision,
checkpoint licensing and grip model. The checked-in USD station contains
only the task geometry, so the complete apartment archive is unnecessary.

Read `index.json` for the individual recording, manifest and metrics paths.
Compare `identified/fit.json` with the initial plant manifest. The blind
check uses separate measurements and a later segment of the body recording.
`identified/delivery.json` carries the resulting camera, load, friction and
delay parameters into the next rollout. To repeat that rollout separately,

```bash
python -m dimos.evals.suites.g1_workspace ./replay-run \
  --delivery ./workspace-run/identified/delivery.json
```

The suite reacquires registration targets in both development workspaces.
It performs an initial transfer, identifies and replays the plant, and
evaluates another layout, changed dynamics, the combination, and a third
reconstructed work area. In that final case the physical geometry is
authored separately from the geometry recovered from the video. A synthetic
survey is a development fixture even if the estimates look very accurate.

A successful action receipt alone is insufficient. Inspect each case's
`issues`, `perception`, `carry_contacts`, `peak_foot_force_n`, `unsupported_s`,
`landing_error_m` and `peak_fixture_force_n`. During the carry, the
grader requires at least 1 N at each of the four pads on every 2 ms
physics step, including the time between the 50 Hz observations.
A failed gate stays in the results.

To check discretization sensitivity, change only `physics_hz` in a copy
of a delivery profile. The default 500 Hz run remains the reference.
The evaluator also accepts 1000 and 2000 Hz. It keeps the policy at 50 Hz,
the camera settings fixed, and `delay_steps` and `hand_delay_steps` in
units of 2 ms. It samples foot and finger contact on every finer step.
For example, the following repeats the same case at 1 ms.

```bash
jq '.physics_hz = 1000' workspace-run/identified/delivery.json > finer.json
python -m dimos.evals.suites.g1_workspace ./finer-run --delivery finer.json
```

Compare duration below the pad threshold as well as the number of weak
samples. Check `physics_hz`, `delay_ms` and `hand_delay_ms` in both manifests.
An integrated run can issue different commands as soon as the measured
state changes. A finer run by itself cannot tell you which model predicts
hardware behavior.

Read the optical errors under `perception` at exposure time and compare
them with `perception.at_control`. The latter samples the positions available
to the task at every command, including ticks without a new frame.
`age_p95_s` and `max_age_s` refer to the original exposure.
`walk_p95_m` compares the controller input with the physical position at
the walking tick. A precise camera can still give a large error here
when the robot is moving. Earlier recordings lack these extra samples.

Read `resting_at_destination` separately. It checks the last second of
physical support, pose and clearance from the robot, even when an earlier
gate failed. The final XY error can be small while the robot still holds
the load. An item can also be resting on the destination after losing pad
pressure during the walk. Neither case counts as a successful trial.

To compare two controllers on identical trials, run the full experiment with
an integer `--validation-seed`. After calibration this writes twelve replay
files under `validation-<seed>/` before evaluating the first of them.
Keep that directory. Use the same files with `--delivery` for the second
controller. A seed alone cannot reproduce a different camera calibration.

The first three trials resample the RGB-D and body sensors at each station.
Three more per station balance 2, 4 and 6 ms body delays and vary the empty
load mass (897–942 g), sliding coefficient (0.870–0.916), depth dropout,
pixel jitter and setup errors. Camera installation, hand delay and marker
calibration stay fixed. These ranges describe this fixture. Use different
measurements to characterize another setup.

### Try another grasp on the same recorded conditions

The evaluation runner and interactive blueprint both select the candidate
through the G1 coordinator. Package a reviewed program in a non-editable
installation at the revision that produced it. The package includes the
weights and the runtime contract. Keep it with the experiment locally.

```bash
uv sync --locked --extra g1-holosoma --extra scene-video --no-default-groups --no-editable
python -m dimos.robot.unitree.g1.tote_artifact program.json candidate.zip \
  --source-revision "$(git rev-parse HEAD)" --lockfile uv.lock
python -m dimos.evals.suites.g1_workspace ./alternative \
  --delivery ./workspace-run/identified/delivery.json \
  --tote-action-bundle "$PWD/candidate.zip"
```

The same flag applies to the complete suite. Each trial manifest contains
the program and SHA-256 digest that the controller loaded. If the bundle
changes during the suite, the run rejects the change. To try that exact
package in Desktop, add `--main-controlcoordinator.tote-action-bundle="$PWD/candidate.zip"`
to the simulation command below. Rebuild the package if its runtime
contract changes.

## Try it in Spatial Desktop

The existing G1 blueprint uses one physics owner and one camera renderer.
The normal native module installation must include `voxel_ray_tracing`
for the map. A source build uses the flake under
`dimos/mapping/ray_tracing/rust`. For an isolated simulator installation
you can also build the same executable from the locked Rust workspace
in the [native installation layout](/docs/usage/native_modules.md).
Run this in the repository root with the model files above installed.

```bash
export DIMOS_NATIVE_DIR="$PWD/.venv/dimos-native"
cargo install --locked --root "$DIMOS_NATIVE_DIR/voxel_ray_tracing" \
  --path dimos/mapping/ray_tracing/rust --bin voxel_ray_tracing
```

Use the complete native module directory on a machine that also runs
the camera drivers. Choose one of the two launch options below.

In Control, arm the inputs. The simulated controller starts automatically.
Wait for the camera to recover the stationary load and show Pick. Select
the offered tote, then Carry and Place. Check the named destination on
each offer. The provider rechecks the measurement at execution time.
W/S and the stick use the learned planner for free driving. The autonomous
crossing uses a retargeted five-point trajectory. A manual drive, gripper
takeover or competing control mode can interrupt a running action.
The shared E-stop latches until the stack is restarted.

### Use onboard localization and depth

For the onboard experiment, install Point-LIO in the same native directory.
Create a survey once, then keep the file fixed across starts and trials. Use a
new filename when repeating the survey.

```bash
cargo install --locked --root "$DIMOS_NATIVE_DIR/pointlio_native" \
  --path dimos/hardware/sensors/lidar/pointlio/rust --bin pointlio_native
python -m dimos.evals.environments.lib.g1_transfer apartment-premap \
  dimos/simulation/scenes/kitchen_living/surveyed_aisle.json "$PWD/aisle.db"
dimos --simulation mujoco --transport zenoh --viewer none run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice localization=premap \
  --choice locomotion=sonic --choice recording=on \
  --premapmodule.map-file="$PWD/aisle.db"
```

The example survey casts simulated Mid-360 scans through an empty version of
the apartment with the tote removed. It shares the reviewed architectural
geometry with Sim2. It contains neither a starting pose nor live robot or
object state. A field recording needs a separate survey of the real space.
Use a navigation `.db` or `.mcap` with its named map cloud registered to
the work surfaces. Giving two frames the name `map` does not register them.

1. Point-LIO integrates the simulated Mid-360 returns and its own IMU in
   `main/lio`. RayTracingVoxelMap supplies the live local cloud to PremapModule.
   The first accepted gravity-consistent match fixes the surveyed map in
   that frame. No new match or manual recentering is allowed during a task.
2. G1Lio composes the inverse map transform, the LiDAR odometry and the
   calibrated kinematic chain through the moving waist. Only new registered
   pelvis measurements reach the controller. Check `main/g1lio.status` for
   the fix, rejection reason and count. A missing map leaves the robot
   waiting. A changed fix requires a fresh run.
3. OnboardWorkspace projects metric head depth into the map at capture time.
   It uses measured waist angles, gyro and the latest LiDAR velocity between
   fixes for at most 65 ms. A later bracketing fix can recover an image if
   gyro samples were lost. Neither path refreshes the controller's odometry
   clock. Check `main/onboardworkspace.status` for gaps and rejection counts.
4. The detector expects one known-size, open rectangular tote on an empty
   reviewed worktop. Each new estimate needs measured rim geometry. It
   checks the worktop plane, estimates grip from both Dex1 shafts and stops
   supplying observations on occlusion. The controller rejects observations
   older than 100 ms. Keep both worktops and the loaded route in view of
   the robot where needed. Multiple indistinguishable totes, heavy clutter
   and arbitrary objects remain outside this experiment.

The simulation uses the normal head camera and both wrist cameras. The
wrist views are for operators and recording. No overhead camera or tags are
present. Sim2 sends the body pose to `comparison_odom` for grading. It
publishes no object pose or contact stream to the controller.

For a separate surveyed layout and test scene, use
`--main-onboardworkspace.table-fixture=/path/to/review.json` and
`--kitchenliving.table-fixture=/path/to/scene.json`. To include identified
load dynamics, export the delivery with the existing command below. Supply
the resulting `--config ./onboard/desktop.json` in place of the map flag.
The controller sees the review. Only Sim2 consumes the test scene and
physical load parameters.

```bash
python -m dimos.evals.environments.lib.g1_transfer desktop \
  delivery.json ./onboard --reference-apartment --premap "$PWD/aisle.db"
```

For short diagnostic recordings, `--main-g1sonicrecorder.record-lidar-inputs=true`
adds raw LiDAR and LiDAR IMU. The independent option
`--main-g1sonicrecorder.record-workspace-images=true` adds metric head depth
to `workspace_depth`. Use the primary `camera_info` and `color_image` streams.
These high-bandwidth options default to off.

### Register a separate walk

For [offline reconstruction from a phone alone](/docs/usage/real2sim.md),
use the survey tools independently. Their occupancy grid covers a
reviewed approach. Onboard G1 localization still requires its own premap.

Use this path when a phone survey provides the task geometry and a walk
provides the localization map. It uses the head RGB-D camera in simulation.
The fixed station below is a separate comparison.

1. Follow the [video survey](/dimos/perception/survey/VIDEO.md).
   Keep the original clip, one measured length for scale, independent
   lengths and unused views for checks. Mark both worktops, the floor,
   the load rim and the landing patch. Measure outside dimensions, lip
   thickness, mass and available space for the jaws separately. Inspect
   the path and preserve obstacles. A single bounding box around a tote
   would fill its opening.
2. Keep the room fixed between passes. Pick at least six distinct static
   features on the walkthrough that also receive LiDAR returns. Spread
   them over both axes. Reserve at least two for checking. Keep the
   load out of the navigation survey if practical. The load is tracked
   afresh at execution.
3. Record the mapping pass with the existing sensor-only blueprint. Use
   the actual sensor and host interface addresses. The process needs the
   installed Mid-360 driver, Point-LIO and voxel mapper. It does not
   provide a locomotion controller. Use a separate approved operator
   workflow for walking. If a driver already owns the sensor, record
   its streams there instead of starting another driver.

```bash
cargo install --locked --root "$DIMOS_NATIVE_DIR/mid360_native" \
  --path dimos/hardware/sensors/lidar/livox/rust --bin mid360_native
dimos --viewer none --record sqlite \
  --record-topics 'lidar_raw,imu_raw,odometry,global_map,tf' \
  run mid360-pointlio-ray-trace \
  --mid360.lidar-ip="${LIDAR_IP:?set the sensor address}" \
  --mid360.host-ip="${HOST_IP:?set the host interface address}" \
  --raytracingvoxelmap.global-emit-every=10
```

Check the first recording before leaving the site. Supply the path to
the closed mapping database in `WALK`. Wait for several global map updates
before finishing. Save the sensor configuration and the robot model
revision with the recording. Optional registered robot videos need the
capture times, intrinsics, distortion, units, named optical frames and
measured transforms too.

```bash
python -m dimos.perception.survey.capture "$WALK" > walk-report.json
python -m dimos.perception.survey.registration "$WALK" \
  review/survey.json review/layout.json landmarks.json registered \
  --stream global_map
python -m dimos.evals.environments.lib.g1_transfer onboard \
  review/layout.json registered dynamics.json trial --boxes boxes.json
dimos --simulation mujoco --transport zenoh --viewer none run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice localization=premap \
  --choice locomotion=sonic --choice recording=on \
  --config "$PWD/trial/desktop.json"
```

The inspector checks for overlapping sensor times, finite odometry,
consistent frames and motion. Inspect capture gaps, path span, map extent
and the delay between the final map and odometry. A short walk can pass
timing checks without mapping either desk. Predeclare the acceptable
gaps for the recording profile. Use `--max-gap-s` to enforce an upper
bound across the raw sensors and odometry. Review the map separately.

* `landmarks.json` follows `dimos.perception.survey.registration.MapReview`.
  Supply the cloud's `frame_id`, `fit` and `check` dictionaries mapping
  survey point names to measured map XYZ in metres. Supply
  `max_pick_distance_m` for distance to a real return and `max_error_m`
  for alignment. Only yaw and translation are fitted. Review
  `registered/alignment.json` for every error. A switched map file or
  changed support layout invalidates registration.
* `dynamics.json` contains measured `mass_kg` and `sliding_coefficient`.
  Preserve uncertainty and counterexamples in separate trial profiles.
  A fitted camera transform alone cannot identify either parameter.
* The optional `boxes.json` is an array of reviewed fixed solids in
  the registered scene frame. Each has `center` and `half` as XYZ metres,
  `yaw` in radians and a supported `kind` such as `wall` or `clutter`.
  A face without enough map support rejects the box. Omitted geometry is
  unknown. Inspect the actual approach before treating it as free space.

The export uses absolute paths. Keep the map and run directory together
and regenerate the export on the target host. For ordinary action
recordings inspect the receipts and stream gaps offline.

```bash
python -m dimos.evals.reports.workspace "$SESSION_DB" > actions.json
```

Use trusted local recordings. Incomplete starts or endings do not get a
rate measurement. Join run, request and provider action IDs to independent
physical evidence. An acknowledgement alone cannot prove transfer.

### Use the fixed station

The original station is still the default for this kitchen policy when
no localization option is selected. It requires the overhead camera and
tags and remains available as a comparison.


```bash
dimos --simulation mujoco --transport zenoh --viewer none run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice localization=workspace \
  --choice locomotion=sonic --choice recording=on
```

To substitute a reviewed layout at the **same simulated camera installation**,
give the same file to the scene and the localizer.

```bash
  --kitchenliving.table-fixture=/absolute/path/layout.json \
  --main-workspacelocalizer.table-fixture=/absolute/path/layout.json
```

These two flags bind the geometry. The eval runner's `--delivery` is the
entry point for testing an identified plant, different camera installation,
noise, delay or an independently authored physical scene. A reconstruction
that puts a marker outside the view needs a different camera installation.

## What the controller sees with the fixed station

| Input | Meaning | Failure handling |
| --- | --- | --- |
| Registered color, depth and intrinsics | Synchronized metre depth or millimetre depth aligned to the color pixels | Reject invalid projection, unmatched times and expired frames |
| Torso marker, pelvis IMU and waist joints | Position from the marker mount and forward kinematics, attitude from the aligned IMU | Check torso orientation, velocity, capture clock and gyro continuity |
| Load markers and depth planes | Current 6-DoF rim pose, speed, support and clearance | Require a fresh compatible track and an observed support |
| Left and right Dex1 states | Jaw opening and calibrated shaft effort in each hand | Refuse progress on stale, asymmetric or missing evidence |

`WorkspaceLocalizer` is a dedicated DimOS module. `WorkspaceVision` uses
the same depth-fiducial detector, support fit and body reconstruction in
evaluation. `odom` represents the pelvis in the surveyed frame, with twist
in the child frame. The tracker converts linear velocity to world axes.
`workspace_estimate` contains the load observation. The task receives
neither world bodies nor a contact stream on this path. Its observation
cannot prove that a finger grips the intended part of a rim. That is why
the independent grader also checks contact at the pads.

`comparison_odom` is for recording. Only the simulator sensors and the
evaluation observer access plant state. The explicit `localization=truth`
apartment comparison is a separate, privileged configuration. A lost
camera never selects it. A calibration tied to another survey is rejected.

## Bind a reconstructed workspace

Follow [measuring a task from video](/dimos/perception/survey/VIDEO.md).
The video needs scale, held-out distances and independently marked views.
The kit's optional walkaround cards use IDs 20 to 34. Use them only
to measure the stationary scene. The fixed camera and the moving bodies
use different cards and a separate recording.
Name the four worktop corners, floor contacts and tote rim as in that guide.
Add `delivery_a`, `delivery_b`, `delivery_c`, `delivery_d` around the
rectangle. Start at low X and low Y, then travel toward increasing X,
then increasing Y. Mark a separate point named `landing`. Inspect the aisle, the whole
sweep and the clear area around the intended touchdown. Use a new survey
when geometry changes.

```python
from pathlib import Path
from dimos.perception.survey.tabletop import fit_table
from dimos.manipulation.grasping.tote import TransferRoles

folder = Path("review")
layout = fit_table(
    folder / "survey.json",
    tote_m=(0.30, 0.20, 0.15),
    clear_interval_m=(-0.10, 0.09),
    clear_depth_m=(-0.045, 0.045),
    review="Checked the isolated tray and the clear strip at the front edge.",
    delivery_name="Dispatch desk",
    crossing_review="Checked all four corners, landing footprint and the clear aisle.",
    roles=TransferRoles(
        item="parts_tray", item_name="Parts tray", source="assembly",
        source_name="Assembly bench", destination="dispatch",
    ),
)
(folder / "layout.json").write_text(layout.model_dump_json(indent=2) + "\n")
```

The clearances in the example are measurements for one scene. Replace
them with the reviewed intervals. X points out of the pickup edge, Y to
the operator's right and Z up. The nominal pickup fixes the origin
convention. Current object pose comes from the live observation. A
surface ID and the task's semantic target survive a change of USD names.

This skill assumes one registered rigid load with straight 15 mm rims,
two level worktops and a clear aisle on the destination side. Enter the
independently measured outside length, width and height in metres. The
video envelope must agree within 15 mm per dimension. The default load
measures 30 × 20 × 15 cm. Changing the dimensions changes the simulated
shell and inertia, both wrist targets, the swept footprint, the support
estimate and the landing checks. Refit the physical marker offsets,
measure the mass and requalify the motion for each load. The simulated
two-card bridge needs at least 28 cm along the rim. Different handles,
flexible rims, obstructed approaches, arbitrary floor pickups and unseen
clutter require independent work. The path validator rejects shifts beyond
45 cm from the qualified stance and steps outside the tested bounds.

## Commission sensors and fit the plant

Hardware commissioning is restricted to GlobalMocap. The Linux arm64
qualification used Python 3.11.14, the matching Cyclone DDS 11.1.0 C library
and a native RealSense executable. Follow [DDS installation](/docs/usage/transports/dds.md)
and install the native modules with the corresponding DimOS revision.
`g1-holosoma` includes the Python runtime, sparse tracker and camera
dependencies. A Python wheel alone does not supply the DDS system library
or the RealSense executable. Verify the pinned device image with the actual
cameras and robot before relying on any timing figure measured in a VM.

```bash
uv sync --locked --extra g1-holosoma --no-default-groups --no-editable --python 3.11.14
source .venv/bin/activate
dimos-holosoma-models --variant global_mocap
python -m dimos.control.holosoma.preflight
```

Run preflight once with network access before moving the machine offline.
It populates the DimOS cache with the pinned G1 URDF meshes and USD,
checks the body and hand joints, exercises the detector, loads the
checkpoint, checks its input layout and gains, and times a stationary series
without opening robot I/O. Repeat it offline to verify the cache.
Report first-tick and warm behavior separately. Zero-padded Global history
can produce a large initial target. A latency check alone cannot authorize
motion.

### Feedback-only acquisition

Use a fixed overhead RGB-D camera with optical intrinsics, synchronized
body feedback and a surveyed view of both worktops. The default `stream`
choice accepts the existing typed streams `workspace_color`,
`workspace_depth` and `workspace_camera_info` under the G1 transport prefix.
Check capture clocks on all publishers. The optional local RealSense uses
1280 × 720 color, color-aligned depth at 30 Hz, millimetre device units
and a compatible projection. The head and workspace cameras need different
serial numbers. Only the body IMU feeds the pelvis input.

For initial registration use shadow with lossless workspace recording.
Substitute the two actual serial numbers. The wrist cameras are separate
USB inputs. Short image captures limit disk and transport load.

```bash
dimos --transport zenoh --viewer none run unitree-g1-sonic-wbc \
  --choice backend=real --choice policy=holosoma_global_mocap \
  --choice commissioning=shadow --choice workspace_camera=realsense \
  --choice recording=on \
  --realsensecamera.serial-number="$HEAD_SERIAL" \
  --overhead-realsensecamera.serial-number="$WORKSPACE_SERIAL" \
  --g1sonicrecorder.record-workspace-images=true
```

Shadow creates no body or hand command publisher. It never requests a
vendor mode release. Without a fitted camera it records the inputs and
reports unregistered. It cannot provide a pelvis fix. Record a short board
view before attaching moving markers, then close the recording. Keep
the camera fixed throughout the subsequent trials.

For the supplied marker kit use the OpenCV 4×4 dictionary with 50 IDs.
Print at actual size. Measure the black outside edges and the marker
centres in metres. The white border is outside the marker size.

| IDs | Nominal black edge | Measurement |
| --- | ---: | --- |
| 0, 1, 2, 3 | 135 mm | Fit from known fixed centres across both surfaces |
| 5, 6 | 135 mm | Independent check centres excluded from the fit |
| 8 | 80 mm | Measured centre offset on a rigid mount relative to the torso |
| 13, 14 | 80 mm | Two centre offsets on the rigid load, with known orientation |

All tag axes must match their declared link or load axes. The simulated
mount dimensions are examples. Measure the actual brackets, marker sizes,
torso orientation and load offsets. Survey the heading offset manually
or fit it from a stationary recording as described below.
Use the same load, pad material and hand calibration throughout.

Use the complete `workspace-run/assembly/board.json` generated by the
experiment as the template for `BoardCapture`. The [assembly marker
file](/dimos/evals/suites/g1_workspace_data/assembly_board.json) contains
only the `markers` field. Enter actual measured values in a new file.
Copy the reviewed layout's `survey_sha256` into `rig.survey_sha256`.
Use `rig.source=measured`
only for a physical acquisition. The synthetic example is rejected on
hardware. Provide independent `bench` and `bench_check` captures, each with
mass readings in kg, sliding normal and tangential force in N, and a
per-hand sweep of known force against signed shaft torque in N·m.
Registration uses the measured camera info and synchronized image pairs.
It rejects reused check markers and a changed lens.

```bash
python -m dimos.evals.environments.lib.g1_transfer capture \
  "$BOARD_RECORDING" board.json review/layout.json registration
```

To measure the IMU heading relative to the survey, mount the torso marker
and leave the registered camera fixed. In shadow, record a second short clip
with the body stationary and the torso marker visible. Retain the lossless
RGB-D images, intrinsics, `imu` and `joint_state`. Add
`--heading "$STATIONARY_RECORDING"` to the capture command. This replaces
the initial `rig.imu_yaw_rad` entry. If the heading changes after a restart,
repeat the stationary clip. Reuse the board fit only if the camera and
worktops have stayed fixed.

```bash
python -m dimos.evals.environments.lib.g1_transfer sensors \
  registration/measurements.json review/layout.json aligned \
  --heading "$STATIONARY_RECORDING"
```

The estimator removes the measured waist rotation, fits a single yaw from
the first half of the matched frames and checks the rest. It requires at
least 20 frames over half a second with at least 80% coverage. Inspect
`heading.json` for motion, attitude error and held-out drift. Use the same
output folder's updated `rig.json` for shadow and its `measurements.json`
for the actuator fit. A changing mount, heading or optical frame requires
another acquisition.

Inspect the held-out residuals in the selected `rig.json`. To verify live
poses in shadow, repeat the same launch with raw image recording off
and the following two flags. Check `WorkspaceLocalizer.status` for current
pelvis and object ages, accepted counts and the last rejection.

```bash
  --workspacelocalizer.table-fixture=/absolute/path/review/layout.json \
  --workspacelocalizer.calibration-file=/absolute/path/registration/rig.json
```

### Supported stand

The physical controller requires current validated HG packets, all 29
joints in hardware order, pelvis-frame IMU, pelvis position and velocity
in the surveyed frame, and the checkpoint's standing alignment. The
software checks orientation and joint modes, state checksums, timestamps,
estimated pose continuity, posture, predicted effort and inference time.
It cannot sense whether the robot is physically supported.

Only a separately launched `commissioning=supported_stand` configuration
can request a stationary output. In Control, Arm enables the operator
inputs. Each step requires a separate operator action.

1. **Start Preview** collects stationary predictions with output disabled.
   The initial zero-padded predictions can be large. The preview needs 50
   consecutive valid samples before allowing motor activation.
2. **Activate Hold** (`activate`) checks ownership with the body connection.
   An active or unknown vendor controller blocks activation. This starts
   motor output. The first target matches measured joints. The target
   then moves to the checkpoint standing pose over the pinned Global
   preset's 1,000 intervals at 50 Hz with its startup gains. The driver
   ramps stiffness independently. The policy keeps running in shadow.
3. **Start Policy** (`engage_policy`) requires 50 more consecutive valid
   predictions **after** alignment, with fresh measured feedback. The
   controller holds the standing pose until this action. DimOS blends the
   two PD commands over at least three seconds, weighting the position
   and velocity targets by their gains to preserve the intended torque.
   This transition is a DimOS adaptation. Only stationary tracking runs.

The support apparatus is part of the experiment. A simulated pelvis
cradle with both feet planted can pass where a vertical tether fails.
Do not treat simulated support as qualification of a physical rig.
Walking, manipulation, hand commands, controller switching and clip
playback remain unavailable in this stage. Disarm or E-stop cancels
pending ownership checks. A latched fault requires a stack restart and
new operator input. The Desktop stop is software. Independent physical
stop equipment and operator supervision remain necessary.

### Identify and replay

A board recording and a shadow preview do not measure the effect of
motor commands. Use a separate approved recording with actual command
receipts and sufficiently excited measured feedback. Keep disjoint fit
and check intervals inside its episode. Add `episode`, `fit_s`,
`validation_s`, `hand_delay_steps` and `hand_delay_source` to the generated
measurements in a new file. [Example input](/dimos/evals/suites/g1_workspace_data/measurements.json)
uses synthetic data. Episode bounds are absolute timestamps in seconds.
Fit and check intervals are seconds relative to the episode start.

```bash
python -m dimos.evals.environments.lib.g1_transfer fit \
  "$BODY_RECORDING" transfer.json review/layout.json identified
python -m dimos.evals.suites.g1_workspace ./identified-replay \
  --delivery identified/delivery.json
```

For each of ten 2 ms offsets, the estimator joins checksummed command records
to the corresponding 29 joint positions, speeds and efforts. It compares
the PD prediction against measured effort, selects the fit minimum and
then evaluates the frozen offset on the check interval. Incomplete command
receipts, timing discontinuities, ambiguous minima or poor held-out
residuals reject the fit. Use 500 Hz feedback. Decimation to 250 Hz can
make adjacent offsets indistinguishable. A separately measured hand delay
uses the same 2 ms units. The body sweep cannot infer it.

### Replay the observed sensor rate and delay

The recorder stamps each incoming message before it queues the write.
On a measured recording, `fit` pairs `odom` and `workspace_estimate` by
their shared exposure time. The later receive time tells us when the
recorder had both. This measures transport to that subscriber, including
the camera pipeline. It cannot measure the remaining controller queue.
The fit window determines the replay. The validation window produces a
separate check in `fit.json`. Both windows need at least 20 matching pairs.

If the body recording lacks a marked load, supply a separate registered
shadow recording with `fit --observations "$SHADOW_RECORDING"`. Use a clip
with the same optical installation and survey. The independent camera
clip supplies the timing fit. The body recording still supplies the
actuator fit and check. An intentional synthetic trial without those
recorded topics retains its scenario's configured timing.

To try a new recording on an already identified plant, run

```bash
python -m dimos.evals.environments.lib.g1_transfer timing \
  "$SHADOW_RECORDING" identified/delivery.json timed
python -m dimos.evals.suites.g1_workspace ./typical --delivery timed/delivery.json
python -m dimos.evals.suites.g1_workspace ./slow --delivery timed/slow.json
```

Inspect `timing.json` for the effective rate, unmatched poses, longest gap,
median, 95th percentile and maximum delay. Replay rounds the accepted pair
rate to whole hertz. The typical profile rounds the median to the nearest
20 ms control tick. The slow profile rounds the 95th percentile up. Both
profiles use a fixed cadence after the initial fix. They approximate a
recording and omit the original timing jitter. Test blackouts separately.
An independent timing fit never repairs an invalid actuator recording.

To include gaps and jitter, use a recording of at least 73 seconds after
the first matching pelvis and load observation.

```bash
python -m dimos.evals.environments.lib.g1_transfer timing \
  "$SHADOW_RECORDING" identified/delivery.json timed-trace --timeline
python -m dimos.evals.suites.g1_workspace ./as-recorded \
  --delivery timed-trace/recorded.json
```

The first pair initializes the tracker. Later camera exposures are rounded
to the nearest 20 ms tick. Each estimate becomes available at or after its
recorded arrival, rounded up to a tick. The two streams can arrive on
different ticks. Missing estimates stay missing. Multiple exposures in a
single capture slot, out-of-order data and delays over a second invalidate
the trace. The replay renders new images using the identified plant and
runs the detector again. Only the timestamps come from the recording.

At the end of the initial two-second settle, the evaluator waits up to one
second for the same Pick offer that Desktop would allow. The target and
revision must stay the same. Read `pickup_wait_s` and `pickup_blocked` for
the wait and its first reason. All physical checks still cover this interval.
An interrupted action ends the attempt.

The simulation applies the load mass with proportional inertia scaling,
the measured sliding coefficient on both sides of the grasp, separate
body and hand delays, the optical registration and per-hand force scales.
Check physical geometry, observation quality and the held-out residuals
after each change. Keep calibration captures separate from evaluation
recordings. These are identified parameters for this load and installation.
They leave unmodelled joint friction, compliance, balance under external
disturbances and the actual hardware contact dynamics to qualify.

## Freeze practice cases and reproduce a score

The onboard simulation above and the calibrated evaluation are separate
observation paths. The G1 workspace evaluation uses the instrumented
station. Do not substitute its scores for the Desktop run.

For a custom evaluation pass `--suite dimos.evals.suites.g1_workspace`,
`--plan /absolute/path/to/plan.json` and `--plan-sha256 <digest>` to
`dimos.evals.autoresearch` in the existing command evaluator. Hash the
exact bytes before the first trial. The JSON object has `dev` and
`heldout` arrays of complete, calibrated `KitchenConfig` profiles.
Supply a separately measured plant layout or an explicit setup error
for each case. Use the existing `g1_kitchen` subject with its
`tote_action_bundle` field. Pair by case and seed. Freeze one candidate
before evaluating the reserve. An exhausted development budget is a
valid reason to leave the reserve unopened.

Export the artifacts after all writers close. Keep the original plan,
wheel, lockfile, models, code revision and candidate alongside the receipt.
The export copies files used by the grader and preserves their digests.
The recorder and model need not run during regrading.

```python
from dimos.evals.autoresearch import archive_evidence, load_cases, regrade, select_case

cases = load_cases("dimos.evals.suites.g1_workspace", plan, plan_sha256)
for result in session.results(candidate):
    case = select_case(cases, result.split, result.index)
    receipt = archive_evidence(result.evidence, export / case.id)
    assert regrade(case, receipt) == result.score
```

The export path must be new. Keep the entire folder when moving it.
Regrade with the same grader revision. A changed grader is a new
comparison. For a four-condition study, store the plan and one row per
case, execution slot and condition using the schemas in
`dimos.evals.reports.reuse`. Run
`python -m dimos.evals.reports.reuse plan.json results/*.json`.
A missing trial keeps the result inconclusive. The report checks pairing
and execution order. The runner must independently enforce isolation,
budget and equivalent starting states.

### Run bounded practice

Use the installed wheel in an isolated simulation environment. Run outside
the checkout so Python loads that distribution. Set `REV` to the exact
commit used to build it, `LOCK` to the matching absolute lockfile path and
`WORK` to an experiment directory. Pin the plan before the first trial.
Keep the controller, scenario and grader fixed during a search.

```bash
dimos autoresearch practice "$WORK/g1" \
  --suite dimos.evals.suites.g1_workspace --plan "$WORK/paired.json" \
  --revision "$REV" --lockfile "$LOCK" --candidates 5 \
  --seconds 1500 --cpu-seconds 2700 --minimum-gain 0.10
dimos autoresearch status "$WORK/g1"
dimos autoresearch results "$WORK/g1" 1
```

Candidate 1 measures the packaged program. The suite reads the closed
development recordings to propose the next program. G1 looks at support,
pad load, impact and touchdown error. It can vary the step period, load
sway, stance or descent. The proposal cannot move the target or change
the scoring tolerance. A perception error or fall ends this search.
The independent simulator measurements used to diagnose a failed carry
stay outside the policy observation.

To exercise the same runner on a fixed arm, use a separate simulator domain
and an arm plan. This fixture exposes the body pose to the arm. It tests
the method for a different robot and does not measure perception quality.
The target positions are in metres in the arm workspace frame.

```bash
cat > "$WORK/arm.json" <<'JSON'
{
  "dev": [{"body":"blue_cube","target":[0.56,0.26,0.135]}],
  "heldout": [
    {"body":"blue_cube","target":[0.58,0.215,0.135]},
    {"body":"orange_cylinder","target":[0.56,0.223,0.15]}
  ]
}
JSON
ZENOH_DOMAIN="arm-study-$$" dimos autoresearch practice "$WORK/arm" \
  --suite dimos.evals.suites.arm_transfer --plan "$WORK/arm.json" \
  --revision "$REV" --lockfile "$LOCK" --candidates 3 \
  --seconds 1200 --cpu-seconds 2000
```

On a blocked descent the arm suite estimates the remaining vertical
travel from measured tool poses and revises the placement stroke. It
retains the pickup and checks release, withdrawal and a verified stop.
The tiny example above exercises the protocol. It cannot establish a
reliable population gain.

Only a full development pass by a new program freezes a pair. The runner
then evaluates the unchanged program and the frozen revision on the same
reserved cases. It records paired outcomes, a conservative 95% interval
for the gain, cost and a decision in `comparison.json`. A success on every
reserved case can still be inconclusive. Only an accepted comparison
qualifies for skill export. No decision activates a controller.

Repeat the exact command to resume a study. The runner verifies existing
scores against hashed artifacts before starting another attempt. A failed
process leaves an unresolved attempt. Check the evaluator has stopped and
the simulator has reset before recording recovery with
`dimos autoresearch recover SESSION CANDIDATE ATTEMPT_DIRECTORY --evidence TEXT`.
Recovery records that check and the next invocation uses a new trial
directory. If the suite, dependencies, plan or budget changes, start a
new study. The local runner assumes trusted suite code and artifacts.
