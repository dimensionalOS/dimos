# Holosoma tracker integration

Holosoma runs in the existing G1 coordinator on Apple Silicon. The existing
meta-blueprint has three simulation choices:
`holosoma_local`, `holosoma_global_mocap` and `holosoma_global_superodom`. These
are simulation configurations. Global supports native sparse wrist/torso targets
and an optional SONIC motion planner. Local uses the shared planner with continuous
waist and arm constraints. Both keep the same coordinator, grippers, recording
bindings and shared stop.

For **pick, carry and place using camera feedback**, start with the
[surveyed workspace experiment](/docs/usage/g1-workspace.md). The kitchen
GlobalMocap configuration defaults to this path. It uses a fixed RGB-D view
and a reviewed small tote. The same blueprint has a Linux hardware branch
for feedback-only commissioning and an explicitly gated supported stand.
Physical deployment and headset acceptance remain pending.

For the G1 simulation, use the repository lockfile. The meta-blueprint imports
the Dex1 hardware driver while resolving the available choices. This requires
the Unitree DDS package even when the selected hands run in MuJoCo.
Install the checkpoints explicitly.

```bash
uv sync --frozen --extra holosoma --extra sim --extra cpu --extra agents --extra unitree-dds
dimos-holosoma-models
dimos-holosoma-models --check
dimos-sonic-models --planner-only
dimos-sonic-models --planner-only --check
```

`--variant local`, `--variant global_mocap` and `--variant global_superodom`
select individual downloads. Startup never downloads weights. The manifest
pins the corrected upstream release hashes at
`caf7fe462e21672b9ef68ed53682c7ec291a2236`; upstream replaced these assets after
the original release tag. The checkpoint license is not specified by upstream,
so these weights are downloaded from upstream and are not redistributed here.

The package dependency temporarily pins the
[upstream packaging fix](https://github.com/amazon-far/holosoma/pull/347) and the
[native Global sparse-input extension](https://github.com/amazon-far/holosoma/pull/348).
The packaging fix makes `evdev` Linux-only, uses pinned native dependencies for wheel builds
and prevents recursive copies from the build machine's system library tree.
It does not replace the inference implementation. Remove the fork dependency
when an upstream release includes these fixes. A Linux arm64 install has
been exercised in a VM. The target robot still needs qualification.

`dimos.control.holosoma.policy.Tracker` uses the upstream in-process `Policy`
API. It has no robot transport or control thread. The existing dedicated coordinator owns
serialization, feedback age, motor output and operator lifecycle. The
native library owns observations, history, episode alignment, action scaling
and trained gains. References use the G1 hardware joint order, radians, world
pelvis position in metres and WXYZ quaternions. Angular velocity is body-local;
root linear velocity is world-relative.

All three models run at 50 Hz with reference offsets `[0, 2, 4, 6, 8]`. Local
repeats the first observation into its history; Global zero-pads history.
Streaming references preserve history and alignment; an independent episode
requires `reset()`. Control time must advance monotonically within an episode.
Global aligns the reference's first pelvis pose onto the robot's pose once per
episode. A world/object target must use that fixed alignment; resetting on each
target would align the target back onto the robot and erase the intended motion.
Global Mocap rejects missing world pelvis pose/velocity. SuperOdom exposes the
native pose-validity mask and zeroes unavailable root terms; its behavior during
physical localization loss is not yet qualified. AVP head pose is not a pelvis
measurement.

Deterministic tests use small actors with released metadata contracts and an
independent numerical observation oracle. They check joint order, rotations,
trained history initialization, gains/scaling, clipping, reset, invalid inputs
and the root-pose validity contract. Separate local measurements compared the
three released models against direct ONNX inference over 32 frames each:
maximum target difference was below `1.2e-7` rad with both runtimes at 1.30.0,
and `2.2e-6` rad against the existing Python runtime 1.24.1. These are inference tests,
not physics, headset, task-success or real-time acceptance.

The Local checkpoint names `g1-29dof-model15` as its trained plant. The two
Global checkpoint contracts omit the robot preset, so their plant must be
established from the training/deployment sources before control qualification.
Their wrist gains also differ: Global Mocap uses about 16.78 Nm/rad for wrist
pitch/yaw versus Local's 8.61; SuperOdom uses 8.6 with higher damping. The
adapter preserves each checkpoint's values rather than substituting the shared
Model 15 configuration.
The library adapter also accepts explicit Global sparse references. The running
Global task connects these to the same controller poses, buttons and drive stream
used by the other policies. No separate actuator owner or IK solver is introduced.

## Local controller behavior

In simulation, the existing `holosoma_local` and `humanoid_gpt` choices enable
learned dense reference generation. Activate normally, then press L3 with fresh
head/controller poses to calibrate. Stick or Desktop driving retains the wrist
targets. Releasing drive requests an idle motion; it does not freeze mid-stride
or switch to a different walking policy. Input loss retains wrist goals while
stopping locomotion; L3 explicitly recalibrates to resume. Hold also requests an
idle motion. The existing common emergency stop remains separate.

The pinned SONIC planner supplies root/leg motion, while continuous waist/arm
constraints follow calibrated pelvis-relative wrists with a soft learned torso
prior. Head rotation is not a torso measurement. Each tracker retains its own
history, gains and inference contract. Local has no world-pose feedback; its
planner coordinates must not be interpreted as measured localization. Status
`reference_generation` identifies this source and shows planner age, horizon and
reference-solver residuals; those residuals are not physical tracking errors.

The planner runs asynchronously. It refreshes steady straight driving every
0.4 seconds and steady turns every 0.3 seconds. A direction change during
a transition uses the latest input once the eight-frame blend has finished.
Feeding a partially blended turn back into SONIC can cause cumulative ankle
roll drift. Release and input expiry request idle immediately, including
during a blend. Current and future wrist solves have separate continuity
state. The coordinator keeps its dedicated worker and 50 Hz motor tick.
Hardware and the narrow preloaded policy-switching configuration retain
their earlier paths.

Run the installed synthetic-input physics comparison through normal evals:

```bash
dimos evals run dimos.evals.suites.g1_operator --agent dimos.evals.agents.g1_operator --set policy=holosoma_local --tags holosoma_local
dimos evals run dimos.evals.suites.g1_operator --agent dimos.evals.agents.g1_operator --set policy=humanoid_gpt --tags humanoid_gpt
```

Each covers walking, turning and head rotation, three initial perturbations,
physical wrist tracking, input expiry/recovery, Hold and estop. The eval uses the
released models and normal coordinator with serialized synthetic WebXR input and
isolated apartment/Dex physics. It is not browser/AVP, camera-performance or
loaded-carry acceptance. The full operator and tote workflow remains pending.

## Trying the SONIC planner with Global

The [surveyed workspace](/docs/usage/g1-workspace.md) uses SONIC for manual
driving. The autonomous loaded crossing supplies a finite five-point reference
to GlobalMocap. The checkpoint tracks it at 50 Hz.

### Privileged apartment comparison

This comparison explicitly selects simulator-truth localization. The Global
tracker runs the motor policy and keeps its native gains and history. Only the
pinned SONIC motion planner runs from the NVIDIA bundle. For the interactive
kitchen, seal the small tote program from the same revision as the installed
wheel. The default candidate is `small_tote_counter_15_steps`. Its approach
to the counter is calibrated for this apartment. Packages made with an older
geometry or contact contract are rejected. Regenerate the bundle when updating.

```bash
WORK=$(mktemp -d)
python -m dimos.robot.unitree.g1.tote_artifact \
  dimos/robot/unitree/g1/assets/small_tote.json "$WORK/operator.zip" \
  --source-revision "$(git rev-parse HEAD)" --lockfile uv.lock
dimos --transport zenoh --viewer none run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice scene=kitchen_living \
  --choice policy=holosoma_global_mocap --choice localization=truth \
  --choice locomotion=sonic --choice recording=off \
  --kitchenliving.main-spawn=tin_approach \
  '--kitchenliving.tote-scale=[0.75,0.6666666666666666,0.75]' \
  --main-controlcoordinator.tote-action-bundle="$WORK/operator.zip"
```

Open Control in Spatial Desktop and arm the inputs. The simulation activates
the tracker during startup. The robot faces a table at this spawn, so back up
with S before turning. W/S drive, A/D turn, Q/E sidestep. Release requests a
learned idle transition. Allow space for the last step. Input expiry still
applies at 150 ms. To compare the original generator, select
`--choice locomotion=procedural` (the default) with the same inputs.
The choice is available to both Global variants with truth feedback, including
Point-LIO validation where odometry still comes from simulation.

Free driving seeds a 50 Hz dense reference in the current odometry frame.
Each rolling window includes the pelvis path, heading, joints and velocities.
The planner retains its own history between windows. L3 adds the same continuous
wrist targets as Local.

To try carrying, pick the offered tin with X and wait for lift to complete.
Back away, turn and sidestep. For totes, start at `tote_approach` or
`sage_approach`. The current support, clear edges and graspable rim determine
where to stand. **Line up** is a separate action. With a tote focused, press X
to line up when offered, wait for the stance check, then press X again to pick.

After the lift, choose **Put back** or move to another surface. Manual steering
retires the saved route and binds **Place here** to the current spot. After
release, line up again to pick the same tote on the new support. The recorded
**Carry to counter** action is available only at its measured departure. It
runs a fixed whole-body reference with two extra arrival steps. The operator
chooses it separately from Pick. The SONIC planner handles manual steering.

The simulation knows the dimensions and identity of four rimmed totes,
the clear table and counter areas, body poses and solved contact forces.
A tote on the floor, another object or an inaccessible part of a top can
still appear in the scene. The controller checks reach, orientation, support
and nearby clutter again before moving. These checks require simulation truth.
For the evaluation protocol see [repeated kitchen actions](/docs/usage/g1-tracker-evaluation.md#walking-and-repeated-kitchen-actions).

During manual carry, Global tracks the torso, both wrists and both ankles.
At the kitchen's loaded speed (0.13–0.14 m/s), the planner can slide both
feet together. To elicit stepping, only the planner receives
three times the linear speed. The load follows the original limited velocity
and turn rate. The reference shortens the planned strides, uses relative ankle
height to shift weight and eases foot landings on the flat kitchen floor.
This retargeting is specific to the G1 simulation. Expect some foot slip.

On returning to manual walking after a reach or a lost grasp, the legs
can step immediately. The first 0.42 s ease the arm commands from the last
wrist tracking output, including any effort at a joint bound. The arm
reference starts at the measured angles, holds for 0.55 s for clearance
and blends into the moving gait over 2.15 s. Task status reports
`arm_return_remaining_s`. This applies only to the transition into free
walking. A verified carry keeps the grasp and L3 takes direct wrist control.

Contact timestamps are converted from the host clock to the control clock
using a paired reading under the task lock. A queued frame retains its
capture age. A stale or inconsistent observation can still interrupt a
transfer. Check `action_context().current.detail` for the reason and
`possession` for the recorded grip and surface support.

Programmed aisle visits and finite approach, pick and place references
retain their existing generators. Task status shows `manual_locomotion`
even in hold. During a learned walk, `reference_generation` reports the planner frame
and latency, and `reference_anchor` can be compared with the measured pelvis.

Before deriving velocities, solving wrist targets or reusing a predicted pose,
the stream bounds generated joint positions to the G1 model range. A prediction
outside the range by more than one 50 Hz frame of travel at the joint's velocity
limit is rejected. The stream reports `bounded_plans` and `last_projection`
(joint, frame, predicted angle and limit). This includes predicted frames that
a later replan may replace. These fields describe references. Measured feedback
checks, motor limits and the emergency stop remain independent.

Compare the same steering input and motor delays using the existing kitchen suite.

```bash
dimos evals run dimos.evals.suites.g1_kitchen --agent dimos.evals.agents.g1_kitchen --tags reverse --set locomotion=sonic
dimos evals run dimos.evals.suites.g1_kitchen --agent dimos.evals.agents.g1_kitchen --tags reverse --set locomotion=procedural
```

The evaluator waits between virtual ticks for each asynchronous prediction.
Live control never waits on the planner. Treat this as a simulation comparison.
The initial learned reverse trials stayed upright but missed the existing
clearance, slip and travel criteria. The suite keeps its original
thresholds.

## Global controller behavior with procedural locomotion

Activate the task through the ordinary controls before commanding motion. L3
calibrates three-point tracking from the current robot FK and fresh head/controller
poses. Look forward during calibration. Wrists then follow the existing continuous
three-point adapter without a grip clutch. The torso target is **prescribed from
robot FK at calibration**, not measured from the headset; head look does not command
torso rotation. Common room translation of head and controllers cancels in the
adapter. Controller orientation calibration retains the existing conventions.

Left-stick or Desktop translation and right-stick turning move a world-aligned
reference anchor while preserving local wrist targets and native policy history.
Default tested limits are 0.2 m/s forward/lateral and 0.25 rad/s yaw, configurable
on `HolosomaConfig`. The anchor follows exact constant body-velocity integration
and predicts the same command across the model's five lookahead slots. Releasing
drive, or its 150 ms expiry, stops anchor progression without changing wrist targets.
R3 selects walking with the last wrist targets; selecting hold freezes the targets.

Status exposes `world_reference` for walking, three-point tracking, finite world
trajectories and their sparse holds. It contains the currently executed wrist/torso
targets, world frame, WXYZ orientations and measured tracking errors. These are
the current targets, not a future trajectory endpoint or a success declaration.
Reading status never advances the reference or publishes a motor command. Dense
clips and dense holds have no sparse `world_reference`.

A task planner can use `refine_wrist_poses` to propose bounded corrections from
measured wrist positions and orientations to fixed physical goals. It retains
accumulated compensation, preserves the prescribed torso, and applies rotation
errors in the declared world frame. Position and orientation bounds are
cumulative relative to the physical goals; exceeding either rejects the proposal.
Apply accepted proposals smoothly through `move_to_world_targets`. The caller
must require fresh settled feedback, enforce contacts, iteration limits and a
fixed deadline, and score arrival against the original physical goals. The
helper itself does not schedule commands or establish path clearance.

Missing poses or controller buttons for 150 ms pauses three-point tracking and
freezes the last world targets. Fresh input alone cannot resume it. L3 explicitly
recalibrates at the current robot pose; the status exposes the pause, input ages and
recovery reason. This reference hold still uses policy output to balance; it is not
an emergency stop. All four face buttons latch the existing emergency stop. Grip
plus trigger operates each gripper; A starts/saves a recording. A+X reports that
five-point body control is not qualified. Two-point mode is not exposed.

Serialized WebXR/coordinator regressions cover motor response, gains, head-motion
effects, simultaneous driving, expiry, explicit recovery and emergency stop. Both
released Global models also completed the same bounded input sequence in apartment
physics. These checks do not prove physical AVP acquisition, Desktop command leases,
payload carrying or general tracking stability. Live network-input diagnostics keep
all three cameras enabled; the full comparison and operator acceptance remain open.

For native sparse inference, pass `SparseReference` to `Tracker.set_reference`
and `KeypointPoses` to `Tracker.step`. Targets have shape `(5, 6, 3)` for positions
and `(5, 6, 4)` for WXYZ orientations. Actual robot keypoints have shape `(6, 3)`
and `(6, 4)`. Both use the same world frame, with body order pelvis, torso,
right ankle, left ankle, left wrist, right wrist. `KeypointKinematics` composes
the existing G1 encoder FK with the same root pose used by inference; it does
not solve IK. Its body poses are checked against the compiled Dex plant.

The native engine constructs each visible target relative to the corresponding
current robot body, not the pelvis. Three-point means torso and wrists;
five-point also includes ankles. A headset is not measured torso tracking.
The host must explicitly provide and label any prescribed or estimated torso
target. Sparse world targets bypass dense reference reanchoring, so their
world displacement is preserved. History continues across streaming windows.

The released Global graphs contain sparse branches, despite their contract
stamping the three inputs as zero/constant blocks and their evaluation CLI
exposing only dense tracking. The native extension recognizes the exact released
layout; it preserves dense zeros and selector `[1, 0]`, and writes trained
visibility masks and selector `[1, 1]` only for requested sparse modes. It
rejects invalid modes, dimensions, non-finite poses and non-unit quaternions.
Local's reserved blocks have no observed effect in graph probes, and Local
rejects sparse inputs.

Released-model sparse parity over 32 frames per Global/mode combination gave
maximum observation error `6e-8` and target error below `1.5e-6` rad. In a bounded
three-point reference experiment, both Global variants completed a 5 cm wrist
reach, 0.4 m commanded translation, 0.5 rad commanded turn and drive release
on both upstream and dimOS Model15 plants. All four cases stayed above 0.75 m
pelvis height and below 8.4 rad/s peak joint speed. These are synthetic reference
diagnostics with no payload, not Desktop/AVP, tote or real-time acceptance.
Two-point references crossed the 0.45 m height cutoff early in a separate
recorded-motion test on both Global variants; two-point operator control is
not qualified. Three-/five-point operation on that single motion does not
establish general stability.


Run a qualification configuration through the same blueprint:

```bash
dimos --transport zenoh run unitree-g1-sonic-wbc --choice backend=mujoco \
  --choice scene=kitchen_living --choice policy=holosoma_local
```

Select `holosoma_global_mocap` or `holosoma_global_superodom` for the Global
controller path. These choices do not change the headset or recording interfaces.

The Holosoma choices select `plant=model15` on the existing G1 body module.
This explicit overlay changes motor armatures, joint friction and torque limits;
standard SONIC/HGPT choices retain their existing plant. The parameters are
pinned in `dimos/robot/unitree/g1/assets/model15.json`. Body inertias, Dex1 mounts,
cameras and collision geometry are preserved. Compiled checks cover the Newton
USD attribute precedence and actual joint-clamped torque. Full upstream plant
parity is **not** claimed: upstream's eight coupled ankle-limit tendons are absent
from the current USD model, and contact/attachment differences still need evaluation.

The task uses each checkpoint's own gains in motor commands. Learned position
setpoints outside a declared joint range are represented by a bounded setpoint
and equivalent feed-forward effort: `tau += kp * (q_raw - q_bounded)`. If that
field overflows, the adapter uses the remaining velocity-target range to carry
the excess through `kd * dq_target`. It preserves
`kp*q_target + kd*dq_target + tau`, so the PD torque law is unchanged at every
measured position and velocity. Gains and physical limits are unchanged.
Effort and velocity bounds come from the same connection contract that validates
outgoing commands; a command that cannot fit at the clipped position latches a
fault before publication. Status reports adjusted joints, maximum added effort
and velocity-target change under `pd_reparameterization`.
Startup ramps and dry-run holds retain their existing behavior. Coordinator
regressions cover all three Holosoma variants, published history and rejection.
Simulator actuator tests cover force equivalence and total force saturation;
this does not establish hardware or headset acceptance.

The surveyed GlobalMocap task gets pelvis odometry from `WorkspaceLocalizer`.
The original simulator comparison below uses `localization=truth`. Both
rotate the child-frame linear velocity into the configured world frame.
The pelvis IMU supplies body angular velocity. The controller checks frame
names and capture stamps. Expired root feedback latches a stop.
Root and encoder publications are sampled independently. A live Mocap
comparison measured a 10 ms median and 22 ms maximum difference between
the latest received root and encoder capture stamps at motor-message receipt.
This is an external measurement, not an exact trace of the task's input snapshot.
Capture alignment and its effect on moving FK remain pending qualification; receipt
freshness alone does not establish synchronized state.

`motion_directory` configures the NPZ catalog exposed by `list_motion_clips` and
`play_motion_clip`. Listing has no control side effects. Playing requires active
live control and an initial joint pose within `clip_entry_tolerance` (default
0.15 rad); it does not jump from an arbitrary pose into a clip. `stop_motion`
freezes the last reference without resetting alignment or history. New clips
start new aligned episodes, not world-space continuation targets. The evaluator
must establish compatible initial state for dense-reference comparisons.

`continue_motion_clip` starts a listed segment from a completed dense hold while
preserving policy history, elapsed time and world alignment. It requires the
same initial joint/anchor pose (within 1e-5 radians/metres), zero initial joint
velocity (within 1e-5 rad/s). The measured joint-entry tolerance applies to new
episodes; continuation preserves the reference already being tracked, including
any existing steady tracking error.
Rejection leaves the current reference running. This validates reference
continuity only; the caller must separately establish physical arrival and
contact conditions before requesting the next stage.

See [G1 tracker fidelity evaluations](/docs/usage/g1-tracker-evaluation.md) for the normal eval
CLI, matched-policy cases, controlled root-delay experiment and recorded artifacts.

The estimated-root adapter is `dimos.robot.unitree.g1.lio.G1Lio`. It consumes
Point-LIO odometry and capture-stamped waist positions/velocities, interpolates
only between samples at most 20 ms apart, and removes the moving torso-to-IMU
mount using the existing Pinocchio FK. It is an odometry conversion module;
it owns no actuators or policy state. Its `status` RPC explains missing or
rejected data. It publishes a distinct pelvis-odometry stream without changing
the existing TF tree. This validation option is separate from the
camera-based workspace localization used for the transfer.

Point-LIO's pose and deskewed cloud describe the **lidar's IMU origin**, not the
optical scan origin. Its internal linear velocity is world-expressed; the native
dimOS message boundary rotates it into the reported child frame, as required by
`nav_msgs/Odometry`. `simulated_lidar_imu_mount()` derives the torso-to-IMU
extrinsic from the same robot and MID-360 USD definitions as the plant. Real
hardware must supply its calibrated mount explicitly. Rotated-pose regressions
and three nonzero compiled Dex/waist/base motion cases check pose and velocity
conversion to 2e-6 tolerance.

The default adapter preserves Point-LIO's local origin. The existing simulation
meta-blueprint offers `--choice localization=pointlio_validation` to run it
alongside the active truth-driven policy. The native estimator uses distinct
`main/lio` and `main/lio_imu` TF frames and cannot replace the physical IMU's
parent. It consumes the lidar's IMU, not the pelvis control IMU.

This qualification choice explicitly selects `alignment_source=simulator_truth_once`:
it interpolates the truth pelvis pose at the first estimated capture time, with
at most a 30 ms reference bracket, then freezes that local-to-world transform.
The output `main/estimated_odom` is in `main/odom` (the robot's spawn frame).
The initial alignment timestamp, transform and source are visible in `G1Lio.status`.
Subsequent truth updates cannot correct drift, estimator resets or jumps. No
ground-height estimate or automatic relocalization recovery is implied. The
normal native Point-LIO package must be installed before selecting this choice.

Both Global variants also offer `--choice localization=pointlio` for estimated
control qualification. It selects the same localizer and once-only alignment,
and connects `main/estimated_odom` to the existing coordinator. This is a
simulation qualification configuration; it is not an independently initialized
world-localization source or a hardware deployment option. Truth remains the
default. The recorder retains both truth and estimated odometry for comparison.

Global sends no preparation or policy commands until the first valid root is
available. In sim2 the first motor command releases the floating base: sending
the nominal joint pose while waiting for localization does not provide active
balance. A startup experiment with that ordering fell before localization was
ready, so it was rejected. Keep this initialization gate; qualifying the
estimator during the ensuing stance change remains necessary.

For estimated control, validity includes capture age relative to the encoder
clock as well as receiver age. A freshly delivered old packet cannot renew the
capture deadline. Backward/future stamps, corrupt poses and discontinuities
reject the input before replacing the accepted sample. Orientation changes are
corroborated with integrated capture-stamped pelvis gyro, not a constant
endpoint angular velocity. Small continuous drift can pass these checks; they
do not establish absolute world accuracy. No covariance is invented.

Point-LIO publishes once per scan. Holding that orientation between scans mixes
old orientation with fresh proprioception. Estimated control integrates the
pelvis gyro from the accepted root capture to the newest captured gyro, without
using the IMU's world quaternion or extrapolating beyond measured samples. The
original root capture still governs expiry. Position and world linear velocity
remain those of the accepted scan; their delay is still part of qualification.
Status exposes the source, alignment, original capture/receipt age, orientation
capture time and discontinuity residual. Truth control is unchanged.

Localization faults latch the whole-body task fault, suppress motor output, and cannot resume on new data
or Arm/Activate. Restart and reinitialize explicitly; automatic relocalization
and SuperOdom's optional local fallback have not been qualified. Deterministic
rejection tests are separate from physical recovery acceptance. Closed-loop
estimated tracking, drift/dropout/relocalization and latency qualification remain
open until the recorded interaction trials satisfy their predefined gates.

The Point-LIO simulation choices assemble 20 scans per second at the same total
Livox point rate; the truth-only choice retains 10 Hz. The estimator's scan rate
matches the sensor. This leaves more delivery/processing margin within the
unchanged root deadline. Scan/map voxel leaves are 0.1/0.2 m for indoor root
qualification, rather than the mapper defaults of 0.2/0.5 m. Accuracy and latency
must be measured together; finer geometry alone does not establish a usable
control source.

A bounded Apple Silicon check of the 20 Hz configuration completed three
fresh-start Global Mocap interaction trials with the same Livox seed: maximum
estimated position error 2.66 cm, orientation error 0.006 rad, velocity error
0.128 m/s, peak joint speed 7.50 rad/s, and every camera above 9.95 Hz. The
serialized inputs covered reach, grippers, simultaneous walking/turning and
hand targets, pose expiry, explicit L3 recovery and recording. These were
synthetic network inputs, not Desktop or physical-headset acceptance, and the
native estimator used a temporary locked Cargo release build. Normal native
packaging remains unqualified. SuperOdom did not pass the same position gates;
its startup recording showed a roughly 15 cm transient before the interaction
interval. Initialization, drift, relocalization and task/payload qualification
remain open; the three Mocap trials do not establish those properties.

## Controlled root-error comparison

`dimos.evals.suites.g1_tracker_root_errors` isolates checkpoint sensitivity from
Point-LIO and the live coordinator's rejection guards. It uses the same pinned
large-box motion and apartment/Dex plant as the dense comparison. The first
100 frames are identical within each seed/policy/input comparison. At frame 100
the cases introduce a 50 mm position bias, a 50 mm drift over 1 s with consistent
velocity error, a 0.1 rad heading bias, a 300 mm/0.1 rad world-frame reset, or a 1 s
dropout. Three seeds and the existing dense-fidelity thresholds are predefined.

```bash
dimos evals run dimos.evals.suites.g1_tracker_root_errors --agent dimos.evals.agents.g1_tracker --set policy=holosoma_global_superodom --set reference_mode=three_point --set joint_target_limits=preserve_pd
```

Run the same suite with `reference_mode=dense` to distinguish dense and sparse
responses. For `policy=holosoma_global_mocap`, add `--tags root_with_pose`:
that checkpoint has no trained pose-validity input and rejects dropout cases.
The normal report groups each error condition separately, including failures;
its manifests retain model/plant/motion hashes and the exact perturbation.
Mem2 traces include the reported root pose/velocity, validity, capture-frame
indices, actual physics state, targets, gains and errors. Metrics also separate
baseline, perturbed and restored phases and record rejected effort commands.

Dropout disables the native root-position/velocity channels, keeps current
orientation, and uses the last available position for sparse FK. That position
is an explicitly labelled belief, not hidden simulator-truth translation.
Upstream's pose-validity flag does **not** disable sparse wrist/torso residuals;
the native contract regression checks that those residuals persist across
root loss and restoration. Thus support for the flag alone does not establish
safe sparse fallback or world-target accuracy. The live task continues to
reject localization expiry and discontinuity; these experiments do not enable
automatic fallback or relocalization recovery.

Passing the existing 0.25 m root/0.15 m wrist average fidelity gates is not tote
placement accuracy. This suite does not establish absolute localization,
camera/worker latency, payload/contact safety, Desktop or physical AVP behavior.

December 12 measured checkpoint: all 36 SuperOdom cases completed, with identical
100-frame state/command prefixes within each seed and input mode. Both modes
pass baseline, 50 mm bias/drift and 0.1 rad heading bias in 3/3 trials. Both fail the
relocalization accuracy gates in 3/3. Dense input completes dropout/recovery in
3/3; sparse input rejects PD encoding at frames 117/117/118. The recorded latter
two cases require 37.68/39.11 Nm of converted ankle feed-forward effort, outside
the declared 35 Nm field limit. These are command-encoding values, not measured
actuator torque or an observed fall.

Mocap dense baseline rejects waist-pitch encoding at frame 58, before root-error
onset; the cohort was stopped. A separate sparse baseline rejects at frame 248.
Mocap root-error qualification is therefore incomplete. This historical cohort
used only position and feed-forward fields for redistribution. The adapter now
also uses the declared velocity-target field, with unit, coordinator publication
and simulator actuator-force regressions. Dynamics reruns are required before
any stability or fallback claim. The machine-readable
[checkpoint results and model hashes](/docs/benchmarks/g1-root-errors-20261212.json)
preserve the failed cases under the earlier encoder.

The [bounded-field follow-up](/docs/benchmarks/g1-pd-fields-20261212.json)
records six passing Mocap baselines (dense and three-point, three seeds each).
Dense seed 0 has exactly equal recorded positions, velocities and raw policy
targets to the native unbounded-command evaluation for all 325 frames. All
nine bounded-command trials respect position, velocity and effort field limits;
the largest PD intercept difference is below `6e-14` Nm. This validates command
representation, not physical teleoperation, contact or payload safety.

The three sparse SuperOdom dropout trials still fail: one reaches the minimum
height cutoff, while two finish but exceed tracking-error gates. Native and
bounded seed 0 both reach the cutoff at frame 256. Their states agree to numerical
precision through the dropout interval; later contact trajectories diverge.
Root feedback restoration and sparse fallback remain unqualified and fallback
is disabled in the live task. No limits or fidelity gates were relaxed.

Repeated compiled apartment snapshots had exhausted disk space. Eight preliminary
trials wrote empty MJB files despite completing physics; those artifacts remain
labelled incomplete and were superseded by reruns with valid snapshots. Evaluation
now checks the serialized model size before running and shares identical immutable
snapshots by SHA256, preserving each trial's ordinary loadable `plant.mjb` path.
