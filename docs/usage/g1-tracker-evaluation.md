# G1 tracker fidelity evaluations

These are deterministic, offline cases in the current `EvalCase` / `Environment`
/ `EvalSubject` framework. They compose the existing G1 meta-blueprint's apartment,
Dex hands and camera masses, then use sim2's MuJoCo backend without starting module
workers or connecting to a robot. Cameras are not rendered in this suite. Live
Desktop/AVP controls and camera performance require separate acceptance.
The [kitchen cases](#walking-and-repeated-kitchen-actions) check the physical
interaction under a prescribed motor delay.

The G1 blueprint imports the Unitree DDS driver when loading its choices,
including the simulation choices. Install the dependencies from the lockfile
and download the models explicitly.

```bash
uv sync --frozen --extra holosoma --extra sim --extra cpu --extra agents --extra unitree-dds
dimos-holosoma-models
dimos-humanoid-gpt-models
dimos-sonic-models
python -m dimos.evals.environments.g1_tracking
```

The reference installer pins an upstream Git revision and SHA256. Evaluation
uses the installed weights and motions. The `kitchen_living` scene reads
`3de0e5e83260bcdfa75431b7493e6e5b/kitchen_living_usd/apartment.usda` from the DimOS data directory. For an
installed package, `DIMOS_DATA_DIR` can point at the read-only directory of
unpacked assets, including the G1 model and apartment. The scene composes
a new world for the trial.

Run the identical three-seed suite for each desired policy:

```bash
dimos evals run dimos.evals.suites.g1_tracker_dense \
  --agent dimos.evals.agents.g1_tracker --set policy=holosoma_local
```

Other values are `sonic`, `humanoid_gpt`, `holosoma_global_mocap` and
`holosoma_global_superodom`. All use the **same Model15/Dex plant**, physics timestep,
325-frame/50 Hz motion and initial-state perturbations. SONIC/HGPT's ordinary live
choices still use their original plant. This comparison therefore measures a
specific shared plant/reference contract; it does not rank general stability or
replace each policy's deployment qualification.
Both Global configurations receive simulator-truth root state. Selecting the
SuperOdom checkpoint does not run an estimated localization source in this suite.
The public upstream motion is not asserted to be held out from policy training.

For a controlled dense-versus-sparse comparison of either Holosoma Global model,
repeat this same suite with `--set reference_mode=three_point`. The subject reduces
the pinned robot motion to wrist/torso targets with the native visibility mask
and lookahead. Measured keypoints use encoder FK and the same sampled root pose
as inference, including root-delay cases. Dense remains the default; SONIC, HGPT
and Local reject this comparison mode before physics starts. This does not add a
teleoperation mode to those policies or treat the recorded torso as headset data.

The original coarse gates remain unchanged, including joint error to the full
motion. Inspect all metrics: three targets do not uniquely specify every joint.
Reports group dense and three-point trials separately, so a change of input
information cannot silently alter a policy's aggregate score. This experiment
isolates sparse tracking on the same recorded motion; it does not prove that
hand-authored world trajectories are feasible or qualify a tote grasp.

A custom `EvalCase` can use `TrackingEnvironment(motion=..., motion_sha256=...,
frames=...)` for a declared recording. Supply `motion_provenance` with the source,
construction and grading protocol; use `spawn_xy` and `heading_rad` for explicit
world placement. The NPZ must contain 50 Hz data, 29 distinct G1 joint names,
`joint_pos` with root pose plus 29 joints, matching named `body_pos_w` and
`body_quat_w` arrays, and finite unit WXYZ quaternions. Each policy must have its
required reference bodies available. No joint fitting or reference generation
is performed by this loader. Frames cannot exceed the recording length.

Every episode copies the exact checksummed motion into its artifact directory.
Optional `gripper_opening` holds a declared constant opening through physical
Dex gains; leaving it unset preserves the original plant's initial fingers.
Contact forces are recorded beside tracking errors. These fixtures do not test
gripper buttons or grasping. A measured motion can be replayed as a fidelity
reference without asserting that it reaches the original intended task targets.
Without an explicit endpoint contract, `grade_dense` uses the coarse imitation
gates below. For task-related replay, configure `TrackingEnvironment(arrival=...)`
with a `TrackingArrival`: named G1 bodies, immutable world-frame positions and
WXYZ orientations, `start_frame`, `reference_finished_frame`, and `ArrivalLimits`.
These goals are in the simulation world after the motion's declared placement;
they are not automatically moved with `spawn_xy` or `heading_rad`. Preserve the
intended physical goals when correcting a reference.

The subject measures actual body poses and velocities every tick through the
existing `ArrivalObserver`/`ArrivalGate`. It requires reference completion and
continuous settling within the declared position, angle and speed tolerances.
The complete deadline must fit in the episode. Timeout ends the trial before
another motor write; the failed sample and reason remain in mem2 and metrics.
`grade_dense` then requires both fidelity and physical arrival, and checks the
manifest so missing arrival results cannot silently pass. This opt-in contract
does not score a grasp, load, or placement, and it does not change policy inputs.

The packaged approach/lift replay exercises this contract:

```bash
dimos evals run dimos.evals.suites.g1_tote_motion \
  --agent dimos.evals.agents.g1_tracker --set policy=holosoma_global_mocap \
  --set joint_target_limits=preserve_pd --set arm_contact_limit_n=1.0
```

Use the other policy choices above for matched dense input, or add
`--set reference_mode=three_point` for either Global checkpoint. The checksummed
`g1_tote_walk_lift` data archive contains the 926-frame motion and preregistered
protocol. It joins a measured preparation/walk to a constrained whole-body hand
lift without resetting at the join. Seeds 0/1/2 share the 15 mm, 0.1 rad,
0.03 m/s, 0.1 rad/s and 0.2 s dwell requirements for both wrists and torso.
The lift has four seconds of motion and a six-second total deadline. It ends
before reaching the handles or closing the grippers. Its reference reaches a
right-shoulder joint limit; geometric feasibility does not establish tracking
suitability. This is a diagnostic motion developed with Holosoma, not an
independent held-out benchmark or a qualified manipulation command.

Each policy retains its own trained gains/history. HGPT consumes matched dense
poses without its clip low-pass filter; SONIC uses joint-based encoder mode 0;
Holosoma uses its dense reference interface. Reference headings and XY origins are
aligned once at the start. Pelvis-origin world velocity and pelvis-frame gyro are
sampled from MuJoCo `XBODY`; `BODY` would instead use the offset inertial frame.
For coordinator-based evaluations, use `State.odometry(...)` to encode this state:
the native tracker takes **world** linear velocity, but the coordinator's Odometry
input carries **child-frame** twist. The coordinator rotates that linear velocity
once before inference. Sending native world velocity directly as the message's
twist rotates it a second time and invalidates a yawed-motion comparison.

Seeds 0, 1 and 2 add 0.003 rad standard-deviation joint-position noise at reset.
Before scoring, `DENSE_LIMITS` declares: pelvis height at least 0.45 m, peak joint
speed at most 35 rad/s, joint RMSE at most 0.35 rad, root position RMSE at most
0.25 m and world wrist position RMSE at most 0.15 m. Every gate and all 325 frames
must pass. These are coarse imitation gates, not tote-placement tolerances.
Orientation errors and pelvis-relative wrist errors are also reported, without
retroactively adding pass thresholds. A local policy can follow joints well while
drifting in world space; inspect both measurements.

The root-delay experiment holds encoder and gyro observations current while
delaying root pose/velocity by zero or one policy frame (20 ms), for the same three
seeds. It accepts only the Global subjects:

```bash
dimos evals run dimos.evals.suites.g1_tracker_root_delay \
  --agent dimos.evals.agents.g1_tracker --set policy=holosoma_global_superodom
```

It is a controlled sensitivity experiment, not a reconstruction of a historical
dropout, estimated localization, or permission to add a delay to live control.

The normal runner writes results/ATIF trajectories under the DimOS state directory.
Trajectory request/response paths point to the manifest and metrics. The adjacent
`plant.mjb` and mem2 `recording.db` contain the exact compiled plant and per-frame
state, reference, command/gains and inference timings. Full qpos/qvel, measured
keypoints and orientations allow replay; the manifest records models, motion,
plant/scene hashes, package versions, native install revision, seed and thresholds.
Simulation capture time is not wall time; these inference timings exclude cameras
and do not establish live throughput.

For a free-space reference experiment, set `arm_contact_limit_n=1.0` on
`TrackerSubject` to end the trial before the next motor write when measured arm
contact exceeds 1 N. The triggering state/contact remains in the recording and
the cutoff is recorded in the manifest and metrics. The default is `None` because
general motion clips can contain intentional contacts; this opt-in cutoff does
not replace task-specific arrival, grasp or placement scoring.

For a stowed-hand walking approach, `g1_plant.swept_arm_clearance` checks the
entire proposed rigid translation against the composed plant's collision
geometry. Robot ownership follows the pelvis body tree, including attached
cameras whose names have no robot prefix. Collision masks, explicit pairs and
body exclusions come from the plant. Subtracting half the actual sample spacing
from minimum separation gives a conservative bound between samples; two clear
endpoints do not establish a clear path. Callers must declare the required
clearance reserve. This check does not validate gait, balance, self-collision or
tracking error, and does not replace physical contact/arrival gates.

Run this geometry check outside the control tick. When accepting an asynchronous
result, subtract `g1_plant.sweep_drift_bound` for robot/environment motion and any
change in the planned translation, and recheck current physical arrival. A
reference-only pass cannot establish clearance of the measured robot posture.

`joint_target_limits=plant` clamps requested joint positions to the composed
plant's ranges before motor writes, including handover commands. The default
`native` preserves the tracker fidelity benchmark's unmodified PD targets.
Recordings retain both raw and applied targets, clipped joint indices, and the
chosen limit mode. Qualify task references under the intended actuator path;
native-target results do not establish behavior under the live coordinator clamp.

The explicit experimental mode `joint_target_limits=preserve_pd` instead carries
the removed spring contribution in feed-forward effort:
`tau_new = tau_old + kp * (q_old - q_bounded)`. It preserves requested torque at
every measured position while keeping the position field bounded. The trial
rejects the command if the equivalent feed-forward term exceeds the plant's
declared joint effort range. Physical joint travel and actuator force limits
remain enabled. This evaluation option does not change the live task's encoder;
coordinator, hardware and transition qualification are separate requirements.

Summarize normal run directories without rerunning physics or rescoring failures:

```bash
python -m dimos.evals.reports.g1_tracking /path/to/run-one /path/to/run-two \
  --output /path/to/comparison
```

The output contains the trial-level JSON, a Markdown table, an SVG figure and
`conditions.json`. Trials with different reference/model/plant hashes, placement,
gripper fixture, frame count, timing or declared protocol remain separate;
matching seeds can aggregate. Condition IDs include model/history, so different
policies need not have identical IDs even under matched reference and physics.
Missing provenance remains explicitly unavailable; the report does not certify
that arbitrary input runs form a controlled comparison.
Render a case's saved full state without rerunning inference:

```bash
python -m dimos.evals.reports.g1_tracking_video /path/to/case/trajectory.json \
  --output /path/to/review.mp4
```

Pink markers show requested wrist positions. This review uses MuJoCo's classic
renderer with display lighting; some materials differ from the live Filament cameras.
Report baseline and root-delay runs separately to keep the conditions clear.
Keep failed trials and infrastructure errors. Three nearby initial states on one
motion are a narrow comparison, not a population reliability estimate.

## Native policy transfer screening

`TrackerSubject(policy=..., handover_to=..., handover_frame=150)` can transfer
one recorded reference between two preloaded policies in the isolated physics
environment. Both models load before physics starts. The incoming policy begins
at the original motion frame, including SONIC's streamed clip index; its native
alignment and initialization semantics are retained. Exactly one complete motor
command is applied per physics interval. No targets or gains are blended.

Use `grade_handover` on the `EvalCase`, and provide at least 50 frames after the
transfer. In addition to the ordinary dense fidelity gates and at most 1 N of arm
contact, the initial stationary-transfer screening limits are: target jump at
most 0.2 rad; requested PD torque jump at most 25% of each joint's smaller absolute
effort bound; entry joint speed at most 2 rad/s; root speed at most 0.1 m/s; and
root angular speed at most 0.3 rad/s. These are screening thresholds, not certified
hardware safety limits. The trace compares outgoing and incoming commands at the
same measured q/dq, including stiffness, damping and feedforward. Requested and
force-limited torque estimates precede actuator dynamics; they are not measured
impact forces. The outgoing policy's same-tick continuation is recorded for
comparison but never applied.

`handover_history=cold` uses the destination's normal reset behavior.
`handover_history=executed` is currently defined only for an HGPT destination:
it constructs the model's complete observation history from preceding measured
states and actually issued motor targets, converted to HGPT action units. It does
not substitute a shadow policy's unexecuted commands or duplicate the current
observation. `Tracker.prime_history` validates/copies this history and appends the
fresh transfer observation on the next step. Other destinations reject this
history mode before physics starts. The reference/plant/model hashes, history
protocol and destination are preserved in manifests and report grouping.

These cases assess native inference transfers on a common plant. They do not
implement live coordinator switching, preserve an operator lease by themselves,
or establish camera, Desktop, headset, contact-state or emergency-stop acceptance.
Those requirements remain separate before exposing runtime policy choices.

The existing G1 coordinator now retains up to 64 paired controller observations
and complete motor publications. `control_history_status` exposes the count,
observation/publication timing and last continuity break through the ordinary
module RPC viewer. SONIC, HGPT and Holosoma supply the exact feedback snapshot
used for their command computation; a newer message arriving during inference
cannot rewrite that snapshot. Only successful complete PD publications enter
the history. Failed/suppressed publication, stop, owner change, nonmonotonic
timestamps and gaps break continuity; stale windows cannot initialize a candidate.
Observation time means the coordinator tick, not hardware capture time, and
publication does not prove motor receipt. Root translation and contacts are
absent from this history and must be qualified separately.

HGPT's internal `prepare_stationary_handover` consumes a fresh 17-frame window
to build its 16 preceding observations with correctly paired prior commands.
It requires an initialized, unarmed, dry-run candidate and an explicitly local
XY reference within joint limits. Preparation emits no command, changes no
activation/stop state and is not on the operator command card. Normal arm/disarm
or a fault cancels it. A preview advances inference exactly once; accepting it
adopts that same command/history/reference without replaying the normal startup
ramp or running a second first-frame inference.

The existing G1 coordinator has an **opt-in simulation qualification path** for
stationary, unloaded SONIC → HGPT transfer. `standby_tasks` preloads unarmed,
dry-run candidates before starting the tick. They have no registered task slot,
input routes, activation fanout or motor output. Select `backend=mujoco`,
`policy=sonic`, `switching=stationary_hgpt` in the same meta-blueprint to enable
this experimental path on the matched Model15/Dex plant. The default is `off`;
it does not preload another policy or collect contacts. All three cameras keep
the shared renderer and the control worker stays dedicated.

MuJoCo samples contact forces and coherent world-root state at 50 Hz on a reusable
scratch copy, through the existing world-observation metadata channel. Sampling
does not change solver warmstart or integration state. G1BodySim classifies level
static-ground foot support, preserves capture timestamps and publishes
`support_state`; self-contact and movable-object loads cannot count as ground.
Missing, invalid or unsupported measurements cannot become fabricated support.
DimSim rejects a request to measure contact forces, which it does not provide.

Use the generic module viewer's `request_policy_switch` RPC and select its finite
`candidate` choice. The RPC cannot supply contact evidence. It queues a request;
inspect `policy_handover_status` for commitment or the rejection reason and capture
age. Joint and support timestamps must share the simulator clock, and that clock
must agree with the coordinator host for this simulation qualifier. Both relative
encoder age and host capture age must be within 40 ms: delaying both streams
together cannot refresh old evidence. Clock disagreement rejects the request;
it does not widen the deadline. Delivery time alone does not refresh measurements. The internal `queue_simulator_handover`
still accepts explicit evidence for isolated evaluators. `TrackingEnvironment`
can opt into the same measured path with `contact_rate_hz=50`.

At the existing hardware-locked publication boundary, the coordinator requires
fresh source history and evidence, an upright standing pelvis, both feet carrying
at least 10 N, at most 1 N of other contact, and the stationary motion/jump gates
above. The incoming reference uses local XY zero and measured standing height;
no root position or contact is fabricated from joint/IMU history. Full candidate
positions, velocities, efforts and gains are checked by the existing connection
encoder. Torque screening uses that connection's declared effort limits. Record
those alongside plant limits: the current G1 declaration is more conservative
than Model15 for hip pitch (88 versus 139 Nm) and wrist pitch/yaw (5 versus 10 Nm).
Native comparisons normalize against their actual plant limits instead.

Only after successful publication does the task slot, command card and stream
routing change together. The original task name/RPC address stays stable. SONIC
relinquishes ownership without claiming an emergency stop; model/thread teardown
is deferred to coordinator shutdown. The same shared motor stream continues.
Drive/button/joint intent and mutating RPCs cancel pending transfers. Neutral
heartbeats and unselected tracking observations do not, and active XR/streamed
tracking is rejected separately. Read-only status/list calls do not cancel.
Rejected evidence/inference/jump checks leave the source in control, except an
expired computation is not published as fallback. A publication exception leaves
the source registered but latches stop because delivery is uncertain; it never
sends a second command in the same tick or automatically resumes. Runtime reset,
removal and shutdown invalidate preparation/history and close owned resources.
`policy_handover_status` reports the last transfer, active policy and reason.

The measured path has exercised real models, body/world streams and the request
RPC through local transports. This is not browser/headset, network-load or
recording/lease acceptance. Those checks, broader live trials and qualification
of every other directed transition remain
pending. It must not be enabled for hardware or moving/loaded
transfers on the strength of the stationary experiment.

### Recording policy ownership

The existing recorder now stores `policy_command_record` alongside canonical
motor/position commands and measured `support_state`. Each provenance record
identifies the producer task, policy type/variant, coordinator session, command
sequence and producer epoch. Its timestamp is the exact command timestamp, and
`command_sha256` hashes that command's canonical LCM bytes. Join on timestamp
**and** hash; never carry the previous policy label across missing metadata.
The first successful destination publication belongs to the new producer epoch,
including the transfer tick before the task-slot replacement completes.

Publication is not actuator acknowledgement. Metadata uses bounded latest-value
transport so recorder congestion cannot block the motor publisher. Missing
sequences or unmatched commands are recording gaps, not evidence that ownership
did not change. `policy_recording_status` exposes local publication failures; it
cannot certify transport delivery or database persistence. Model and plant
manifests remain necessary for a reproducible experiment.

Deterministic tests exercise the normal recorder to SQLite across a transfer,
checking exact timestamps, hashes and producer identity. Publication-failure tests
verify that observers never repeat a motor write or fail a completed transfer.
An initial live simulation/Zenoh recording with all three cameras also matched
300/300 motor commands across one stationary transfer, without metadata sequence
gaps or duplicates. Its six-second window delivered 50.02 Hz motor/metadata and
9.97 Hz for each camera; the recorded target jump was 0.08926 rad. This verifies
that window only. Broader load trials, episode buttons/lease behavior and actual
Desktop/headset input acceptance remain required.

## HGPT tracking-to-walking regression

The packaged `g1_hgpt_transition` suite reproduces the extended-right-elbow
transition through the existing `TrackingEnvironment` and `TrackerSubject`.
It selects the normal HGPT 5010/Dex/camera apartment composition explicitly;
the matched tracker suites continue to use Model15 by default. This is native
inference physics, separate from coordinator, Desktop, AVP and loaded/contact
transition acceptance.

```bash
dimos evals run dimos.evals.suites.g1_hgpt_transition \
  --agent dimos.evals.agents.g1_tracker \
  --set policy=humanoid_gpt --set walk_frame=100 \
  --set joint_target_limits=plant
```

Add `--set walk_posture=abrupt_counterfactual` to reproduce the original abrupt
upper-body posture/gain change. This option exists only in the evaluator. Both
conditions use the same initial poses, seeds 0/1/2, neural checkpoints, command,
physics and the position clipping applied by `G1HumanoidGPTTask.compute`.
The bounded condition uses the existing `WalkPostureTransition`; no neural
actions are blended. The walker still owns the 12 leg targets.

The first 100 frames track a fixed elbow-extension reference. The following
175 frames request 0.25 m/s forward walking. Gates declared in the package are
pelvis height at least 0.45 m, joint speed at most 35 rad/s, at least 150 frames
after entry, at least 0.15 m actual forward travel, and pre-entry joint RMSE at
most 0.35 rad. Fidelity metrics cover only the pre-walk frames; the static
reference after entry is not a walking target. Recorded commands include gains,
clipping, state, contacts, native model hashes and the transfer discontinuity.
The normal report separates the two conditions and lists physical failures.

The reference and protocol use the existing `get_data` resolver and checksums.
No cached world path or diagnostic checkout is needed. The packaged generator
records the reference's construction; it does not supply human tracking data.
No cameras are rendered in this physics suite, so its timing is not live
streaming performance acceptance.

## Physical placement acceptance

`dimos.evals.environments.lib.placement` supplies a MuJoCo observation helper and
a normal `EvalCase.grade` function for released placement. It is not a new runner
or a controller. The existing `scorers.stacked_on` remains a final-pose proxy;
its score alone does not establish support, release or stability.

Construct `PlacementObserver` with the exact object/support body names and all
robot subtree roots. After advancing isolated physics and refreshing forward
dynamics, append `observer.sample(data)` to a mem2 stream named `placement`, using
`PlacementSample` and the `pickle` codec. Record through the task's final frame,
alongside full physics state and commands. The sampler uses link-origin velocity,
the object's pose in its support frame, contact force opposing gravity, and
contact with every descendant of the specified robot roots. Active collision-margin
contacts also prevent claiming release, even before geometric overlap.

Use `settled_placement(limits)` as a grader, or `placement_failure(samples, limits)`
for a visible rejection reason. Configure tolerances before the experiment. The
authored tote fixture uses a target rise of 0.188 m, per-axis position tolerance
0.002 m, orientation tolerance 0.03 rad, maximum speeds 0.01 m/s and 0.05 rad/s,
minimum support force 0.1 N, a continuous 0.5 s settling interval, and maximum
sample gap 0.04 s. Select the relative target quaternion explicitly for 180-degree
stacking. These are fixture acceptance settings, not measured hardware limits.

The grader rejects incomplete intervals, nonmonotonic clocks, observation gaps,
nonfinite data, residual robot contact, missing support force and excess motion
or pose error. An already-authored stack can pass this endpoint criterion without
any robot action. A tote-task success grade must additionally establish grasp,
lift, transport and release from the same episode. Dense-reference benchmarks
do not yet establish those task stages or physical-headset operation.

## Finite Global world references

The existing Holosoma task exposes `move_to_world_targets` through the coordinator's
normal `task_invoke` interface. It accepts `left_wrist`, `right_wrist` and `torso`
as seven-element lists `[x, y, z, qw, qx, qy, qz]`, a `frame_id`, and a positive
`duration` in seconds. `list_reference_frames` supplies the currently accepted
odometry frame, also exposed as the RPC's finite frame choice. Resolve any
object-relative targets into that frame with the existing TF source before
calling; object poses are not inferred by the policy. The torso is an explicitly
prescribed task target, never a measured headset/body pose.

The task requires activated live control, fresh joint/root state, and a Global
checkpoint. Local rejects the command. From its last executed sparse reference
(or measured FK when entering sparse control), it generates a minimum-jerk position
interpolation and shortest-path orientation interpolation over the native lookahead.
The existing policy retains actuator ownership, gains and history. Requested peak
reference speeds are limited by `world_target_linear_speed` (0.25 m/s) and
`world_target_angular_speed` (1 rad/s); rejection reports the required duration.
These are reference-rate bounds, not a collision or dynamic-feasibility guarantee.

This is a finite task action, like a motion clip, rather than a headset stream;
it continues for its requested duration without inventing headset heartbeat data.
`stop_motion` freezes the last executed reference. Nonzero operator driving takes
over through the existing walk mode and carries the held targets. Explicit L3
tracking recalibrates through the existing three-point path. Invalid requests
leave the current reference intact; root/feedback faults and emergency stop remain
latched and suppress motor output. No lease, transport or worker arrangement changes.

Status reports `reference_mode=trajectory`, frame, duration, elapsed time,
`advancing` or `holding_endpoint`, and actual wrist/torso tracking errors. Time
completion **does not claim physical arrival or manipulation success**. Qualify
contact, grasp, lift and placement from the physical observations above. The
world-reference path is simulation-only with the rest of the Holosoma integration;
it does not establish hardware or browser/headset acceptance.

## Stage arrival acceptance

`dimos.evals.environments.lib.arrival` provides an in-process physical arrival
gate for staged evaluations. Configure `ArrivalObserver` with the exact body
names and fixed world endpoint poses in WXYZ order. After forward dynamics,
feed its samples to `ArrivalGate.update`, along with whether the policy's finite
reference has finished. Advance the task only on `arrived`; end the case on
`failed`. Record the samples and gate results in mem2 beside state and commands.

`ArrivalLimits` requires explicit position, angle, linear/angular speed, dwell,
and timeout settings. Each new stage owns a new gate and a fixed deadline.
Both wrists must satisfy all bounds throughout the dwell; crossing the target
at speed does not qualify. Observation gaps restart the dwell, invalid clocks
or measurements fail the stage, and timeout remains latched. Reference timeline
completion alone cannot trigger closing or lifting. Arrival establishes neither
contact nor grasp; those require their own physical evidence before proceeding.

The initial isolated tote reach diagnostic declares 0.015 m position error,
0.1 rad orientation error, speeds below 0.03 m/s and 0.1 rad/s, and a continuous
0.2 s dwell. Its 6 s reference has an 8 s total arrival deadline and a maximum
0.04 s observation gap. These are exploratory task settings recorded before the
gated run, not validated hardware tolerances or a relaxation of placement limits.

## Reproducible tote approach

The normal `g1_tote_approach` suite includes two separately tagged scenarios.
`near_handle` visits above then outside the tote handle. `opposed_overhead` raises
the hands, approaches opposite handles from above, then lowers toward them with
an explicitly prescribed torso translation/lean. Every stage must pass in order.
Both stop before gripper closure; passing either does not qualify a grasp.

```bash
dimos evals run dimos.evals.suites.g1_tote_approach \
  --agent dimos.evals.agents.g1_reach --set variant=global_superodom --tags near_handle
```

Repeat with `variant=global_mocap`. Seeds 0, 1 and 2 use the same 0.003 rad initial
joint perturbations as the fidelity comparison. Select the overhead scenario with
`--tags opposed_overhead`, optionally `--limit 1` for its first seed. Tag filters
are OR, so combining a scenario tag with a seed tag includes both sets rather
than their intersection. Without tags both scenarios run. No physics rerun is needed to read
the existing results. This subject rejects Local, SONIC and HGPT: their input
contracts do not support this same sparse world-reference comparison.

The default `reference_mode=three_point` supplies both wrists and the prescribed
torso. Use `--set reference_mode=two_point` for a controlled comparison with the
native wrist-only visibility mask. It changes no goals, trajectories, gains,
arrival tolerances or contact cutoffs. The overhead case still grades torso
arrival even though the two-point policy does not receive that target. Manifests,
per-frame traces and metrics identify the actual mode; the suite's `three_point`
tag describes its default. This comparison does not enable a new live control
mode or establish that unconstrained torso motion improves tracking.

The environment shares the existing apartment/Model15/Dex composition helper
with the dense suite. It starts no workers, network transports or camera rendering.
The subject uses the native tracker, trained gains/history, encoder FK and shipped
`WorldTrajectory` directly, with an explicit simulation clock. It does not patch
process clocks or claim coordinator, RPC, browser or headset acceptance. The
normal coordinator path needs its own separate validation.

Reach commands use the same `bounded_pd_position` encoding as the Holosoma
coordinator: position bounds are satisfied by carrying the removed spring torque
in feed-forward effort. Joint travel and actuator force limits remain enforced;
an equivalent command that exceeds the declared feed-forward range is rejected
before the motor write. The manifest labels this `joint_target_encoding=preserve_pd`
and records the plant effort bounds. Traces include raw/bounded position, velocity,
raw/encoded feed-forward effort and gains. `clipped_frames` counts bounded position
fields, not discarded torque; `max_added_feedforward_nm` reports the compensation.
Older reach artifacts without this encoding label used position-only clamping.

Preparation lasts one simulated second using a dense standing reference. The
tote pose is then sampled from simulator truth and frozen. Wrist endpoints are
object-relative; their mirrored orientations keep the wrist cameras outward.
In `near_handle`, the torso target is the measured robot torso pose at that instant
and remains prescribed. The first movement takes 6 s with an 8 s arrival deadline; the second
takes 2 s with a 4 s deadline. Both require 15 mm / 0.1 rad endpoint accuracy,
speeds at most 0.03 m/s / 0.1 rad/s and 0.2 s continuous dwell, with no observation
gap over 0.04 s. Arm contact above 1 N aborts. These limits are declared in the
suite before scoring, along with the existing fall/joint-speed cutoffs.

`opposed_overhead` uses its own declared tote reset and object-relative waypoints;
all three stages require torso arrival as well as both wrists. Its reference
durations are 6, 6 and 2 s. The same pose/speed/contact limits apply. Geometrically
reachable endpoints alone do not certify interpolated clearance or learned-policy
tracking. Read each artifact's frozen targets and scenario before comparing scores.

The optional `--set refinement=bounded_position` uses measured wrist
position error to adjust the reference within declared gain, cumulative offset,
attempt and speed bounds. Physical goals and arrival tolerances remain fixed.
It rejects refinement while wrist orientation is outside tolerance because a
position-only correction cannot establish the required pose. Every attempt and
rejection is recorded; the policy retains motor/gain/history ownership. This is
an isolated task-reference experiment, not a change to live teleoperation.

The fingers are initialized and held at 60% opening as a constant physical
fixture, using declared Dex calibration and gains. This does not test the Dex
driver, changing openings or loaded grasp response. Targets are clipped to the
composed plant's joint ranges, and raw targets and clipped indices are recorded.
No model geometry, contact settings, payloads or gains are changed to obtain a pass.

Normal eval artifacts contain the plant, initial state, frozen targets, native
model/install hashes, manifest and mem2 `reach` stream. Each frame records actual
arrival samples, reference and motor targets, current solved contacts, the
previously applied actuator settings, and the next command. The grader independently
rechecks the recorded arrivals and their order; a success claim in metrics cannot
override missing stages, contact, gaps, nonfinite data or an unfinished dwell.

Use the existing saved-state video command above. The manifest selects the `reach`
stream; `--stream reach` also reads earlier artifacts without that field. Pink
markers are the moving reference, and the overlay shows the current stage and
rejection reason. Dense comparison reports and approach scores remain separate.

## Walking and repeated kitchen actions

Run this suite with the same MuJoCo, USD and native Holosoma dependencies
as the G1 GlobalMocap kitchen simulation. No live stack is required.

```bash
dimos evals run dimos.evals.suites.g1_kitchen --agent dimos.evals.agents.g1_kitchen
```

Choose a scenario with `--tags reverse`, `--tags pivot`, `--tags weave`,
`--tags return`, `--tags sidestep`, `--tags clear_table` or `--tags repick`.
Each case runs on the declared apartment plant, including the wrist and hand
masses. The subject steps the coordinator and both Dex1 drivers at 50 Hz.
Feedback comes from the body mount, ground truth odometry and the scene's
object contact stream. Each scenario runs with 0 and 16 ms of motor delay.
Clear table and the repeated pickup also run at 4 ms. That intermediate
delay caught a forward tip at the counter that both endpoint scores missed. Sidestep also runs at
18 ms to reproduce a loss of support on release. The delay applies from
the first tick in 2 ms physics steps. Previous motor targets stay in force. This exercises the simulation
boundary without rendering, workers or network traffic. Check keyboard,
headset and stop behaviour separately on the installed stack.

| Case | Request | Evidence required |
| --- | --- | --- |
| `reverse` | Back up at 0.2 m/s for 4 s, release for 1 s | Travel 0.60–0.96 m and finish within 0.2 rad of the initial heading |
| `pivot` | Turn at 0.25 rad/s for 12 s, release for 1 s | Turn 2.25–3.60 rad, end within 0.15 m of the start |
| `weave` | Back up at 0.18 m/s for 5 s while changing strafe and turn inputs, then release for 1 s | Travel 0.70–1.05 m backwards, cover a 0.08–0.45 rad heading range and end within 0.20 rad of the initial heading |
| `return` | Hold S for 4 s, release for 200 ms, hold W for 3.8 s and release for 1 s | Back up 0.60–0.96 m, come forward 0.56–0.91 m and finish within 0.20 rad of the initial heading |
| `sidestep` | Hold Q for 4 s, release for 1 s, hold E for 4 s and release for 1 s | Travel 0.45–0.75 m each way. Drift at most 0.1 m during the pause and finish within 0.15 m longitudinally and 0.2 rad of the initial heading |
| `clear_table` | Expand the table collection once, approach each tin, pick, navigate and place on the counter | Eight distinct completions in order. Opposing contacts on the selected hand throughout each crossing. Both tins upright and supported, free of contact with the robot for a second after withdrawal. |
| `repick` | Pick the sand tote, carry to the counter, release, line up and pick it again | Five distinct completions. Continuous bilateral contact during the crossing, a stable hands-free release and a second lift of at least 50 mm for one second. |

Run the repeated pickup from the declared tote approach with the same
operator action provider and its packaged small-tote candidate.

```bash
dimos evals run dimos.evals.suites.g1_kitchen --agent dimos.evals.agents.g1_kitchen --tags repick --set locomotion=sonic
```

The recorded carry follows the candidate's footfalls. This case does not
exercise manual steering. After release the subject asks the provider for
the current prerequisite of Pick. Reusing the table approach or the first
lift receipt fails. The grader checks for fresh observations at 50 Hz,
contact with static fixtures above 30 cm at every physics step, and an
upright load that stays within 10 mm of the release position while the
robot withdraws. All acceptance signals come from the simulated plant.
Room observations and gripper contacts on hardware need independent validation.

Use the same inputs, control rate, scene and delay when comparing versions.
The velocity cases send a Twist every 66 ms, as in Spatial Desktop.
Each release sends a single zero command. The weave exposes gait restarts
during continuous stick adjustments that a fixed key cannot reproduce.
The `drive_input` field records the operator request. It can stay at
zero during automatic navigation. Use the action phase and measured
trajectory to assess that motion.

All velocity cases require two clear swings per foot, at least
80% of completed swings clear, less than or equal to 25 mm of summed
contact travel per second of input, and torso jerk at most 90 m/s³ RMS
after an 8 Hz low-pass filter. The travel limits after release are 0.1 m
and 0.2 rad. A clear swing unloads the sole below 10 N for at least 80 ms,
reaches 15 mm clearance and ends in contact. All cases check for a pelvis
below 0.68 m, both feet below 10 N together or one foot above 850 N.
For Clear table, `counter_tip_deg` records the largest simultaneous
forward pitch of both soles during arrival and placement. Both feet
rolling onto the toes can still show substantial normal force. More
than 4° on both at once fails the case even if a catch step works.
These are regression criteria for this simulated plant. They do not
establish hardware operating limits.

The runner prints the run directory and each case's score. Read the score
and the recorded issues even on exit code zero. Use the existing renderer
to inspect a saved trajectory at normal speed.

```bash
python -m dimos.evals.reports.g1_tracking_video /path/to/case/trajectory.json --output kitchen.mp4
```

The trajectory links to the manifest and metrics. The manifest identifies
the plant, scene, policy, software versions and delay. The `poses` stream
contains measured state for replay. The `kitchen` stream contains ordered
receipts, contacts, per-solve ground forces and torso poses for independent
grading. The replay shows the simulated state independently of the desktop
camera streams.

Compare the `crossings` in the metrics to separate the empty return from
each loaded trip. Look inside `phases` for segments of at least one second.
A slow turn can drag a foot even if the whole trip looks good. For example,
`landings_by_foot` of `[9, 6]` and `steps_by_foot` of `[6, 0]` mean
that none of the six right-foot swings cleared 15 mm. The pairs are in
left, right order. A swing across a phase boundary can count on the whole
trip but be absent from either phase. Slip integrates tangential contact
speed and includes rotation on a planted foot.

`first_unsupported_at_s` and `peak_foot_force_at_s` give offsets within
the measured interval. The first is null if at least one sole stayed
loaded throughout. To find a phase event in the replay, add its offset
to the phase's `start_s` and the initial settlement time (`SETTLE / HZ`).
