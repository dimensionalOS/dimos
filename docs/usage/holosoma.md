# Holosoma tracker integration

Holosoma runs as a dense-reference task in the existing G1 coordinator on Apple
Silicon. The existing meta-blueprint has three simulation choices:
`holosoma_local`, `holosoma_global_mocap` and `holosoma_global_superodom`. These
are qualification configurations, not complete teleoperation modes. Live driving
and controller/body reference generation report explicit rejection reasons;
grippers, recording and the shared stop retain the existing wiring. Hardware
deployment and physical-headset acceptance remain pending.

Install the optional library and explicitly download checkpoints:

```bash
uv sync --extra holosoma
dimos-holosoma-models
dimos-holosoma-models --check
```

`--variant local`, `--variant global_mocap` and `--variant global_superodom`
select individual downloads. Startup never downloads weights. The manifest
pins the corrected upstream release hashes at
`caf7fe462e21672b9ef68ed53682c7ec291a2236`; upstream replaced these assets after
the original release tag. The checkpoint license is not specified by upstream,
so these weights are downloaded from upstream and are not redistributed here.

The package dependency temporarily pins a focused
[upstream packaging fix](https://github.com/amazon-far/holosoma/pull/347).
It makes `evdev` Linux-only, uses pinned native dependencies for wheel builds
and prevents recursive copies from the build machine's system library tree.
It does not replace the inference implementation. Remove the fork dependency
when an upstream release includes these fixes. Linux wheel/robot qualification
is still pending.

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
Sparse inputs and simultaneous walking/hand reference generation remain work
items; the implemented adapter currently accepts dense references only.


Run a dense-reference qualification configuration through the same blueprint:

```bash
dimos --transport zenoh run unitree-g1-sonic-wbc --choice backend=mujoco \
  --choice scene=kitchen_living --choice policy=holosoma_local
```

The Holosoma choices select `plant=model15` on the existing G1 body module.
This explicit overlay changes motor armatures, joint friction and torque limits;
standard SONIC/HGPT choices retain their existing plant. The parameters are
pinned in `dimos/robot/unitree/g1/assets/model15.json`. Body inertias, Dex1 mounts,
cameras and collision geometry are preserved. Compiled checks cover the Newton
USD attribute precedence and actual joint-clamped torque. Full upstream plant
parity is **not** claimed: upstream's eight coupled ankle-limit tendons are absent
from the current USD model, and contact/attachment differences still need evaluation.

The task uses each checkpoint's own gains in motor commands. Global inputs come
from simulator-truth pelvis odometry in the configured episode/odom frame; its
child-frame linear velocity is rotated into that frame. Orientation and position
come from the same odometry; the pelvis IMU supplies body angular velocity. Frame
names and monotonically increasing capture stamps are checked, and root receipt
expiry latches a stop. Estimated localization, relocalization and SuperOdom's
optional fallback are not yet qualified in this task.

`motion_directory` configures the NPZ catalog exposed by `list_motion_clips` and
`play_motion_clip`. Listing has no control side effects. Playing requires active
live control and an initial joint pose within `clip_entry_tolerance` (default
0.15 rad); it does not jump from an arbitrary pose into a clip. `stop_motion`
freezes the last reference without resetting alignment or history. New clips
start new aligned episodes, not world-space continuation targets. The evaluator
must establish compatible initial state for dense-reference comparisons.
