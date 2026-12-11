# Holosoma tracker integration

The inference layer is implemented and checked on Apple Silicon. Holosoma is
not yet an operator-selectable G1 policy: coordinator lifecycle, plant matching,
teleoperation, localization and simulation acceptance remain pending. The
existing SONIC/Humanoid-GPT session is unchanged.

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
API. It has no robot transport or control thread. The existing coordinator must
own serialization, feedback age, motor output and operator lifecycle. The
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
