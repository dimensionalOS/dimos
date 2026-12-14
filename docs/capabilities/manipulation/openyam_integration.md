# OpenYAM integration

OpenYAM and Dual OpenYAM use `ConnectionModule` implementations that own the
native `can-motor-control` robot. The coordinator receives `JointState` feedback
and sends position commands through streams. `openyam-teach-collection` uses the same path with
`OpenYamConnection` in teach mode (`teach=True`): zero stiffness, teaching damping, gravity compensation
and passive grippers, declared as zero-stiffness joints. Seeed B601-DM also uses
its own direct connection.

## Run without hardware

Use `--simulation` to compose a separate `MockJointConnection`. Its initial
arm positions come from the planning model's home posture, or zero when none
is configured. Grippers start closed. Native startup requires CAN selectors.

```bash
dimos --simulation run coordinator-openyam
dimos --simulation run openyam-planner-coordinator
dimos --simulation run keyboard-teleop-openyam
dimos --simulation run keyboard-teleop-openyam-planner
dimos --simulation run teleop-webxr-openyam
dimos --simulation run coordinator-dual-openyam
dimos --simulation run dual-openyam-planner-coordinator
dimos --simulation run teleop-webxr-dual-openyam
```

`openyam-connection-control` exposes trajectory and normalized-gripper control.

## Single OpenYAM policy setup

`OpenYamConnection` runs the learned tracker by default on a physical, non-teaching
single OpenYAM. Dual OpenYAM, calibration, teaching, and simulation do not load
this policy. Install the `cpu` extra for ONNX Runtime and ensure `huggingface-hub`
is installed. On first startup the connection pulls the pinned N53@20k ONNX
from the [dimOS checkpoints repository](https://huggingface.co/dimoshf/checkpoints)
on Hugging Face; subsequent starts can reuse its local Hub cache.
The default model's SHA-256 is verified before enabling
the arm. Launch only on commissioned hardware with a clear workspace, a working
physical stop, and no other writer on the bus. Startup can move the jaw during
calibration. Joint-only deployments can opt out with `--use-rl-policy false`;
custom WebXR deployments using stock position control must also configure their
teleop task for `output_mode: ik`.

To use a different artifact, pass a local path or a Hugging Face URI such as
`hf://owner/repo@revision/weights/actor.onnx` to `--model-uri`. For Spaces and
Datasets, use `hf://spaces/…` or `hf://datasets/…`. Downloads use the standard
Hugging Face Hub cache. Pass `--model-sha256` to verify the artifact's digest.
For an offline copy of the default
artifact, pass its published digest explicitly. This command requires a local
artifact, physical CAN hardware, and the `manipulation` and `cpu` extras:

```sh skip
dimos run teleop-webxr-openyam --can-port can0 \
  --model-uri /path/to/policy_n53_20k.onnx \
  --model-sha256 a1738e266b4188ea13fdffe8b9b394546e93a47345c5f6c232977bc790d69e91
```

## Joint correction

An arm's joint encoders can be off from the true joint angles by a few degrees (a zero
set off true). `--openyamconnection.joint-correction <file>` applies a
`joint_correction.json` (see `dimos/robot/manipulators/openyam/joint_correction.py`):
per joint, a fixed offset plus a compliance times the joint's gravity torque. The
published joint states then carry true angles, and joint and end-effector targets are
taken as true; the learned tracker keeps working in encoder angles. It is off by default,
except in `openyam-harness`, which applies `~/.local/state/dimos/arms/openyam/joint_correction.json`
when it exists.
[Bring up a new OpenYAM arm](/docs/capabilities/manipulation/openyam_bringup.md) explains
how to measure it with the cell's cameras.

## Object heights

An object only one camera sees has an unknown height, and the place the robot API measures
for it rests on that height. `openyam-harness` takes it from the head RealSense's aligned
depth by default. `--openyamrobotusemodule.height-policy` chooses:

| Policy | Height of a single view |
|---|---|
| `depth` (default) | The depth of the camera that sees it, scaled so the table around the object is at the table's height, then the outline lifted by `Detection3DPC.from_depth`: its top. Where the depth comes from is the blueprint choice `depth_type` (below); without depth, a guess. |
| `agent` | The agent gives it: `locate(..., height=)` and `measure(..., height=)` refuse a single view without one. |
| `none` | The silhouette's guess, about as tall as it is wide. |

Depth comes from two places. The head's RealSense streams its own when it can. For every other picture the robot API measures (the wrist's always), it asks `DepthPro2` for the depth of that very picture: Apple's Depth Pro 2 H+, a metric monocular model, run once for all cameras in its own uv project (`native/python/depth_pro_2`). It straightens each picture with its calibration and passes the calibrated focal length, so its depth is metric without a scale fit; the table around each object still takes out what is left. Its weights (3.6 GB, downloaded on first start) are licensed for non-commercial research only.

On the cell, from the head at 0.9 m in daylight, Depth Pro 2 H+ put the mallet's top at 75 mm (true 74) and the puck's, through the wrist, at 6 mm (true 6); Depth Anything V2 gave 57 mm and 10 mm with its scale 2-4x off. In a dark room the head's RealSense and Depth Pro 2 both read the mallet at 62-64 mm; the RealSense's infrared stereo does not need the lights. Through the wrist at rest the gripper finger hides the mallet's knob, so no model measures it from there. A picture takes it about a second, and the head's 1280x720 about 5 GB of GPU memory beside SAM 3.

The `depth_type` choice picks the head's depth:

| `--choice depth_type=` | Head depth from |
|---|---|
| `camera` (default) | The RealSense, run as `RealSenseCamera`. Needs Nix and the device extrinsic ([bring-up](/docs/capabilities/manipulation/openyam_bringup.md#the-head-cameras-depth)); without them the head is a colour camera, Depth Pro 2 gives its depth, and the log says why. |
| `model` | Depth Pro 2. |

```bash
dimos run openyam-harness --can-port can0 --choice depth_type=model
```

A `height=` the agent passes wins under every policy. Each `Thing` says where its height came
from in `height_from`: `views`, `depth`, `given` or `guess`.

## CAN transport

List the selectors accepted on the current host:

```bash
dimos hardware can list
```

Linux uses SocketCAN interface names. Configure each interface for classical
CAN at 1 Mbit/s before starting:

```bash
dimos hardware can setup can0
dimos hardware can setup can1
dimos run teleop-webxr-openyam --can-port can0
dimos run teleop-webxr-dual-openyam --left-can-port can0 --right-can-port can1
```

macOS uses native Rust IOKit access to gs_usb/candleLight adapters with USB ID
`1d50:606f`. Use their USB serial numbers as selectors. No PyUSB, libusb,
`python-can`, or Python `gs_usb` package is required. The native transport sets
the bitrate. Connect one adapter at a time, record its serial, and label its
side; adapters used together must have unique serial numbers.

```bash
dimos run teleop-webxr-openyam --can-port <USB-SERIAL>
dimos run teleop-webxr-dual-openyam \
  --left-can-port <LEFT-USB-SERIAL> \
  --right-can-port <RIGHT-USB-SERIAL>
```

Dual YAM requires both selectors, and they must differ. Blank selectors are
rejected before connection. `--simulation` composes a separate
`MockJointConnection` without starting a native CAN connection. Module-qualified overrides are also available,
for example `--openyamconnection.can-port can0` or
`--dualopenyamconnection.left-can-port can0`.

A selector starting with `/dev/` uses `DmSerialBus` on either Linux or macOS,
preserving the native Damiao serial USB-CAN transport.

## Models and joint names

The canonical planning model is the managed OpenYAM single-arm description from
`dimensionalOS/dim_description` (`openyam_single`, pinned by commit). Its arm
joints are mapped onto `yam_joint1` through `yam_joint6`. Shipped deployments
use connection source `arm`, with `arm/yam_joint1` through `arm/yam_joint6` and
`arm/joint7` for a single YAM. `joint7` is the managed model's driven finger
joint, in metres: 0.0594641 is closed and 0.01081 fully open, and `joint8`
copies it. The gripper task maps its 0.0 (closed) to 1.0 (open) command onto
that range. Dual YAM uses
`arm/left_joint1` through `arm/left_joint6`, `arm/right_joint1` through
`arm/right_joint6`, then `arm/left_gripper` and `arm/right_gripper`. Its URDF has
its finger joints fixed, so these two are openings from 0.0 closed to 1.0 open.

The deployed planner model, planning groups, task claims and recorded schema
all use those exact names. Link and target-frame names remain unchanged.
Single YAM retains a separate physical model for gravity compensation. Dual
YAM uses its arm-only combined model for planning and gravity compensation.

`OpenYamConnection()` and `DualOpenYamConnection()` default to sources `yam` and
`dual_openyam` when used directly. For a custom stack, declare the connection on
the coordinator with `connections=[arm_declaration(OpenYamConnection)]` or
`connections=[arm_declaration(DualOpenYamConnection)]`. The `arm_declaration` helper
in `dimos/robot/manipulators/damiao/damiao_blueprint.py` sets source `arm` for both.

Quest recordings, policy rollout and hand-guided teaching all use the deployed
seven-coordinate names. Hand-guided teaching keeps its zero-stiffness gains and
passive-jaw behavior. Its CAN override is `--can-port`, as for the other single-arm stacks.

Planner gripper routing is explicit through `ManipulationModuleConfig.gripper_tasks`:
single YAM binds `manipulator` to `arm_gripper`; dual YAM binds
`left_manipulator` and `right_manipulator` to their respective `*_arm_gripper`
tasks for both command dispatch and feedback.

## Teleoperation

Physical single YAM WebXR sends grip-relative TCP goals from the standard
`TeleopControlCoordinator`, without solving IK. Its trigger still controls the
jaw separately. The `ee_pose_command` input carries a stamped `PoseStamped` in
`base` (the URDF base link; `openyam_base` is accepted as a legacy alias),
with the `arm_tcp` pose as target. Quest anchoring and policy joint-reference
conditioning both use `PinocchioFK` from
`dimos.manipulation.planning.kinematics.pinocchio_ik` with the OpenYAM URDF.
`--ee-mode position` tracks XYZ with the grip anchor orientation used for actor
conditioning. Simulation and `openyam-quest-collection` still use Pink IK; the
collection profile records scalar joint actions, not Cartesian goals.

The standard `position_command` input takes six named arm positions as one joint
reference. `joint7` remains an independent jaw command and does not renew arm
policy authority. With `--priority ee` (default), a fresh EE command wins; with
`--priority joint`, a fresh joint reference wins, including ordinary coordinator
joint holds. References expire after at most 100 ms. Once the preferred stream
expires, the tracker uses the other fresh stream if present. If neither is fresh,
only the last successfully submitted goal may be retained, and only within the
existing arm deadman deadline. That hold cannot extend the deadline. On expiry,
fault, or shutdown the connection uses stock measured hold or disables on hold
failure. The coordinator E-stop stops publication; a queued or in-flight command
is still bounded by its connection deadline, not recalled. This is a host-side
watchdog, not a hardware power cut or independent firmware watchdog.

While Quest is engaged, its direct-pose task also submits measured arm joint
positions to coordinator arbitration. This preempts lower-priority trajectories
and refreshes the coordinator's joint hold, so after release or input timeout
fallback holds the latest posture sampled during teleop rather than the
pre-teleop target. With `--priority joint`, those measured joint commands take
precedence over the EE target. Joint ingress rejects duplicate or out-of-order
stamps and bounds reference lifetime from the source timestamp, not receipt.
Software completion and feedback use SDK polls, not device execution receipts.
Keyboard twist control continues to use scalar arbitration.

Dual YAM has one pose task per arm. Each controller's grip engages only its own
arm; releasing it leaves the other arm's task independent. Each trigger controls
its matching gripper. Both arms share one connection, with one CAN bus per arm.

## Motor topology

| Motor | Send ID | Reply ID | Type |
|---|---|---|---|
| joint1-3 | `0x01`-`0x03` | send ID + `0x10` | DM4340 |
| joint4-6 | `0x04`-`0x06` | send ID + `0x10` | DM4310 |
| gripper | `0x08` | `0x18` | DM4310 |

Each arm uses the same IDs on its own bus. Gripper opening decreases motor
position. Policy commands use the reviewed actor’s MIT gains with zero desired
velocity and zero gravity feedforward. The stock measured hold uses the normal
Damiao gains and gravity compensation, including applied calibration.

Support the arm before stopping because deactivation removes torque. Verify
motor types, IDs, CAN-H/CAN-L wiring, power and termination before physical use.

## Verification

See the [Damiao connection test guide](/docs/capabilities/manipulation/damiao-connections.md)
for focused tests, software-only checks and physical bring-up. The YAM tests
cover deployed joint names, gripper routing, planner priority, Dual YAM hand
isolation, model limits and the Quest profile. The native recorder test verifies
Zenoh serialization and episode extraction with synthetic input streams.

- Dual OpenYAM leader teleop: [Dual OpenYAM Leader Teleop](/docs/capabilities/manipulation/dual_openyam_leader_teleop.md)
