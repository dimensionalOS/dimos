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
dimos --simulation run coordinator-dual-openyam
dimos --simulation run dual-openyam-planner-coordinator
dimos --simulation run teleop-webxr-dual-openyam
```

`openyam-connection-control` exposes trajectory and normalized-gripper control.

### Control a simulated OpenYAM from the Quest browser

This walkthrough follows the WebXR source code. The steps in the Quest browser
have not been verified on a headset.

Use a [developer checkout](/docs/installation/index.md#choose-a-mode) of `main`.
Skip the dimOS 0.0.16.post1 wheel for this exercise. The browser imports
`webxr_body.mjs` from the checkout and loads message types from `esm.sh`.

Use a trusted LAN shared by the host and headset. Local WebXR listens on all
interfaces and uses HTTPS and encrypted WebSockets. It reuses the host's
certificate and key if both are present. Otherwise, OpenSSL generates a
self-signed certificate for `localhost` that triggers a browser warning.
If you use that generated certificate, stop at step 3. To continue,
`assets/teleop_certs/` must already contain `cert.pem` and its matching
`key.pem`. The headset must trust the certificate, and the certificate must
be valid for the host's LAN IP address in the Quest URL. The SHA-256
fingerprints must also match in step 3.

Keep the arm disconnected and run this simulation in the foreground.

```bash skip
dimos --simulation run teleop-webxr-openyam
```

1. On the host, open the local HTTP address in Viser's startup banner to watch
   the simulated arm. Viser can use another port if the default (`8095`) is busy.
2. From the checkout root on the host, read the certificate's SHA-256 fingerprint
   with `openssl x509 -in assets/teleop_certs/cert.pem -noout -fingerprint -sha256`.
3. The Quest browser address is `https://<host-ip>:8443/teleop`, using the host's
   LAN address. Before proceeding, compare the full SHA-256 fingerprint of the
   certificate shown by the headset with the one on the host.

> [!WARNING]
> Stop if the headset cannot show the fingerprint, the fingerprints differ or
> the browser shows a certificate warning. Never bypass a warning, even if the
> fingerprints match.

After verification, **Connect** requests a WebXR session. The right controller's
middle-finger grip engages tracking for the simulated arm. While the grip is
held, the index trigger controls the gripper. Releasing the grip disengages
tracking. **Grip release is not an emergency stop.** The **B** button can
independently request a move to the zero joint pose even with the grip released.

Press Ctrl-C in the simulation terminal when done. To record demonstrations,
follow [Collect demonstrations with Quest](/packages/dimos-imitation/docs/capabilities/manipulation/learning/guides/collect-with-quest.md).

## Single OpenYAM policy setup

On `main`, `OpenYamConnection` runs the learned tracker by default on a physical, non-teaching
single OpenYAM. Dual OpenYAM, calibration, teaching, and simulation do not load
this policy.

A full `uv sync` at the checkout root includes ONNX Runtime. If you sync
individual workspace packages, run
`uv sync --package dimos-control --extra onnx --inexact` to add it.

On first startup the connection
pulls the pinned N53@20k ONNX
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
artifact, physical CAN hardware and ONNX Runtime:

```sh skip
dimos run teleop-webxr-openyam --can-port can0 \
  --model-uri /path/to/policy_n53_20k.onnx \
  --model-sha256 a1738e266b4188ea13fdffe8b9b394546e93a47345c5f6c232977bc790d69e91
```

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
YAM plans on its arm-only combined model and compensates gravity with two
copies of the single arm's physical model.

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

See the [Damiao connection test guide](/packages/dimos-arms/docs/capabilities/manipulation/damiao-connections.md)
for focused tests, software-only checks and physical bring-up. The YAM tests
cover deployed joint names, gripper routing, planner priority, Dual YAM hand
isolation, model limits and the Quest profile. The native recorder test verifies
Zenoh serialization and episode extraction with synthetic input streams.

- Dual OpenYAM leader teleop: [Dual OpenYAM Leader Teleop](/packages/dimos-arms/docs/capabilities/manipulation/dual_openyam_leader_teleop.md)
