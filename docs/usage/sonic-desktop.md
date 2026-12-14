# SONIC in Spatial Desktop

Run the existing SONIC blueprint with Zenoh. macOS simulation selects CPU
inference automatically; real hardware still requires CUDA.
Spatial Desktop reads the running blueprint's streams and module RPCs.
SONIC runs inside ControlCoordinator; the UI does not run the policy.
The SONIC blueprint does not launch Rerun; no `--viewer` flag is needed.

```bash
uv run dimos --simulation mujoco --transport zenoh run unitree-g1-sonic-wbc
```

Open **Control → TASKS** in Spatial Desktop. The panel discovers the coordinator's
declared tasks and shows their status, **Activate**, **Stop motion**, **Deactivate**,
and dry-run controls. Enable **ARM THE CONTROLS** before pressing task buttons;
enabling UI input alone does not activate the policy. After an E-stop, use
**Restart stack → Confirm restart**, wait for fresh unarmed status, then enable
input and press **Activate** yourself. Restart does not automatically activate SONIC.
The module RPC panel remains available for commands with arguments through
`task_invoke(task_name="sonic", method=..., kwargs=...)`.

**Control → TASKS → All commands** opens the same module form renderer for every
declared SONIC command. `set_locomotion_mode` offers the backend's mode names;
`play_motion_clip` offers installed clips. Choose an option, then press **CALL**.
Selecting or inspecting an option does not execute it. Numeric quantities still
use numeric fields, booleans use switches, and nullable finite choices include
**None**. The coordinator's module viewer also lists these task command forms.
The choices come from `Annotated[..., ChoicesFrom("read_only_provider")]` and
`describe_task` parameter metadata, so Spatial Desktop contains no SONIC mode list.

| Control | Operation |
| --- | --- |
| Inspect | `task_invoke("sonic", "status")` reports activation, faults, feedback age and policy timing. |
| Activate | `task_invoke("sonic", "activate")`: fresh joint/IMU feedback, clock checks on hardware, then the measured-pose ramp into live balancing. Simulation already activates automatically. |
| Stop motion | `MovementManager.stop_motion()` cancels navigation; `task_invoke("sonic", "stop_motion")` clears velocity, clips and operator references. Balancing continues. |
| Deactivate | `task_invoke("sonic", "disarm")` stops balancing and holds the measured pose. This is not a safe standing mode for an unsupported humanoid. |
| Damping stop | `set_estop(estopped=True)` for both real and simulated connections. Latched until restart. This is software damping, not a power disconnect. |

Control → DRIVE publishes to the blueprint's `cmd_vel` input. The default stack
does not include `MovementManager`; it is added by `navigation=on`. Spatial
Desktop's ARMED switch enables UI input; it does not activate the SONIC task.
Inspect task status before driving. There is no SONIC-specific status gate in
Spatial Desktop's generic drive controls.
Motor watchdogs remain in the robot stack; the browser is not a safety controller.
`dry_run` still holds the prepared robot pose and is not a no-motor-output mode.

Spatial's red **E-STOP** calls `set_estop(estopped=True)` on every module exposing
that RPC, independently of UI arming or headset ownership. The coordinator stops
body command publication; the G1 connection's watchdog latches damping. Each
Dex1 module immediately requests zero effort and rejects subsequent targets until
restart. A failed or timed-out RPC is displayed as **E-STOP UNCONFIRMED**; a zero
velocity command is never reported as an acknowledged emergency stop. This is a
software stop, not an electrical power disconnect.

## Onboard startup

The G1 hardware modules validate their frames against USD at startup.
JetPack 5 uses Python 3.11 and the ARM64 wheel of `usd-core` 26.11.
The JetPack 6 installer still selects a Python 3.10 GPU wheel. That combination
has no compatible ARM64 USD wheel, so it cannot start this hardware blueprint.

Desktop, `dex1_gripper.service`, and `dimos-jetson-clocks.service` may start at
boot. Keep body control explicitly launched: starting the hardware blueprint
releases Unitree's controller and begins measured-pose holding, even though
SONIC starts unarmed with `dry_run=true`. Support the robot for this handover.
Do not launch this hold state on an unsupported standing robot.

1. Use the environment installed by `bin/hardware/g1/setup-sonic`. Verify the
   models and clocks before launching. Desktop must inherit `CYCLONEDDS_HOME`
   and the CUDA library path too; its configured checkout's `.venv` must resolve
   to that SONIC environment. Do not run `uv run` over the Jetson GPU runtime.
2. Release the head camera using Unitree's own service manager:
   `sudo /unitree/sbin/mscli stopservice video_hub_pc4`. This leaves the motion
   controller, chest camera, master service and Dex1 service alone. See the
   [upstream camera ownership issue](https://github.com/unitreerobotics/xr_teleoperate/issues/299).
   After stopping dimOS, `sudo /unitree/sbin/mscli startservice video_hub_pc4`
   restores the factory head-camera stream.
3. With the robot supported, launch the existing `unitree-g1-sonic-wbc` with
   `backend=real`, transport `zenoh`, and viewer `none`. Check the `sonic` task's
   status: fresh joint/IMU feedback, no fault, `control_state=unarmed`, and
   `dry_run=true`. A failed controller-release query now refuses startup.
4. For a supported pose rehearsal, invoke `arm` while dry-run remains enabled:
   the default three-second ramp prepares the SONIC pose and then holds it while
   inference runs. This is motor motion. Inspect feedback and timing, then
   position the feet for load bearing before invoking `set_dry_run` with
   `{"enabled": false}` to begin live balancing. Alternatively `activate`
   combines the ramp and live balancing from the unarmed state.
5. Enter Spatial over HTTPS, leave **Require body tracking** off, arm the UI,
   enable headset input, and click the left stick for three-point control.
   UI arming does not substitute for the hardware preparation above.

After an E-stop, investigate the cause and support the robot before restarting;
neither UI rearming nor `set_estop(False)` recovers a latched SONIC/Dex1 stack.
Check clock agreement between the headset and robot before collecting episodes:
their capture timestamps must share a time base.

Start in simulation. Hardware testing requires the existing SONIC setup, gantry
support, an operator and exclusive ownership of the motor command interface.
Control runs through ControlCoordinator. Simulation uses sim2; headset input
uses the shared WebXR protocol without a native Pico service. See the
[known checkpoint issues](/docs/usage/sonic-webxr.md#known-issues-in-this-checkpoint) before
physical teleoperation.

## Wrist cameras on hardware

The real backend includes the two G1 USB wrist cameras through the shared
`WebcamModule`: JR0001 is bound to `left_wrist_image`, JR0002 to
`right_wrist_image`. The bindings use `/dev/v4l/by-id/` capture nodes, so USB
reconnection cannot silently swap cameras through changing `/dev/videoN` indices.
Spatial Desktop discovers both image topics, and the episode recorder includes
them alongside the head image. Capture requests 640×480 at 15 Hz; the driver may
negotiate a higher capture rate while publication remains limited to 15 Hz.

For other camera hardware, override `--left-wrist.hardware.camera-index` and
`--right-wrist.hardware.camera-index` with the actual stable capture paths.
Select `--choice wrist_cameras=off` for a robot without wrist cameras. Both devices
must enumerate and be available before launching with wrist cameras enabled.
The wrist feeds do not publish mounting extrinsics: those require calibration.

## Third-person view

Spatial Desktop's 3D view follows the mounted robot model and its measured TF.
Open `color_image` as a camera screen for the simulated head view. The sim2
blueprint uses separate physics, camera and lidar modules; the former
`MujocoSimModule` observer-camera flags do not apply to this composition.
Inspect SONIC's `status()` for policy timing and feedback age. These diagnostics
do not certify stability or replace the feedback and command watchdogs.
