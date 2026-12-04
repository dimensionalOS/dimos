# SONIC in Spatial Desktop

Run the existing SONIC blueprint with Zenoh. macOS simulation selects CPU
inference automatically; real hardware still requires CUDA.
Spatial Desktop reads the running blueprint's streams and module RPCs.
SONIC runs inside ControlCoordinator; the UI does not run the policy.
The SONIC blueprint does not launch Rerun; no `--viewer` flag is needed.

```bash
uv run dimos --simulation mujoco --transport zenoh run unitree-g1-sonic-wbc
```

Open the `ControlCoordinator` module panel in Spatial Desktop. Its RPC forms
provide `list_tasks`, `describe_task`, `task_invoke` and `set_estop`.
For `task_invoke`, set `task_name` to `sonic`, `method` to one of the commands
below, and `kwargs` to `{}` unless supplying command arguments.
Spatial Desktop can pin a filled-in RPC form to Control → ACTIONS.
These are generic RPC controls; Spatial Desktop does not yet have a dedicated
SONIC activation or telemetry panel. The separate Controller app is not required.

| Control | Operation |
| --- | --- |
| Inspect | `task_invoke("sonic", "status")` reports activation, faults, feedback age and policy timing. |
| Activate | `task_invoke("sonic", "activate")`: fresh joint/IMU feedback, clock checks on hardware, then the measured-pose ramp into live balancing. Simulation already activates automatically. |
| Stop motion | `MovementManager.stop_motion()` cancels navigation; `task_invoke("sonic", "stop_motion")` clears velocity, clips and operator references. Balancing continues. |
| Deactivate | `task_invoke("sonic", "disarm")` stops balancing and holds the measured pose. This is not a safe standing mode for an unsupported humanoid. |
| Damping stop | `set_estop(estopped=True)` for both real and simulated connections. Latched until restart. This is software damping, not a power disconnect. |

In Control → DRIVE, select `MovementManager.tele_cmd_vel`. Spatial Desktop's
ARMED switch enables UI input; it does not activate the SONIC task.
Inspect task status before driving. There is no SONIC-specific status gate in
Spatial Desktop's generic drive controls.
Motor watchdogs remain in the robot stack; the browser is not a safety controller.
`dry_run` still holds the prepared robot pose and is not a no-motor-output mode.

Start in simulation. Hardware testing requires the existing SONIC setup, gantry
support, an operator and exclusive ownership of the motor command interface.
Control runs through ControlCoordinator. This stack has no dependency on Sim2 or a native Pico service.

## Third-person view

The simulator renders cameras and raycasts in a separate sensing thread, using a private
state snapshot. Physics does not wait for image rendering. Inspect the simulator's
`timing()` RPC for physics rate and sim/wall-time ratio, and the SONIC task's
`status()` for policy timing and feedback age. These diagnostics do not certify
stability or replace the robot-side feedback and command watchdogs.

Add `--mujocosimmodule.enable-observer true` after the blueprint name to publish
an operator-only `observer_image` stream. Open it as a camera screen in Spatial
Desktop; open `color_image` as another screen for the head view.
The observer follows the floating base from outside at 10 Hz and renders RGB
only. It has no camera calibration or TF and must not be used as robot perception.
Disable it when measuring control timing without viewer overhead.

```bash
uv run --no-sync dimos --simulation mujoco --transport zenoh \
  run unitree-g1-sonic-wbc \
  --mujocosimmodule.enable-color true \
  --mujocosimmodule.camera-name head_color \
  --mujocosimmodule.fps 10 \
  --mujocosimmodule.enable-observer true
```
