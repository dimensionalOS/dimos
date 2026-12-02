# R1 Pro teleoperation on hardware

Branch: `pim/feat/r1pro-teleop`.

This is the hardware and shared teleop layer extracted from
`pim/feat/r1pro-joylo-sim2`. It retains Pim's work and Mustafa's continuation,
including their original commits. Simulation is a separate layer on
`pim/feat/r1pro-joylo-sim2`; that branch depends on this one. See the
[simulation launch guide](/docs/development/r1pro-joylo-sim2.md) when using that extension.

## What belongs here

- OpenArm Feetech leaders and macOS/Linux Joy-Con input.
- WebXR arm calibration, retargeting, source selection and home behavior.
- Shared coordinator motion limits and command arbitration for all input methods.
- The physical R1 connection, head/wrist streams and distributed host placement.
- Rust recording, episode controls and dataset export/validation.
- Robot model serving and joint transforms used by the real-hardware viewer.

The hardware branch has no `dimos/sim2` runtime, R1 simulation adapter,
office/tote scene, MuJoCo camera renderer or Unreal renderer. Shared USD model
serving stays here because the real-hardware viewer also uses it; it does not
run physics or render sensor images. Spatial Desktop is a separate app/package.

## Launch

Use the existing DimOS Hosts: the robot host must match the `r1pro` tag;
the operator laptop hosts the leaders, Joy-Cons and robot model server.
The hardware blueprint needs the installed vendor robot assets under
`CACHE_DIR/r1pro-hardware/mobiman/urdf/R1_PRO` on the operator laptop, plus the
normal R1/ROS/native camera setup on the robot. These machine assets are not
bundled in this branch.

| Run | Blueprint |
|---|---|
| Teleop without recording | `r1pro-openarm-joylo-real` |
| Teleop with recording | `r1pro-openarm-joylo-collect` |

```bash skip
dimos run r1pro-openarm-joylo-real \
  --r1proleaderconnection.left-serial-port <left-feetech-port> \
  --r1proleaderconnection.right-serial-port <right-feetech-port>
```

For collection, use the same input options with `r1pro-openarm-joylo-collect`,
plus `--recorder.recording <new-robot-side-folder>` and `--episodes.task "<task>"`.
The external laptop camera is also captured; configure its device with
`--r1proexternalcamera.device`. The recorder runs beside robot control and
cameras; the recording directory belongs to the robot host.

The operator's dependency extras are `web`, `planning`, `leader-teleop`,
`joycon-teleop` and `scene` (USD model serving). The hardware layer does not add
MuJoCo 4/Filament, Ruckig or Unreal requirements to those extras. Use the frozen
lockfile. Platform dependencies such as ROS and native camera executables still
need their normal installation.

## Controls and backend contract

The combined run starts with leader input selected. Right Joy-Con X toggles
leader tracking; source changes and longer input outages require fresh enable.
`R1ProJoylo.status()` exposes input age and pause reasons.
`ControlCoordinator.select_teleop_source("webxr")` selects headset controls;
`select_teleop_source("leader")` returns to leaders.

Arm tracking starts at 1.5 rad/s with a 2.0 rad/s ceiling. Limits belong to the
coordinator and apply to every input method. Recording observes dispatched
commands and measured feedback. Recording availability does not imply an episode
is active: use the `episodes` RPCs to start, save or discard takes.

See [the backend contract](/docs/development/r1pro-teleop-backend.md) for RPCs,
calibration, controls, camera shapes, recording contents and dataset export.

## Review status

The split preserves the original integration history and its shared main base
(`27fef1a81c`, November 24). It is not a claim that all shared control/model
changes have merged upstream: the USD model-serving changes and the pinned
`dimos-lcm` joint-command contract remain explicit dependencies. Focused software
checks do not establish sustained hardware latency or camera reliability.

The other independent R1 experiments are `pim/feat/r1pro-front-lidar-nav`
(custom mounted LiDAR) and `pim/feat/r1pro-lingbot-nav` (factory LiDAR plus
camera depth). Neither is part of this teleop launch.
