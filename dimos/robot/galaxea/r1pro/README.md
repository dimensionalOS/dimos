# Galaxea R1 Pro

18-DOF upper body (torso 4 + arm 7 + arm 7) over ROS 2 / FastDDS, holonomic
chassis, head stereo + wrist cameras, chassis lidar, 2 IMUs.

See the [teleoperation backend and frontend integration contract](/docs/development/r1pro-teleop-backend.md) for shared speed limits, episode RPCs, and policy-ready recording.

## Robot-side setup

Everything in this section runs **on the robot's onboard computer**, over ssh,
not on your workstation. The paths below are the robot's, and are the same on
every R1 Pro.

`galaxea-dimos` is Galaxea's own ROS 2 driver with local bug fixes applied; it
is not part of dimos. `R1ProConnection` boots it, when it is not running, with
[`vendor_setup.sh`](/dimos/robot/galaxea/r1pro/vendor_setup.sh): the standalone stack
(no `moca_adapter`, chassis gatekeeper on-robot) without the vendor head camera,
wrist camera and Livox drivers. HDAS brings up CAN FD itself, so `~/canfd.sh` is not
needed. Pick a vendor profile instead with
`--r1proconnection.vendor-profile ATCStandard/R1PROVRTeleop`.

**Wrist cameras.** dimos reads both wrist D405s' colour straight off V4L2
(`r1pro_control`), 640x480 JPEG at 30 fps on `wrist_{left,right}_color`. Galaxea's
wrist driver opens colour and depth on both at 1280x720, more than their shared USB
controller carries, so every stream stalls. If a vendor profile or a reboot started
it (`start_realsense_camera_r1pro.sh` in the `hdas` tmux session), stop it with Ctrl-C
in that pane; until then the wrist cameras log and retry.

## Environment

- `ROS_DOMAIN_ID=1` (new-gen V2.3.0), `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.
- ROS 2 Humble ships `rclpy` built for CPython 3.10, so the venv must use the
  robot's system interpreter. `.python-version` says 3.14, so pass `--python`
  explicitly rather than relying on direnv:

  ```bash
  uv sync --python /usr/bin/python3.10 --python-preference only-system \
          --no-default-groups --extra base --extra manipulation --extra cpu
  uv pip install python-socketio         # runtime dep of the viewer, only declared in the lint group
  ```

  `--all-extras` does not work on the robot's arm64 board: the `scene` extra
  needs `usd-core` (x86_64/macOS wheels only) and `mapping` needs
  `gtsam-extended` (arm64 Linux wheels start at cp311). `mapping` is also
  reachable through `unitree` and `all`, so excluding it by name is not enough.
- The planning model fetches the vendor URDF from the pinned upstream repo.

## Blueprints

```bash
dimos run r1pro-coordinator      # the base: connection, head cameras, Mid-360 + Point-LIO, viewer
dimos run r1pro-nav              # base + head depth + 3D ray-traced map + MLS planner (click a goal)
dimos run r1pro-manipulation     # dual-arm planning (experimental)
dimos run r1pro-planar-preview   # planar-base planning preview on mock hardware
dimos run r1pro-vr-teleop        # Quest VR: both arms + torso, safe fake backend
```

`r1pro-coordinator` is the one standard R1 blueprint: `R1ProConnection` (chassis
`cmd_vel`, joints, grippers, wheel odometry; it boots the vendor stack if it
is not already running), the head and wrist cameras (V4L2), and our
Mid-360 driver into Point-LIO. `r1pro-nav` builds on the same pieces.

## Control path

`R1ProConnection` is a connection module: the coordinator talks to it
directly, with no transport adapters in between. `position_command` carries
all 18 upper-body joints' targets (rad, `r1pro/<joint>`, positions only;
the vendor tracker's speed is a tracking-speed cap, not a velocity command),
`velocity_command` carries a velocity-only `JointState` for body resources
`r1pro/base_forward`, `r1pro/base_lateral`, `r1pro/base_turn` (bounded by
±1/±1 m/s and ±2 rad/s, rejected rather than clipped). These are actuator
rates, not planar generalized coordinates. Upper-body planning and the
geometric `R1PRO_PLANAR_BASE` helper retain their ordinary position semantics.

Chassis speeds flow `/cmd_vel` → coordinator `twist_command` → the registered
`twist_velocity` task `vel_chassis` → ordinary joint arbitration →
`r1pro_velocity_command`. Explicit axes are `linear.x`, `linear.y`, `angular.z`.
The native body command reaches the SDK unchanged, with no yaw read, frame
roundtrip, or odometry prerequisite. The 0.2 s operator-input timeout remains.

**Measured feedback.** The deployed `/motion_control/chassis_speed`
(`geometry_msgs/TwistStamped`) input is unchanged. Every valid measured sample,
including the first, publishes native body rates on `joint_state` in `base_link`,
with no positions. Only valid subsequent intervals integrate local wheel
odometry on the separate `odometry` (`nav_msgs/Odometry`) port. Its pose is in
`odom`, its twist in `base_link`; pose, twist and optional `odom`/TF outputs
retain the actual sample timestamp. This is relative dead reckoning, not map
localization, and never integrates commands.

Source timestamp validation (0.2 s age limit) remains. Invalid samples clear
the integration time anchor; backwards/duplicate timestamps and gaps over 1 s
rebase it without inventing motion or resetting accumulated pose. These
odometry checks do not gate native body writes. Arms, sensors and deadman
lifecycle remain unchanged. Hardware timing/accuracy are not validated here.

**Deadman.** While the coordinator runs it sends a complete command every
tick, so the deadman stays quiet. When commands stop, estop, or the
coordinator going down, `R1ProConnection` halts within
`deadman_timeout_s` (0.1 s): the chassis is told zero speed once and the
arms are held where they were last measured. Stale feedback
(`reading_timeout_s`, 0.2 s) also stops commands until fresh readings
return. After clearing software E-stop,
fresh operator velocity input is required; pre-stop intent is not replayed.

**Grippers.** Each jaw (`r1pro/left_gripper`, `r1pro/right_gripper`) is an
ordinary position joint in metres over the vendor's 0–100 mm range. Each uses
the unchanged gripper task and a separate input binding. Both measured jaw
positions are required for initial coordinator readiness. The R1Pro connection
owns feedback/fault checks, millimetre conversion and duplicate suppression;
an initial hold at the measured opening does not issue a vendor target.
Stale or faulted feedback blocks vendor writes. An interrupted target is not
replayed merely because feedback returns; replace it with a different target.
The generic task's readback remains its last measurement, not a freshness signal.

**Stop is not a cancel.** `stop()`/`halt()` and the deadman only stop *us*
from sending new targets. They are not a vendor cancel and not a physical
E-stop: a jaw target the vendor controller already accepted keeps executing
on the vendor side, and we have no verified way to recall it. The safety
guarantee ends at "we never re-send an interrupted intent" — not at "the
jaw stops moving". For a real emergency stop use the robot's own E-stop
hardware.

## Point-LIO and head depth

`base_link` is placed by Point-LIO on the chassis Mid-360, not by wheel odometry.
The connection still publishes wheel odometry on `odometry`, just not on tf.
`r1pro-manipulation` builds on `r1pro_control` alone and keeps wheel odometry on tf.
`r1pro-nav` adds a dense cloud from the left head camera: Depth Anything,
calibrated per pixel to the last few seconds of Point-LIO scans (`Depth2DepthCloud`).
The Mid-360 driver, Point-LIO and the head depth are native binaries built on
first run, so `cargo` (and on an Orin, `nvcc` for CUDA) must be on the path.

**Transport.** The blueprints run on zenoh. On LCM, the vendor's
`realsense2_camera` holds LCM's default port, so set
`LCM_DEFAULT_URL=udpm://239.255.76.67:7767?ttl=0`.

**Other vendor profiles.** With a `--r1proconnection.vendor-profile` that starts
the vendor head camera and Livox drivers, the head cameras retry until the device
is free and our Mid-360 driver competes with the vendor's for the sensor.

The lidar and host addresses are `R1PRO_CHASSIS_LIDAR_IP` /
`R1PRO_CHASSIS_LIDAR_HOST_IP` in `config.py` (`--mid360.lidar_ip` /
`--mid360.host_ip` override them).

### Offline JoyLo arm comparison

From the DimOS checkout, run the following with the R1 Pro simulation dependencies installed.
The replay reads the 2025 URDF, uses MuJoCo arm inertias with the torso fixed,
and runs the JoyLo leader logic, selected control task, command transport encoding
and simulated servo in one process. Supply `--urdf PATH` to use a local copy.

```bash
python -m dimos.robot.galaxea.r1pro.sim.compare_joylo --plot joylo-comparison.pdf
```

Both elbows follow a scripted 0.5 Hz motion before a 1 Nm external torque is
applied for one second. The position runs use the same trajectory tracker with
spring/damper settings of 180/12 and 45/6 in SI units. The impedance run uses
45/6, a 2 Nm spring cap and the task's signed target velocity. Its arm commands
go directly to the simulated motor. Reported lag is the phase delay at 0.5 Hz;
a negative value means the simulated elbow leads at that frequency.
The test uses simulated gravity compensation, no payload and no contact geometry.

With the scene from the R1 Pro sim2 setup, `r1pro-joylo-impedance-sim2`
accepts scripted input on `JoyloSimInput.send` in its own Zenoh domain.
