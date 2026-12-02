# OpenArm + Joy-Con control of R1 Pro in sim2

Handoff branch: `pim/feat/r1pro-joylo-sim2`. It includes the full history from
`fix/r1pro-teleop-checkpoint-20261124`, including Mustafa's recording, leader-read
and speed changes. Use this branch for the combined leader/WebXR hardware and
simulation work. It still carries the unmerged sim2 dependencies; it has not been
ported onto December 1 main. Spatial Desktop is a separate app/package.

The other R1 handoff branches are `pim/feat/r1pro-front-lidar-nav` for the taped
LiDAR experiment and `pim/feat/r1pro-lingbot-nav` for factory LiDAR plus LingBot
camera depth. Neither navigation experiment is part of this teleop launch.

This integration uses the existing seven-motor Feetech OpenArm leaders, with
a Nintendo Joy-Con attached to each leader. It does not require the pending
Dynamixel hardware. The first follower is R1 Pro in MuJoCo through sim2;
the hardware blueprint below connects the same operator inputs to vendor ROS.

## Hardware, collection and simulation

| Run | Blueprint | The robot behind it |
| --- | --- | --- |
| Hardware | `r1pro-openarm-joylo-real` | CC's ROS connection and the head and wrist cameras, hosted on the robot |
| Hardware, recorded | `r1pro-openarm-joylo-collect` | The same, plus the recorder on the robot and the laptop's external camera |
| Simulation | `r1pro-openarm-joylo-sim2` | A sim2 world (the SF555 office unless another scene is named) and MuJoCo cameras on the hardware's streams |

All three use the same composition (`blueprints/teleop/r1pro_joylo_inputs.py`): the
operator devices, the headset page, JoyLo, `R1ProTeleopCoordinator` with its
tasks, with optional hardware recording and episode control. Stream names, message types
and RPCs are the same, so an app or a dataset tool needs no simulation
case. `test_simulation_is_the_hardware_stack_on_a_simulated_robot` holds this.
The wrist cameras differ in size: 640x480 on the robot, 1280x720 in simulation.
`r1pro-openarm-joylo-real` includes neither the recorder nor episode monitor and
needs no recording options. `r1pro-openarm-joylo-collect` and the simulation
require `--recorder.recording <new folder>` and `--episodes.task "<task>"`; see
[the backend contract](/docs/development/r1pro-teleop-backend.md). On hardware the
folder is on the robot, where the recorder runs. Besides joint state, cameras and
commands, the hardware recording holds the leader readings (`leader_readings`),
the Joy-Con samples (`joycon_sample`), JoyLo's joint command
(`leader_joint_command`) and the laptop's external camera (`external_color`,
640x480 JPEG; the device is `--r1proexternalcamera.device`).

The simulation differs in four declared ways: its own tracking rates
(1.5 rad/s arms, 0.5 rad/s torso), unfiltered leader readings, the sim2 robot
model, and leaders that are optional. With no leader serial port the leader
arms are not read, JoyLo stays paused, and the headset or a browser can drive. Hardware still fails at launch
without a leader port.

`r1pro-joylo-real` and `teleop-openarm-r1pro-joylo` remain as the two halves of
the earlier two-host hardware launch (robot control only, and operator devices
only). They add nothing that `r1pro-openarm-joylo-real` lacks.

## Another scene

The simulation takes its scene as a launch option. A scene is one USD file with
the robot in it:

```bash
dimos run r1pro-openarm-joylo-sim2 --usdmanager.model ~/kitchen-r1.usda \
  --recorder.recording <new-session-folder> --episodes.task "<task>"
```

Two commands make such a file from any MuJoCo (MJCF) environment, for example a
scene directory of the PimSim starter pack. Neither is specific to this robot:

```bash
# The environment as a USD scene with no robot in it, and a free place to stand.
python -m dimos.sim2.scenes.mjcf ~/pimsim-starter/libero-kitchen-scene-1 \
  --output ~/scenes/libero-kitchen-1 --near 0 0
# The robot of a sim2 blueprint, taken out of its own scene and put in that one.
python -m dimos.sim2.scenes.compose --blueprint r1pro-openarm-joylo-sim2 \
  --environment ~/scenes/libero-kitchen-1/scene.usda --place -1.0 0 0 \
  --output ~/kitchen-r1.usda
```

Each takes a few seconds. `mjcf.py` reads the compiled MuJoCo model: what is
welded to the world becomes fixed parts, and each free object or jointed piece of
furniture its own component, with the masses, joints, joint damping and contact
masks MuJoCo simulates. Textures do not carry over (a textured surface keeps its
mean color), nor do lights, actuators, sensors and joints other than one free,
hinge or slide joint per body; the command reports what it welded or left out.
`compose.py` needs nothing stated for a robot: the blueprint names its scene and
the joints its simulation drives, and the part of the scene that holds those
joints is the robot. Spatial Desktop runs both from its Scenes panel.

The cameras render with MuJoCo, which draws any scene. The four color cameras
and the three depth cameras each have a rendering worker: in a live run in a
small scene on an M4 Max the color held 30 Hz at the robot's sizes beside the
5 Hz depth. Unreal (`sim.office.office_renderer`) draws the office with its
materials but ran three views at 3.4 to 3.8 Hz on that machine; to use it, pass
it as the `renderer` of a `CameraRenderModule` in `r1pro_joylo.py`.

## Real hardware spatial view

`r1pro-openarm-joylo-real` is one distributed run: the robot hosts control,
native head capture and calibrated stereo depth; the operator Mac hosts
leaders/Joy-Cons and the installed vendor robot model. The depth processing comes
from the earlier `r1pro-spatial` work (`ef8a0548fa`). LiDAR acquisition, Point-LIO
and voxel mapping are omitted from this teleop run. No Rerun viewer is launched.

A camera has one color stream, its own: `head_left_color`, `head_right_color`,
`wrist_left_color` and `wrist_right_color`. These forward the cameras' existing
JPEG frames at acquisition rate (30 Hz), with latest-frame delivery and no
decode/resize/re-encode on the robot. The operator's camera screens show them
and, when explicitly included, the recorder keeps `head_left_color`, `wrist_left_color` and
`wrist_right_color`.

`R1SpatialSensors` adds depth, and no color. The head cameras have a single
capture owner: it pairs their compressed images by acquisition time, rectifies
using the robot's `/opt/galaxea/body/stereo.yaml`, and publishes 480-pixel-wide
metric depth at a nominal 5 Hz. For each wrist it publishes the vendor's aligned
depth, undistorted. Results older than 0.5 seconds are discarded. A depth stream
has the name of its camera: `head_left_depth` with its intrinsics
`head_left_info`, and `wrist_left_depth`/`wrist_left_info` and the same on the
right. Every depth image is an ideal pinhole image. The module also publishes
the wrist color cameras' own calibration (`wrist_left_color_info`,
`wrist_right_color_info`), which their driver gives to ROS only.
`R1SpatialSensors.get_status()` reports counts and capture ages.

The Desktop's generic RGB-D layer makes the textured depth surface: it pairs a
depth stream with the color stream of the same camera by name, and looks each
point of the surface up in that camera's picture, from where the camera stands
(tf) and through its lens (`*_color_info`: intrinsics and distortion). The
color is the camera's newest frame, so it can be up to one depth period ahead
of the surface.

`UsdManager` uses upstream `JointTf` for measured hardware transforms. Simulation
body poses are published separately by `SimTfModule`; the model manager has no
simulation observation port. The file server retains Desktop's `*.urdf` discovery
compatibility alongside upstream USD scene serving and referenced assets.
The connection's wheel odometry supplies the robot's base transform.

Control samples use best-effort delivery with interactive-high priority, ahead
of image traffic. Run namespace assignment must preserve these publisher QoS
settings. Compressed camera streams also drop under congestion rather than
queueing obsolete frames. JoyLo runs in a dedicated worker. The 250 ms input
watchdog holds motion; a brief transport gap can recover automatically within
one second of the last fresh input. Longer outages and missing controllers
require explicit X re-enable.

Enable `dimos host config compression=true` on both the robot and operator Host,
then restart the Hosts before launching this run. This negotiates Zenoh's existing
lossless link compression before camera data crosses Wi-Fi. Browser depth
compression alone happens too late when Desktop runs on the operator machine.
Topic types, full wrist resolution, depth values and calibration are unchanged;
local native camera sessions do not need rebuilding. A live 1280×720 wrist float
depth sample compressed from 3.69 MB to 0.44 MB in 7 ms on the robot, with identical
bytes after decompression. Compression ratio depends on the scene.

JoyLo merges arm and gripper feedback synchronously by joint, before any
latest-message mailbox. Those partial packets share a topic and must not replace
one another. Original timestamps still determine freshness; `status()` exposes
per-joint feedback ages and pause logs identify stale joints.

Wrist depth subscribes to the installed ROS camera drivers. It needs the physical
RealSense cameras to enumerate on USB. Frames use the installed vendor model's
case-sensitive `{left,right}_D405_link` names. No RealSense USB devices were
detected on 2026-11-12; adding subscriptions alone cannot restore those cameras.
Wrist depth alignment must be checked against the real scene once connected.

## Dependency and review structure

The integration branch preserves CC's and Krishna's original commits through
merges, with the robot-specific adapter and profile added above them:

| Layer | Pinned source | Role |
|---|---|---|
| Current main | `8389c26677`, including #5016 and the Python 3.14 default | Joint/interface routing and connection ownership |
| CC's R1 Pro stack | `3920bf8b1d0517476be8aaa891dac2075a1469e6`, #5017 + #5019 | R1 joint declarations, limits, base and canonical grippers |
| Krishna's input stack | `1807177e1b` (#5182, includes #5177 at `dea80002b1`); Joy-Con #5198 at `cedc04d1f2` | Current Feetech connections plus the portable Joy-Con backend |
| Jeff's USD stack | `18743a447c`, #5111 | USD utilities, scene serving, joint transforms and asset ownership |
| Current sim2 stack | `219fd37d9a` (#5033–#5041; physics #5035, shared cameras #5038) | USD scenes, independent physics, bounded sensor workers and shared rendering |
| Existing R1 Pro sim work | `47713be18a` | Reused committed `sim/model.py`, `config.py`, `control.py`, tests and scene collision exclusions |

The R1 sim files are ported from that committed snapshot; uncommitted work in
the existing sim worktrees is not part of this branch. Its older control and VR
integration are not prerequisites. The model uses a separate
`~/.cache/dimos/sim2/r1pro-joylo-2025/` directory.

This is a draft integration branch targeting main. Before making a small
mergeable feature PR, land the CC, Krishna and sim2 dependencies, then carry
the JoyLo-specific commits onto their merged versions. The inherited sim2
`dimos-lcm` Git pin remains necessary for its simulation message types.

## Control path

```text
OpenArm Feetech encoders -> R1ProLeaderConnection -> raw leader joints --+
Joy-Con L + R -> Krishna JoyConTeleopModule -> full buttons/sticks/presence --+
                                                                          |
                                                               R1ProJoylo profile
                                                                          |
                                                    CC ControlCoordinator tasks
                                                                          |
                                                          R1ProSimConnection
                                                                          |
                                                         R1ProSimControl -> sim2
```

The full Joy-Con message is versioned `sensor_msgs.Joy`, including presence
bits and all printed button labels. The generic reader's existing command
outputs are disabled only in this profile so there is one writer for base,
jaws and arm authority. Its defaults remain compatible with Krishna's OpenArm
blueprints.

`R1ProLeaderConnection` specializes upstream's Feetech connection with seven
motors per arm, no trigger servos, and unsmoothed leader readings. JoyLo owns
input timeouts, discontinuity stopping and absolute-target authority. The old
`dimos.teleop.leader` implementation and its optional jump-guard workaround are
removed. The calibration JSON format and checked per-motor flips are unchanged.

The Feetech reader reports calibrated angles in [-pi, pi]. The JoyLo blueprint
sets `leader_angle_period=2*pi` so successive samples are unwrapped before
absolute targeting and jump detection. A captured joint-3 crossing from -3.13392275 to
+pi was only -0.0076699 rad of physical movement, but previously triggered the
0.75 rad jump guard as a +6.2755 rad discontinuity. Input gaps over 250 ms still
hold motion; brief gaps recover on fresh input, while sustained outages require
re-enabling. Recovery preserves the nearest continuous angle
branch instead of resetting it. A single-turn encoder cannot resolve extra full
turns made while input is missing.
`R1ProJoylo.status()` exposes `recovering` and `hold_count` for temporary holds,
and retains `pause_count` and `last_pause_reason` for latched pauses. Latched
pauses are logged with input ages. Real jumps
include the offending joint and delta in the reason.

Separate observed input faults remain hardware/transport issues: the Feetech
SDK decodes motor status bit 1 as an input-voltage error and communication -6
as no reply. Those samples are rejected, not silently accepted. HID report loss
also correctly pauses following; wrap handling does not disable either guard.


The coordinator owns one trajectory task covering both arms and torso, two
gripper tasks and one base velocity task. The sim connection uses CC's same
joint/interface declarations. It converts canonical 0–0.1 m jaw opening into
the simulated fingers' 0–0.100 m aperture, and converts measured world-frame
base velocity into body-frame feedback. The servo handles the physical wheel
steering and wheel speeds.

## R1 Pro JoyLo controls

The layout follows the seven-joint R1 Pro implementation in
[BEHAVIOR-1K JoyLo at b544acbbb76b](https://github.com/StanfordVL/BEHAVIOR-1K/tree/b544acbbb76b/joylo).
The [older JoyLo overview](https://behavior-robot-suite.github.io/docs/sections/joylo/overview.html)
describes the earlier system; its six-joint mappings should not be substituted
for the R1 Pro profile.

| Control | Effect |
|---|---|
| Release, then press X | Toggle following the fixed calibrated leader joint positions on/off |
| Home | Pause all following and zero base velocity |
| Minus / plus | Toggle the left / right arm lock |
| Hold L / R | Hold the corresponding three wrist joints |
| ZL / ZR | Toggle the corresponding jaw open/closed |
| Left stick | Body-frame forward/back and lateral motion |
| Left stick click | Double the base speed |
| Right stick horizontal | Base yaw |
| Right stick vertical | Torso pitch trim |
| Right stick click | Suppress yaw and pitch, matching the pinned reference implementation |
| D-pad up / down | Raise / lower the folding torso while preserving upper pitch |

Locks hold follower targets in software. They do not energize the Feetech
leaders or reproduce Dynamixel torque locks/haptics. Unlocking resumes movement
toward the same absolute leader targets, at the configured rate. Enabling,
pausing, input recovery and unlocking never change the calibration or create
a new joint offset. The follower starts its catch-up motion from measured
feedback; it does not treat that feedback as the leader's new zero.

The leaders are not kinematic twins of R1 Pro: corresponding calibrated joint
angles map directly to follower joint targets. Saved encoder zeros and signs
determine that mapping. Joint limits, coupled wrist limits and finite motion
rates still apply; this is not Cartesian retargeting or IK.
`R1ProJoylo.status()` exposes calibrated leader angles, outgoing arm targets,
measured arm feedback, locked joints and URDF limit clipping. Coupled wrist
clipping happens separately in the downstream servo.

In the two-arm profile, both seven-joint leaders, both Joy-Cons and robot feedback must be fresh.
Loss of fresh input for 250 ms holds motion. If all inputs recover within
`input_recovery_timeout_s` (one second from the last fresh input), tracking
resumes from current inputs without another X press. During the gap the base
command is zero and arms hold measured positions; stale robot feedback emits
no new arm target. Held gripper/lock buttons are not replayed as new presses.
Missing controllers, malformed input, Home/manual pause, and longer outages
clear enable intent: release and press X again. Input timestamps reject queued
old commands, so synchronize clocks when using two machines. A leader jump
over 0.75 rad also requires re-engagement. Initial arm targets and jaw openings
come from measured feedback, with no automatic home movement.

The base defaults to 0.1 m/s (0.2 with boost), yaw to 0.25 rad/s, arms to
1.5 rad/s and torso joints to 0.5 rad/s in the simulation blueprints. The
generic profile retains conservative 0.25/0.15 rad/s hardware defaults. A/B/Y, capture and rail buttons
do not start/save/discard episodes in this profile. Recording workflow remains follow-up work. The physical robot binding is described below.


## Headset hands with the Joy-Cons

Without the leader arms, a headset that tracks hands can move the arms: the
operator holds a Joy-Con in each hand, and the arms follow the hands. This is
the coordinator's third arm source, `hands`, beside `leader` (the leader arms)
and `webxr` (a headset's tracked controllers).

Spatial Desktop selects it: ENABLE HEADSET ARMS in a headset that shows hands
and no controllers calls `select_teleop_source("hands")` and sends each wrist's
pose and the head's pose (`webxr_head`). The headset module turns the wrist
poses into the robot's axes as it does for controllers. JoyLo takes them in
place of leader angles and gives the headset arm task a target for each
gripper; the leader arms are not needed.

Each gripper goes to where its hand is: as far from the robot's eyes (the point
between the head cameras) as the hand is from the operator's eyes, and turned
as the hand is. The gripper points where the fingers point, and its jaws close
across the palm. The operator's eyes and heading are taken once, at the enable
press, so a head that moves afterwards moves nothing. This is not the clutch of
the headset's controllers, where an arm moves by as much as the controller
does from wherever both were: a hand has no such start, and with a clutch the
arm's place drifts from the hand's at every new start.

The target is in the base link of the arm task's model (`BASE_FRAME`). The task
follows a pose in that frame as given; that model has the legs straight at all
times, so a target is a place on the upper body and goes with the torso.

Every Joy-Con function stays with JoyLo:

| Control | Effect with the hands |
|---|---|
| Release, then press X | Toggle hand tracking on/off; when enabled, each arm goes to its hand at the arm speed limit |
| Home | Pause all following and zero base velocity |
| Minus / plus | Lock the left / right arm where it is; again, it goes to its hand |
| Hold L / R | Hold that hand's orientation; its position still follows |
| ZL / ZR | Toggle the corresponding jaw |
| Left stick, right stick horizontal | Base translation and yaw, as with the leaders |
| D-pad up / down | Raise / lower the torso, preserving upper-body pitch |
| Right stick vertical (without click) | Torso pitch trim, as with the leaders |

Press X while you stand and look as you will work: where your eyes are and the
way you face then is what the hands are measured from. Press Home and X again
after you move. Hand IK controls only the 14 arm joints; torso height and pitch
use the same JoyLo joint targets as the leader arms. A fixed soft shoulder/elbow
posture cost favors the home posture while the wrists remain free. A hand that is not tracked for 250 ms
holds motion; it resumes within one second at the same place, and after that
needs X again. A hand that jumps 0.2 m between two samples stops following.
`R1ProJoylo.status()` reports `arm_source` and the ages of `hands` and `head`.

The Joy-Cons can be paired to the headset in place of this host. The headset's
browser then gives the pair to the page as one gamepad in the W3C standard
layout, and the page sends it as it is on `webxr_gamepad` while the hands are
selected. `headset_gamepad.py` gives each button the Joy-Con label at its place
(button 3, the top one of the right four, is X; 16 is Home), and JoyLo takes
that pair for a side on which this host reads no Joy-Con. A hand that points at
a panel keeps its trigger and stick for the panel: the page sends them at rest.
A late pad holds motion as any late input does; `status()` names each side's
`joycon_source`. Checked with unit tests and with messages the page encoded;
not checked on a headset: whether its browser gives the pair, with these
places, and with a Home button, is not known.

Hand mode uses JoyLo's coordinated torso step, including joint 3 compensation
when raising/lowering. Hand targets ride with the measured upper body, so
lowering, tilting or turning the torso does not make the arms compensate against
the chassis. Arm IK uses measured torso angles but cannot command those joints.
Lowering follows the reachable linkage geometry and joint limits, without the
old 0.45 m height floor. At fixed fore/aft reach and level pitch, the 2025 model
reaches about 0.198 m linkage height before torso joint 3 reaches its lower limit
(about 0.50 m of travel from upright). Other tilt/reach poses have different limits.

Checked in the simulation with injected head and wrist poses and Joy-Con
samples: at the enable press both grippers went to the hands' places (within
0.5 cm), a moved and a turned hand were followed (within 0.7 cm and 1 degree),
a moved head changed nothing, a short hand loss resumed at the same place, and
an operator who turned 90 degrees and enabled again got the same places. Also:
arm lock, jaw toggle, base drive, pause. On a Vision Pro the source was selected
and followed with the earlier clutch rule; this rule is not yet checked on a
headset, and nothing is checked on the robot.

## Physical R1 Pro

`r1pro-joylo-real` runs CC's `R1ProConnection`, the JoyLo profile and the
coordinator on the robot. `teleop-openarm-r1pro-joylo` runs the same calibrated
OpenArm/Joy-Con inputs on the Mac. Neither requires simulator assets or launches
a viewer. The robot uses ROS 2 Humble and its existing Python 3.10 environment:

```bash
uv sync --inexact --frozen --python /usr/bin/python3.10 \
  --python-preference only-system --no-default-groups --extra planning
source /opt/ros/humble/setup.bash
# Match ROS_DOMAIN_ID and discovery settings to the installed vendor stack.
dimos --robot-ip 127.0.0.1 --zenoh-mode client --zenoh-domain r1pro-joylo-real \
  run r1pro-joylo-real
```

Start/check the existing Galaxea HDAS and mobiman stack explicitly first:
this blueprint sets `boot_vendor_stack=False` and does not install or select
WIM. Use the two-host router instructions below, with domain
`r1pro-joylo-real` on both hosts and the robot's reachable IP on the Mac.
The operator launch needs both serial ports and the existing calibration root.

The profile starts paused, captures measured joint positions, and requires a
fresh X press to follow the leaders. Home pauses JoyLo. It uses 0.75 rad/s arm
and 0.3 rad/s torso target slews, a 1.0 rad/s vendor tracking cap, and the same
stick/gripper controls as sim. `r1pro-openarm-joylo-real` and
`r1pro-openarm-joylo-collect` use 1.5 rad/s arm slews (ceiling 2.0 rad/s), the
same torso slews, a 2.0 rad/s vendor tracking cap and a 10 Hz low-pass on the
leader readings. `--controlcoordinator.arm-rate 0.75
--controlcoordinator.arm-ceiling 1.0 --r1proconnection.tracking-speed 1.0
--r1proleaderconnection.filter-cutoff-hz null` gives them the values above.
Joy-Con translation starts at 0.3 m/s (0.6 with boost), and yaw at 0.6 rad/s.
The configured torso lengths are 0.40/0.30 m for this robot's installed R1 Pro description. CC's
control model supplies the joint limits; no model-based IK or dynamics runs
in this hardware blueprint. Check the variant before using it on another robot.

Spatial Desktop DRIVE publishes to `cmd_vel`; JoyLo writes `joylo_cmd_vel`.
Separate coordinator tasks arbitrate these sources, so JoyLo's 100 Hz neutral
commands cannot erase Desktop's commands. Fresh Desktop drive commands have
priority; after 200 ms without one, control returns to JoyLo (zero if its sticks
are centered or its profile is paused). Coordinator E-stop covers both sources.
The DRIVE panel's Shared speed/Shared turn read and update the robot's settings:
browser controls and JoyCons use the same translation and yaw rates. The Joy-Con
stick-click still doubles translation temporarily.

Control SET exposes the same shared drive/turn settings plus arm and torso
tracking rates. `get_motion_speeds` describes their current values, bounds, units
and drive-axis bindings so Desktop needs no robot-specific names. Its matching
`set_motion_speeds` RPC updates JoyLo and the coordinator's joint trajectory slew
limits; browser/RPC joint targets and leader targets obey the same tracking rate.
The numeric inputs `arm_tracking_speed`, `torso_tracking_speed`, `drive_speed` and
`turn_speed` update these same settings. Hardware ceilings are 1.0 rad/s for arm
tracking (2.0 rad/s in `r1pro-openarm-joylo-real` and `-collect`), 0.5 rad/s
for torso tracking, 0.5 m/s drive (1.0 with Joy-Con boost), and 2.0 rad/s
turning. Invalid/nonfinite requests are rejected. Zero freezes that
rate. Settings do not enable motion and last for this run. Desktop reads them on
opening the Control panel, uses acknowledged values for driving, and polls for
changes from other clients while the panel is open.

Hardware upper-body and jaw feedback arrive as separate packets. JoyLo merges
those packets by joint and retains source timestamps; a fresh jaw cannot renew
stale arm feedback. Every required joint must be fresh before engagement.
Keep host clocks synchronized because input timestamps are checked on the robot.
Follow [R1 Pro hardware procedure](/docs/platforms/safety/r1pro.md) for the first
slow, attended trial. Software pause holds targets; the physical E-stop remains
the emergency stop.


## WIM model and controller alignment (2026-11-12)

The recovered WIM source snapshot is **d2594a1**; its distributed controller
binary was built from **235e224**. This integration is a source-guided simulation
change, not deployment or a benchmark of that binary.

Our previous arm path stacked 0.25 rad/s (JoyLo), 0.3 rad/s (coordinator), and
0.5 rad/s (servo) limits. A 90-degree leader move therefore required at least
6.28 seconds. The sim now uses 1.5 rad/s throughout; torso is 0.5 rad/s.
These are simulation tracking settings, not measured hardware maxima. WIM's
`robots/r1pro/r1pro.yaml` limits arm speed to 3/3/3/5/5/5/5 rad/s, and its
`demo-motion-big.yaml` proposes 1.5 rad/s. That demo file is not proof of a
successful physical run.

The public vendor `R1Pro/urdf_r1pro_2025.urdf` at `2e5d31e` matches WIM's
on-robot URDF joint frames, axes, limits and link inertias. We use that model
instead of the 2026 G1Z variant: 0.40/0.30 m torso links, vendor masses/COMs/
inertias, and +/-50 mm finger travel. JoyLo's torso solver and the coordinator's
joint limits use the same selected model. This establishes agreement with their
URDF; physical dimensions still need confirming against our particular robot.

The 2025 mesh package is missing from the vendor URDF repository. Available
arm/torso/chassis/jaw meshes come from the official
[Galaxea simulator at abe7f516](https://github.com/OpenGalaxea/GalaxeaManipSim/tree/abe7f5161eeaa150e6eaffdf443af5df7f23f356/galaxea_sim/assets/r1_pro).
Those visuals/collisions are approximate for chassis revisions; unavailable
head/sensor geometry is explicitly omitted while retaining its inertia and
frames. Contacts use convex mesh hulls and the existing wheel cylinders.
Do not treat camera images or head/sensor collision clearance as validated.

The servo follows WIM's outer-loop structure:

- Three independent Ruckig groups (torso, left, right), updated every 4 ms.
  Acceleration is 1.5 times the speed setting; jerk is 10,000 rad/s^3. Positions
  and velocities go to the simulated PD drive, initialized from measured pose.
- Pinocchio gravity uses measured torso angles and commanded arm angles, with
  the vendor URDF inertias. Sim torso gravity compensation approximates the
  hidden firmware position loop; WIM itself sends no torso feedforward torque.
- The vendor's coupled J6/J7 polynomial bounds are applied, as well as URDF
  limits. Clipping a moving bound resets the trajectory at the bounded state.
- Tiny, already-stationary retargets are normalized to avoid Ruckig's observed
  zero-duration synchronization failure. Other solver failures surface as errors.

WIM's `kp=2`, `kd=25` are raw firmware fields, not MuJoCo SI torque gains. They
are deliberately not copied. Servo gains, reflected inertia, friction/contact
behavior and the gripper/base drive remain approximations. WIM's board emulator
copies targets to feedback; it is not a measured dynamic plant. There is no
identified friction, backlash, actuator latency or closed-loop motor response
in the reviewed runtime model. Real recordings are needed to calibrate those.

A local headless 0.6 rad shoulder step reached 90% in 0.77 s versus 1.22 s with
the old servo, and final static error fell from 0.0473 rad to about 0.000003 rad.
This compares simulated servos, excludes the old 0.25 rad/s JoyLo cap, and is
not a real-robot accuracy measurement. `demo_joylo` exercises the full module
path, including torso height, jaws, chassis, input-loss pause and absolute
pose recovery after moving the leader during two pause/enable cycles.

## Run the simulation check on this Mac

From this branch's checkout:

```bash
uv sync --extra base --extra manipulation --extra cpu --extra sim --all-groups
source .venv/bin/activate
python -m dimos.robot.galaxea.r1pro.sim.model
python -m dimos.robot.galaxea.r1pro.sim.demo_joylo
```

The model command fetches the pinned vendor asset source on first use. The
demo starts real module workers and MuJoCo on an isolated Zenoh domain, sends
synthetic input, asserts measured arm/jaw/torso/base movement, fixed pose
tracking after re-enabling and timeout stopping, prints the result, and stops
its workers. It never opens input hardware. Duplicate action rejections may appear in sim status because the
servo retransmits the same command when sim2 repeats a barrier observation;
the simulator rejects that duplicate without applying it twice.

The demo runs the robot part of `r1pro-openarm-joylo-sim2` on the plain scene,
with `JoyloSimInput` in place of the devices, the cameras and the recorder.
`JoyloSimInput.send(...)` sends each sample once and callers must refresh it;
the demo shows that API. Stop every other DimOS run on the machine first: RPC
names are not part of a Zenoh domain, so two runs that both have a `SimModule`
answer each other's calls.

## Connect the existing leaders

Joy-Cons work over Bluetooth on macOS and Linux. The reader automatically uses
HIDAPI on macOS and Krishna's `hid-nintendo` event-device backend on Linux.
The HID backend reads factory/user stick calibration and the original
Nintendo Joy-Con's full reports, preserving upright button labels and keeping
the two sides distinct. Install `--extra joycon-teleop` on macOS. It configures
the report mode and reads calibration; it does not change pairing or flash.
`--joyconteleopmodule.backend hid` selects HID explicitly; `evdev` selects the
Linux reader. Original Joy-Con L/R are supported; Joy-Con 2 is not supported.

Use `r1pro-openarm-joylo-sim2` for both operator and simulation on one machine,
or split the operator and receiver across machines. It starts paused and waits
for the operator stream. Pair both Joy-Cons and
check their actual labels/axes with `python -m dimos.teleop.joycon.probe 60`.
Run the probe while the teleop blueprint is stopped so only one reader owns the devices.
See [the existing input setup guide](/docs/capabilities/manipulation/openarm_mini_teleop.md)
for input configuration. Linux uses hid-nintendo; macOS uses the HIDAPI backend.

Install the `leader-teleop` extra on the operator. Reuse the existing Feetech
calibration files; upstream removed the old calibration CLI and `joint-tui`. This
profile requires exactly `joint_1` through `joint_7`; it takes jaw input from
the Joy-Cons, so an old calibration with an eighth `gripper` motor needs a
separate arm-only calibration. Copy the existing files to a separate calibration
root and remove only their `gripper` entry, preserving all seven arm offsets
and flips; select that root with `--r1proleaderconnection.calibration-root`.
Joint flips depend on the actual assembled
leaders and should be verified against one R1 sim joint at a time.

Capturing encoder zero offsets does **not** determine rotation directions.
The calibration's per-motor `flip` sets the direction before the R1 mapping;
enabling preserves both that sign and the saved encoder zero.
A calibration with incorrect signs moves individual follower joints backwards;
incorrect zeros cause a repeatable pose offset. Verify both against known
reference joint poses. Do not use enable as a calibration operation.

### Left arm only on this Mac

Pair the left Joy-Con in macOS Bluetooth settings and connect the seven-motor
Feetech leader over USB. Enable power to the entire motor chain. With a separate
seven-joint calibration under `<calibration-root>/left/calibration.json`:

```bash
uv sync --extra base --extra manipulation --extra cpu --extra sim \
  --extra leader-teleop --extra joycon-teleop --all-groups
source .venv/bin/activate
dimos run r1pro-openarm-joylo-sim2 --daemon \
  --recorder.recording <new-session-folder> --episodes.task "<task>" \
  --r1proleaderconnection.enabled-sides '["left"]' \
  --r1projoylo.enabled-sides '["left"]' --r1projoylo.arm-only true \
  --r1proleaderconnection.left-serial-port /dev/cu.usbmodem<your-port> \
  --r1proleaderconnection.calibration-root <calibration-root>
```

One attached leader and one left Joy-Con are these launch options, not a
separate blueprint; all other robot motion stays held.

Open Controller in DimOS Desktop with fixed frame `world`. A direct native
view is also available if Controller's browser connection is unavailable:

```bash
mjpython -m dimos.robot.galaxea.r1pro.sim.demo_live_view
```

The native view subscribes to the same simulation state; it sends no robot
commands and runs no separate dynamics. Closing it leaves the stack running.
On Linux use `python` instead of `mjpython`.

This blueprint requires only the left leader and left Joy-Con. It starts paused, holds the
right arm, right jaw, torso and base, and ignores sticks and D-pad movement.

| Left Joy-Con | Effect |
|---|---|
| Release, then press Minus | Enable fixed calibrated tracking; press again to pause |
| Capture (square button) | Pause |
| ZL | Toggle the left gripper open/closed |
| Hold L | Hold the three left wrist joints; release resumes absolute tracking |

Move one leader joint at a time to verify direction before larger movements.
The initial Mac trial uses encoder offsets saved in a separate local calibration
root. Those trial offsets were captured from the operator's then-current pose,
so they do not establish mechanical joint zero. They now remain the fixed
reference across every enable/pause cycle; a different zero requires an explicit
calibration change. Joint signs were checked separately.
The initial zero-only calibration left every `flip` false. The operator's
direction check required the following correction for the attached left leader
(numbered from shoulder to wrist):

| Leader motor / R1 arm joint | Motion | Calibration `flip` |
|---|---|---|
| 1 | Shoulder forward/backward | `true` |
| 2 | Shoulder outward/inward | `true` |
| 3 | Upper arm below shoulder | `false` |
| 4 | Elbow | `false` |
| 5 | Wrist nearest elbow | `false` |
| 6 | Middle wrist | `true` |
| 7 | Wrist nearest hand | `true` |

These signs belong to this assembled leader's separate calibration, not a
universal OpenArm default or the right arm. When calibrating this same setup
again, retain the checked per-motor flips. Upstream removed the old Feetech
calibration CLI. To correct an existing calibration, preserve its IDs and homing offsets,
change only the relevant `flip` fields while following is paused, and restart
the operator to reload it. Apply each direction correction only in the calibration, so it is not applied twice. Re-engage after the reload
and check each joint individually.

Brief stale-input gaps hold motion and recover as in the two-arm profile.
Missing controllers or longer outages require release and a fresh Minus
press after reconnection. HID silence is detected after 200 ms, in addition to
the profile's 250 ms stream timeout. `dimos shell` exposes `R1ProJoylo.status()`
with input ages, readiness and the pause reason; `dimos stop` ends the run.

### Two hosts

For two hosts, start a reachable DimOS Host router on the simulation machine.
If one is already running, reuse it. Otherwise, in a separate terminal:

```bash
# Replace en0 with the desired network interface.
HOST__LISTEN=iface/en0 dimos host start --foreground
```

Then use the same domain on both sides:

```bash
# Simulation host: its own device readers are off; the operator host has them.
dimos --robot-ip 127.0.0.1 --zenoh-mode client --zenoh-domain r1pro-joylo \
  run r1pro-openarm-joylo-sim2 \
  --recorder.recording <new-session-folder> --episodes.task "<task>" \
  --disable r1-pro-leader-connection --disable joy-con-teleop-module

# Operator host: add --extra joycon-teleop on macOS; replace placeholders.
uv sync --extra base --extra manipulation --extra leader-teleop --all-groups
dimos --robot-ip <simulation-host-ip> --zenoh-domain r1pro-joylo \
  run teleop-openarm-r1pro-joylo \
  --r1proleaderconnection.left-serial-port <left-feetech-port> \
  --r1proleaderconnection.right-serial-port <right-feetech-port>
```

Keep hands stationary for engagement, release X, then press X. Verify each
arm's joint direction and comfortable range, then wrist/arm locks, jaws,
torso and base. Home pauses; `dimos stop` terminates a daemonized run. The
full two-arm controller pass has not yet been performed on this branch.

## Validation of this integration

The local MuJoCo run measured 0.174/0.145 rad arm movement, approximately
104 mm aperture on each jaw, 7.8 mm of torso lowering, 100 mm of base travel
and 0.39 mm of base drift during the final paused half-second. Input loss
latched the pause and fresh neutral input did not re-enable following.

The focused input/profile/servo tests passed (126), as did the merged CC
contract/connection/hold regressions (202), scene tests (6), actual sim2 module
tests with `-m native_e2e` (16), and blueprint registry checks (5). Mypy passed
for the twelve integration source files. This validates the software path;
physical calibration and two-host timing still need testing with the actual
leaders. The Mac bring-up read the paired left Joy-Con over HID and completed
100/100 full seven-motor leader reads over USB. A physical Minus press enabled
the left-only sim2 profile and operator movement produced up to 0.68 rad of
measured simulated left-arm movement during the observed trial. The native
viewer received all 28 simulated joints; Controller's browser view remained
unresolved on that installation. Exhaustive direction/range checks, gripper
and wrist-lock checks remain interactive validation.

## SF555 office: two pickable bottles and three robot cameras

`r1pro-openarm-joylo-sim2` runs in the SF555 office. The robot starts at
`(18.0, 8.41, 0.005)`, facing west at the east end of the downstairs engineering
tables. The head and wrist cameras are published on the hardware's streams. The plain scene has no cameras; only the scripted demo uses it.

The existing `Hall_A_middle_water_bottle_*` and
`Hall_A_outer_water_bottle_*` assemblies become two free rigid bodies. All 21
parts of each bottle move together. Their original visual triangles, dimensions
and placement are preserved. The bottles are removed from both the static
collision scene and the saved Unreal background, including caps/labels merged
into furniture chunks. The runtime renderer binds each native bottle mesh to
its sim2 body pose; Unreal does not run a second physics simulation.

Assumptions: each bottle weighs 0.30 kg, inertia is a solid-cylinder approximation,
collision is a convex envelope, and MuJoCo's default friction is uncalibrated.
The translucent plastic is rendered as opaque pale blue so ideal depth sees the
same graspable surface as color. There is no fluid, deformation or stereo noise
model. Other office objects stay static, with the existing approximate furniture
collisions. The office-specific robot model decomposes the four finger meshes
into convex pieces; single whole-finger hulls bridge their concave openings and
push bottles out. All robot joint frames, limits, inertias and visuals are unchanged.

With the Unreal renderer, a single Unreal process renders head-left RGB-D and both wrist RGB-D views.
Switching views resets temporal history to prevent cross-camera ghosting;
render targets are cached by resolution. Source pose timestamps and camera calibration accompany every pair.
The 2025 robot's head and uppercase `left_D405_link`/`right_D405_link` frames
are used directly. The simulation has the robot's camera streams. Each camera's
own color: a head eye at 1920×1536 and a wrist at 1280×720, JPEG at 30 Hz, on
`head_left_color`, `head_right_color`, `wrist_left_color` and
`wrist_right_color`, each with its `*_color_info` (`SimColorCameraModule`: color
only). And the depth `R1SpatialSensors` publishes: `head_left_depth` 480×384 and
`wrist_left_depth`/`wrist_right_depth` 1280×720, at 5 Hz, each with its `*_info`
(`SimDepthCameraModule`: depth only). Ideal wrist depth is restricted to
0.07–0.50 m. `SimCameraModule` and `SimCompressedCameraModule` remain the RGB-D
devices of other simulations. All are ideal pinhole views: the head lens
distortion is not rendered.

Head intrinsics follow the robot's factory stereo calibration when a copy is at
`~/.cache/dimos/r1pro-hardware/stereo.yaml`, rectified as the hardware does it:

```bash
scp nvidia@<robot>:/opt/galaxea/body/stereo.yaml ~/.cache/dimos/r1pro-hardware/
```

Without that file the previous profile's approximate 118×92° field of view
stands in. Rectification keeps only valid pixels, so the stand-in can be wider
than the robot's view. The wrists keep the D405's nominal 87×58°: its factory
values are only in the robot's ROS `camera_info`.
Camera-rig code was adapted from committed `47713be18a`, preserving its earlier
implementation history rather than copying another worktree's uncommitted work.

### Prepare the private assets

Requires the SF555 V24 source package, its previously prepared collision export,
Blender, Unreal 5.7, and the R1 2025 meshes used by the plain blueprint. These
private/generated assets are not committed. Run from the repository root;
change the source/cache paths for another machine. Set the asset-root environment
variable before importing the blueprint or generating descriptions.

```bash
export DIMOS_SF555_JOYLO_ASSETS="$HOME/.cache/dimos/sf555-joylo"
OFFICE_SOURCE="$HOME/Desktop/sf-555-office"
OFFICE_ENGINE="/Users/Shared/Epic Games/UE_5.7"
OFFICE_EDITOR="$OFFICE_ENGINE/Engine/Binaries/Mac/UnrealEditor.app/Contents/MacOS/UnrealEditor"
URDF_GENERATOR="$HOME/.codex/skills/urdf/scripts/urdf"

.venv/bin/python -m dimos.sim2.scenes.sf555.pickables \
  --source "$HOME/.cache/dimos/sf555" --output "$DIMOS_SF555_JOYLO_ASSETS"
for target in office bottle_a bottle_b; do
  SF555_URDF_TARGET="$target" .venv/bin/python "$URDF_GENERATOR" \
    dimos/sim2/scenes/sf555/pickables.py \
    -o "$DIMOS_SF555_JOYLO_ASSETS/$target.urdf"
done
.venv/bin/python -m dimos.robot.galaxea.r1pro.sim.grasp_contacts
.venv/bin/python "$URDF_GENERATOR" \
  dimos/robot/galaxea/r1pro/sim/grasp_contacts.py \
  -o "$DIMOS_SF555_JOYLO_ASSETS/r1pro.urdf"

.venv/bin/python -m dimos.sim2.scenes.sf555.prepare_unreal \
  --source "$OFFICE_SOURCE" --output "$DIMOS_SF555_JOYLO_ASSETS" \
  --engine "$OFFICE_ENGINE"
/Applications/Blender.app/Contents/MacOS/Blender --background \
  --python dimos/sim2/scenes/sf555/export_pickables.py -- \
  "$OFFICE_SOURCE" "$DIMOS_SF555_JOYLO_ASSETS"
"$OFFICE_EDITOR" "$DIMOS_SF555_JOYLO_ASSETS/DimosRenderer/DimosRenderer.uproject" \
  -run=pythonscript \
  -script="$PWD/dimos/sim2/scenes/sf555/prepare_pickables_unreal.py" \
  -unattended -NullRHI -nosound
```

The editor script saves `/Game/SF555/Maps/OfficeJoylo` only inside the derived
project and writes `native-visuals.json`. Source hashes guard against mixing
Blender versions; `pickables.json`, `visual-split.json`, `finger-collisions.json`
and `unreal-pickables-report.json` record the extraction and placement.
`DIMOS_UNREAL_EXECUTABLE` and `DIMOS_UNREAL_PROJECT` override the local runtime
paths without changing code.

Run `dimos run r1pro-openarm-joylo-sim2 --daemon` with a new
`--recorder.recording` folder and an `--episodes.task`, plus the left/right
serial ports and calibration root when the leaders are attached. X enables
following; Home pauses. Camera startup is asynchronous: inspect
`CameraRenderModule.statistics()` (the three depth cameras) and
`video_render.statistics()` (the four color cameras). Both workers use the shared
MuJoCo Filament renderer, including metric depth; verify a loaded scene and an
empty `error`; each camera module's `statistics()` reports its own frame counter,
for example `head_left_color_camera` and `wrist_left_depth_camera`.

### Contact and camera checks

`python -m dimos.robot.galaxea.r1pro.sim.demo_office_grasp` exercises each real
finger model against each prepared bottle. A driven vertical fixture holds the
wrist orientation; the finger joints and bottle obey dynamics. On the current USD/MuJoCo 4 stack, all four cases
lifted 0.189–0.192 m, held, then released. There is no weld or artificial object
attachment. This validates contact feasibility, not a full arm pick trajectory.
The operator still needs to line up the grasp using the wrist view.

The focused extraction, renderer protocol, camera calibration and rig tests pass.
Native rendering was built and all three live RGB streams were inspected in the
full office. Rendering load can reduce both camera rates and simulation speed
on this Mac; use simulation-time/wall-time deltas and camera counters to measure
that separately from leader/Joy-Con input ages. A zero camera error does not
claim a particular frame rate or real-time physics performance.


## Free-running physics and shared Unreal cameras

Prepare the USD artifacts explicitly after the URDF/mesh preparation steps:

```bash
python -m dimos.robot.galaxea.r1pro.sim.prepare_usd
python -m dimos.robot.galaxea.r1pro.sim.prepare_usd --office
```

The plain scene is `~/.cache/dimos/r1pro-joylo/scene.usda`; the office scene is
`~/.cache/dimos/sf555-joylo/scene.usda`. Large mesh buffers share a hashed binary
USD asset beside the text scene. UsdManager serves this scene to physics and
rendering through the same `get_scene`/`get_asset` contract. The existing G1 office
example has its own explicit preparation command,
`python -m dimos.sim2.scenes.sf555.prepare_g1_usd`.

Physics advances at 2 ms steps without waiting for a controller reply. The R1
servo consumes encoder samples nominally at 250 Hz, advances its Ruckig trajectory
by elapsed simulation time, and publishes actions valid for 100 ms of simulation
time. Delayed valid actions apply on the next physics tick. If feedback to the
servo is absent long enough for its action to expire, physics holds the measured
joint positions; when samples resume, interpolation starts from the measured pose.
This motor-action timeout is separate from the JoyLo leader/Joy-Con deadman.

Three named SimCameraModule devices expose the existing head and wrist topics;
one CameraRenderModule owns the Unreal process and scene. Each batch uses the
same complete WorldState and timestamp for every due view. Unreal still captures
those views sequentially, sharing the converted body poses and render targets.
The camera scheduler does not make native rendering parallel. Wrist depth remains
limited to 0.07–0.50 m, with invalid/out-of-range values published as zero.

A 20.6 s local run on 2026-11-12 measured 0.956 simulation seconds per wall second
with all three cameras active, versus 0.575–0.610 before this migration. Each camera
produced 2.72 FPS. The interval accepted 4,921 motor actions with zero rejected
actions, expired targets or dropped physics observations. Sensor startup and
rendering can discard obsolete inputs; those counters are distinct from missing
leader input. This is a local measurement, not a hardware timing guarantee.
