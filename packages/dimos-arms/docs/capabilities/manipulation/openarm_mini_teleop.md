# OpenArm Mini Teleop

Two Feetech leader arms drive the bimanual OpenArm. `OpenArmMiniConnection`
(`dimos/robot/manipulators/openarm/blueprints/mini_teleop.py`) reads the leaders. Each
leader motor names the OpenArm joint it drives and that joint's limits
(`OPENARM_MINI_LEADERS` in `dimos/robot/manipulators/openarm/config.py`), so the
connection publishes the arms' joint targets and jaw openings directly.

## Install

```bash
uv sync --package dimos-arms --extra feetech --inexact
```

## Calibration

Each leader carries seven arm motors, `joint_1` to `joint_7` at IDs 1 to 7, and
a gripper trigger servo at ID 8. The leader connection reads one calibration file per side
from `~/.local/state/dimos/teleop/leader/<side>/calibration.json`: each motor's
zero offset, taken with the leader in the pose that matches the follower's
all-zero joints and the trigger released, and which motors read backwards. The
OpenArm mapping names the trigger, so a calibration without it does not start.
dimOS has no tool to write these files yet.

## Bring-up in Viser

`teleop-openarm-mini` runs the leaders, the OpenArm coordinator, its connection
and Viser on one machine. The leader ports you pass select the sides; the other
arm holds. `--simulation` swaps the CAN connection for a mock.

```bash
dimos --simulation run teleop-openarm-mini --left-serial-port <feetech-port>
```

Leader joint N drives follower joint N of the same side, clamped to the OpenArm
limits before publishing, read every 10 ms and low-passed at 6 Hz
(`--openarmminiconnection.state-rate-hz` and `--openarmminiconnection.filter-cutoff-hz`
to change). The targets stream into the coordinator's `joint_trajectory` task
with human-speed velocity limits; the trigger drives that side's gripper task,
1 = open.

## Driving the real OpenArm

Bring the CAN interfaces up with `dimos hardware can setup <interface>`, pose
each leader like its arm, then:

```bash
dimos run teleop-openarm-mini \
  --left-serial-port <left-feetech-port> \
  --right-serial-port <right-feetech-port> \
  --left-can-port can1 --right-can-port can2
```

Both CAN ports are required even with one leader connected.

## Leaders on a separate machine

Run the two halves as separate blueprints on one zenoh bus. The robot runs a
zenoh router on port 7447 (`dimos host install --start`, or override the address
with `DIMOS_OPENARM_ROUTER` or `--zenoh-connect`); the follower dials it and
serves Viser on all interfaces; the leaders run as zenoh clients and leave the
bus-wide `Coordinator` name to the robot.

```bash
# robot computer
dimos run teleop-openarm-mini-follower --left-can-port can1 --right-can-port can2

# operator laptop
dimos run teleop-openarm-mini-leader --robot-ip <robot-ip> \
  --left-serial-port <left-feetech-port> \
  --right-serial-port <right-feetech-port>
```

Start the router before the follower. If the link drops, the follower holds its
last target.

## Joy-Cons in place of the triggers

With the trigger servos removed, a Nintendo Joy-Con on each leader (L on the
left, R on the right) drives the jaws, the episodes and a pause.
`teleop-openarm-mini-joycon` runs everything on one machine;
`teleop-openarm-mini-joycon-leader` is the operator half, next to
`teleop-openarm-mini-follower` or `openarm-mini-follower-collection` on the robot.
`JoyconConnectionModule` (`dimos/hardware/controllers/joycon/joycon_module.py`) reads the Joy-Cons
through the Linux `hid-nintendo` driver, so no extra package is needed.

| Joy-Con | does |
|---|---|
| ZL / ZR held | close the left / right jaw |
| B / Y | start or save / discard an episode (the episode monitor's defaults) |
| plus | pause and resume following |

While paused the follower arms hold where they are and the jaws keep following
ZL and ZR. On resume the follower drives straight to the leaders' pose at its
speed limit, so line the leaders up with the follower before pressing plus.

`OpenArmMiniArmConnection` reads only the seven arm motors per leader, so each
calibration file must list only those. To reuse files that include the
trigger, write copies without it and point `--calibration-root` at them:

```bash
for side in left right; do
  mkdir -p ~/joycon-leaders/$side
  jq 'del(.motors.gripper)' ~/.local/state/dimos/teleop/leader/$side/calibration.json \
    > ~/joycon-leaders/$side/calibration.json
done
dimos run teleop-openarm-mini-joycon-leader --robot-ip <robot-ip> \
  --left-serial-port <left-feetech-port> --right-serial-port <right-feetech-port> \
  --calibration-root ~/joycon-leaders
```

Pair each Joy-Con once, pressing its sync button when asked:

```bash
packages/dimos-hardware/python/dimos/hardware/controllers/joycon/pair_joycon.sh L
packages/dimos-hardware/python/dimos/hardware/controllers/joycon/pair_joycon.sh R
```

The first run adds you to the `input` group (log in again after) and asks
before setting `ClassicBondedOnly=false` in `/etc/bluetooth/input.conf`, which
bluez needs to accept a Joy-Con. That setting applies to the whole computer:
any classic Bluetooth keyboard, mouse or controller can then connect without
bonding first. To undo it when the Joy-Cons are no longer used:

```bash
sudo sed -i 's/^ClassicBondedOnly=false/#ClassicBondedOnly=true/' /etc/bluetooth/input.conf
sudo systemctl restart bluetooth
```
 If a button does nothing, `evtest` shows the key codes the
driver reports. A Joy-Con that drops off Bluetooth leaves its jaw where it is
until it is back.

## Record demonstrations

`openarm-mini-collection` wraps the one-machine stack in the collection
recorder. It records the measured follower joints (`coordinator_joint_state`: 14
arm joints and 2 finger joints under `arm/`), the coordinator's position
commands (`arm_position_command`, the same 16 joints: arm targets from the
leaders, jaw openings from the triggers) and three 640x480 cameras.

```bash
dimos run openarm-mini-collection --daemon \
  --left-serial-port <feetech-port> \
  --right-serial-port <feetech-port> \
  --left-can-port can1 --right-can-port can2 \
  --front.hardware.camera-index /dev/video8 \
  --left-wrist.hardware.camera-index /dev/video0 \
  --right-wrist.hardware.camera-index /dev/video2 \
  --recorder.recording recordings/openarm-001 \
  --episodes.task "pick up the cube"
dimos imitation control
```

With the leaders on another machine, run `openarm-mini-follower-collection` on
the robot with the options above and `teleop-openarm-mini-leader` on the
operator machine. The episode panel controls takes; the arms keep following the
leaders between episodes.

```bash
dimos imitation inspect recordings/openarm-001
dimos imitation prepare recordings/openarm-001 --output datasets/openarm-001
```
