# Unitree G1

The `unitree-g1` blueprint drives a real G1 over Unitree's DDS. There is no simulator for it.

It runs:

- `G1HighLevel` (default): Unitree's own walking controller. `cmd_vel` walks the robot,
  `fsm_command` switches its state, and it publishes `fsm_id`, `joint_state` and `imu`.
- `G1Joints` (`--choice Controller=joints`): direct position control of the 29 joints on
  `rt/lowcmd`. It takes `joint_command` and publishes `joint_state` and `imu`. The robot
  damps when commands stop.
- The Livox Mid-360 lidar at `192.168.123.120`.

## Run it

Run it on the robot, or on a computer wired to the robot's network (`192.168.123.x`).
DDS uses domain 0.

```bash
dimos run unitree-g1                            # Unitree's walking controller
dimos run unitree-g1 --choice Controller=joints # direct joint control
```

## FSM commands

`fsm_command` takes one of these strings and sets Unitree's FSM id:

| Command | FSM id | What it does |
| --- | --- | --- |
| `zero_torque` | 0 | Release all joints |
| `damp` | 1 | Damp all joints |
| `sit` | 3 | Sit down |
| `walk` | 200 | Walking mode |
| `start` | 500 | Start the walking controller |
| `lie_to_stand` | 702 | Stand up from lying down |
| `squat_stand_toggle` | 706 | Squat down or stand up |

`fsm_id` reports the state the robot is in.
