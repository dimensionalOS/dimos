# R1 Pro all-Rust stack: test plan

Jeff runs every test himself; nothing here moves the robot on its own. Each test lists its steps, what to watch, and
the expected result. Topics are zenoh `dimos/<name>`, seen in the controller app's topic list or `dtk spy`.
Mark each one pass / fail / note.

## Setup (Mac, once per commit)

```sh
cd dimos/robot/galaxea/r1pro/rust_stack
./build_prebuilt.js sysroot          # copies the robot's librealsense, Jetson multimedia headers/libs, libsqlite3 (read only)
./build_prebuilt.js build            # every binary -> ~/.cache/r1pro_rust_stack/<sha>/bin + manifest.json
./build_prebuilt.js stage --dry-run  # shows each step, then without --dry-run:
./build_prebuilt.js stage            # -> robot ~/.dimos/rust_stack/<sha>, `current` -> it, venv synced
```

On the robot: `S=~/.dimos/rust_stack/current/dimos/dimos/robot/galaxea/r1pro/rust_stack/robot`. Use `ssh -t` (can0
bring-up may ask for sudo). Each run writes `~/.dimos/rust_stack/runs/<time>/`: `can0.log` (candump -L),
`recording/memory.mcap` (every dimos topic), `logs/` (every module's log), `switch.log`, `manifest.json`.

## 0. Before anything

| # | test | steps | watch | expected |
|---|---|---|---|---|
| 0.1 | nobody else on | `dtk who nvidia@r1-pro-0219` | sessions, dimos runs | only you |
| 0.2 | robot safe | e-stop pressed, arms resting, clear floor | robot | as stated |
| 0.3 | wrist sides | `ls /dev/v4l/by-id`; cover the left wrist camera in shadow mode (test 1) | `wrist_left_video` | goes dark; else swap `WRIST_SERIALS` in blueprint.py |

## 1. Shadow (vendor stays up, ours receive-only)

| # | test | steps | watch | expected |
|---|---|---|---|---|
| 1.1 | start | `$S/r1_rust_on.sh --shadow` | its output | `RUST ON done`, a run id |
| 1.2 | rates | 60 s | `joint_state`, `wheel_state`, `imu_chassis` (`r1pro/imu`), `imu_torso`, `battery` | joints 3 groups + 2 grippers; the 27 feedback IDs at their candump rates |
| 1.3 | ours vs vendor | `dtk data summary <run>/recording/memory.mcap`; compare with HDAS `/hdas/feedback_*` (ros2 topic hz) | joint positions, IMU | same values to rounding |
| 1.4 | commands dropped | drive from the controller app | canfd log | one `command received and dropped` per kind; robot does not move from ours |
| 1.5 | stop | `$S/r1_rust_off.sh` | output | dimos stopped, candump stopped, vendor sessions already up |

## 2. Switching

| # | test | steps | watch | expected |
|---|---|---|---|---|
| 2.1 | vendor -> rust | `$S/r1_rust_on.sh` | output; `tmux ls` | mobiman, hdas, ros_discovery gone; no HDAS process; `can0_link.txt` FD 1M/5M |
| 2.2 | feedback without HDAS | 60 s | `joint_state`, `battery`, `imu_*` | still arriving (open question: do the MCUs stream without HDAS's 0x023 keep-alive?) |
| 2.3 | rust -> vendor | `$S/r1_rust_off.sh` | `tmux ls`; vendor app | 3 sessions; HDAS topics back ~15 s later; vendor teleop drives |
| 2.4 | repeat | 2.1 -> 2.3 three times | `switch.log` of each run | same every time, no stray processes (`ps -ef \| grep -E 'HDAS\|mobiman'`) |

## 3. Sensors (rust mode, 2.1)

| # | sensor | watch | expected |
|---|---|---|---|
| 3.1 | head left / right H.264 | `head_left_video`, `head_right_video` in the controller app; module log `h264 stats` | 1920x1536 ~30 fps, an IDR each second, `dropped 0`, ~4.5 Mbit/s |
| 3.2 | wrist left / right H.264 | `wrist_left_video`, `wrist_right_video` | 640x480 30 fps |
| 3.3 | camera fallback | `-- --choice R1ProCameras=jpeg` | `*_color` | JPEG at the same rates |
| 3.4 | RealSense depth | `wrist_left_depth_image`, `wrist_right_depth_image` | 640x480 30 fps while 3.2 still streams (else `--choice R1ProWristDepth=off`, note it) |
| 3.5 | Mid-360 + Point-LIO | `lidar`, `pointlio_odometry`, `chassis_odom`; push the robot 1 m by hand (rust mode cannot drive) | ~10 Hz cloud; pose moves ~1 m |
| 3.6 | chassis IMU | `r1pro/imu`; tilt test not possible, watch at rest | gravity ~9.8 on z, gyro ~0 |
| 3.7 | torso IMU | `imu_torso` | same |
| 3.8 | joint encoders | `joint_state`; move an arm by hand with motors off | torso 4, arms 7+7, grippers in m; follows the hand |
| 3.9 | wheel odometry | `wheel_state`; push the robot | steer angles and wheel speeds change (no odometry pose yet) |
| 3.10 | BMS | `battery` | voltage, current, % match the vendor app |
| 3.11 | error / status | `diagnostics`, `estop` | motor error words 0, board versions listed |

## 4. E-stop (rust mode)

| # | test | steps | watch | expected |
|---|---|---|---|---|
| 4.1 | press | press the e-stop | `estop`, `diagnostics` | `estop` true on 0x001 frames |
| 4.2 | release | release it | same, `can0.log` | open question: no release frame known; note what 0x001/0x033 do |
| 4.3 | recovery | after release, `r1_rust_off.sh` | vendor app | vendor recovers as after a normal release |

## 5. Charging (rust mode)

| # | test | steps | watch | expected |
|---|---|---|---|---|
| 5.1 | plug in | connect the charger | `battery` current sign, `can0.log` | current flips sign; note which frame/bit changes (charging bit is open) |
| 5.2 | unplug | disconnect | same | flips back |

## 6. Motion (needs the TX path; not possible yet)

Each runs with `$S/r1_rust_on.sh --transmit`, e-stop in hand, robot in open floor. Until r1-canfd's transmit encoders
are plugged into `canfd/rust/src/module.rs` (`TX PLUG-IN`), every command is dropped and nothing moves.

| # | test | steps | watch | expected |
|---|---|---|---|---|
| 6.1 | chassis forward | controller app drive panel, small forward | `cmd_vel`, `wheel_state`, `pointlio_odometry` | moves forward, stops on release |
| 6.2 | strafe | left / right | same | moves sideways, steer ~90 deg |
| 6.3 | spin | rotate in place | same | spins, no translation |
| 6.4 | command timeout | let go mid-drive / kill the app | `wheel_state` | stops (MCU timeout behaviour is open) |
| 6.5 | torso | `torso_command` small step | `joint_state` torso | reaches it, holds |
| 6.6 | left arm move + hold | `left_arm_command` one joint +0.1 rad | `joint_state` | reaches, holds 30 s without drift |
| 6.7 | right arm move + hold | same, right | same | same |
| 6.8 | left gripper | `left_gripper_command` 0.08 then 0.0 | gripper joint | opens, closes |
| 6.9 | right gripper | same, right | same | same |
| 6.10 | e-stop while moving | press during 6.1 | `estop`, `wheel_state` | stops at once; 4.2-4.3 recovery |
| 6.11 | back to vendor | `$S/r1_rust_off.sh` after motion | vendor app | vendor drives normally |
