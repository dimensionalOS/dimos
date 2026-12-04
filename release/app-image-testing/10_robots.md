# 10. Other robots

Needs the installed image and the desktop session. No robot, no network, no GPU. Check 10.5 needs a recording of [2.0](02_replay-and-simulation.md#20-supplying-recordings). The G1 walks with the GR00T policy from the image (`/opt/dimos/current/opt/data/groot`) in MuJoCo. Checks where a robot must move run with `--viewer none`, see "What the VM changes" in the README.

Two things differ from the release plan:

- `unitree-g1-agentic-sim` does not exist in this version. `dimos run unitree-g1-agentic-sim` ends with `Unknown blueprint or module: unitree-g1-agentic-sim`. `dimos --simulation run unitree-g1` runs the same simulated G1 without the agent.
- The image has no scene packages. `--scene-package office` ends with `FileNotFoundError: Data 'scene_packages' not found in /opt/dimos/<version>/opt/data, the directory set by DIMOS_DATA_DIR` and exit code 1. The checks use the default scene, a flat floor.

## 10.1 G1 in simulation

From release check 10.1. Time: about 1 minute.

The simulated G1 starts, stands, publishes odometry and walks forward on a velocity command sent by RPC. The command goes to the GR00T whole-body task of the coordinator, the same place where `cmd_vel` ends. The agent part of the release check is not converted.

1. Start the simulation without the viewer.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos --simulation --viewer none run unitree-g1 --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 180 s. It took 11 to 16 s.

2. Walk. The helper lets the robot stand for 3 s, commands 0.3 m/s forward for 5 s, waits 4 s and lets it rest for 3 s. Each line is measured from the odometry.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/g1_walk.py
   ```

   Wait up to 90 s. It took 17 to 18 s. The output of a good run:

   ```text
   idle drift_m=0.00 z=0.75
   walk moved_m=1.18 z=0.75
   rest drift_m=0.00 z=0.75
   RESULT ok
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 ends with `RESULT ok`. The helper asks for this: `idle` and `rest` have `drift_m` of 0.10 or less, `walk` has `moved_m` of 0.50 or more, and `z` is 0.60 or more in all three lines, so the robot stands. Measured: `moved_m` 1.15 to 1.36, `z` 0.75.

Known issues:

- `*************** EP Error ***************` and `EP Error /onnxruntime_src/onnxruntime/core/providers/cuda/cuda_call.cc:129 ...` in `start.log`, 4 lines with `EP Error`. The policy tries CUDA first and then runs on the CPU. Expected on a machine without a GPU. Not a failure.
- `undeclared task_invoke; declare it in TASK_EXPOSES  task_name=groot_wbc method=set_velocity_command` in the log, one line per call of step 2. Not a failure.
- `MujocoG1Connection: no command in 0.1 s, halting` in the log, one to three times around the start. Not a failure.
- `robot 'g1' has not reported on g1_joint_state, g1_imu; is the connection module's joint_state, imu remapped onto them?` once after the start, seen in 1 start of 7. The simulation had not sent its first state yet. Not a failure.

Cleanup:

```bash
# vm
dimos stop
```

## 10.2a G1 whole-body control in MuJoCo

From release check 10.2. Time: about 2 minutes.

The GR00T whole-body blueprint starts in the default scene, builds a costmap from the simulated lidar, and the G1 walks to a goal that is sent to the planner by RPC. This stands in for the click on the floor in the viewer. A second start opens the DimOS Viewer.

1. Start the simulation without the viewer.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos --simulation mujoco --viewer none run unitree-g1-groot-wbc --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 180 s. It took 11 to 12 s.

2. Send a goal 1.5 m ahead and wait for the robot.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/go2_goto.py 1.5 0.0 180; echo "exit=$?"
   dimos log --all | grep -c "Close enough to goal. Accepting as arrived."
   ```

   Wait up to 200 s. It took 9 s. The output of a good run:

   ```text
   attempt 1 at 1.13 -0.12 distance 0.39 reached=False state=following_path
   attempt 1 at 1.45 -0.13 distance 0.14 reached=True state=idle
   RESULT arrived distance=0.14 attempts=1
   exit=0
   1
   ```

3. Stop it, then start it with the DimOS Viewer.

   ```bash
   # vm
   cd ~/work
   dimos stop > stop.log 2>&1; echo "exit=$?"
   dimos --simulation mujoco run unitree-g1-groot-wbc --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 16 to 17 s.

4. Wait for the viewer, up to 60 s.

   ```bash
   # vm
   for i in $(seq 30); do dimos log --all | grep -q "RerunWebSocketServer: viewer connected" && break; sleep 2; done
   dimos log --all | grep -c "RerunWebSocketServer: viewer connected"
   ```

   Wait up to 90 s. It took 3 to 4 s.

Pass:

- Step 1 prints `exit=0`.
- Step 2 has a line that starts with `RESULT arrived` and prints `exit=0`.
- The last line of step 2 is 1 or more.
- Step 3 prints `exit=0` twice.
- Step 4 prints 1 or more.

Known issues:

- The `EP Error` lines of 10.1, in `start.log`. Not a failure.
- `Relative asset not found in (PosixPath('/opt/dimos/<version>/opt/python/lib/python3.12/site-packages/dimos/robot/unitree/g1'),): meshes/<name>.STL` in the log of every G1 simulation, 236 lines, also in 10.1 and 10.2b. The viewer draws the robot all the same. Not a failure.
- The viewer runs behind: its top bar shows `Software rasterizer` and a `Latency` of tens of seconds. The VM renders on the CPU. Not a failure.
- `--scene-package office`, which the release check uses, does not work on the image. See the top of this chapter.

Cleanup:

```bash
# vm
dimos stop
```

## 10.2b G1 arm teleop blueprint

From release check 10.2. Time: about 1 minute.

The G1 teleop blueprint starts in the default scene, serves the WebXR teleop page and shows both arms in Viser. It opens no window. The headset part of the release check is not converted.

1. Start the blueprint.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos --simulation mujoco run unitree-g1-teleop --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 180 s. It took 17 s.

2. Fetch the teleop page and read the arms.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/teleop_page.py
   dimos bundle-exec python3 ~/ait/arm_check.py
   ```

   Wait up to 60 s. It took 10 s. The output of a good run, with the `joint_state` line cut short:

   ```text
   page status=200 bytes=740
   linked /brand/tokens.css status=200 bytes=3803
   linked /static/teleop.css status=200 bytes=1728
   linked /static/teleop.js status=200 bytes=26027
   config status=200 session_modes=['immersive-ar', 'immersive-vr']
   RESULT ok
   viser url=http://0.0.0.0:8095 status=200
   joint_state joints=29 names=g1/left_hip_pitch,...
   arm group=left_arm joints=7 gripper=none x=-0.0746 y=0.2806 z=-0.0511
   arm group=right_arm joints=7 gripper=none x=-0.0479 y=-0.1848 z=-0.1336
   RESULT ok
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints `RESULT ok` twice.
- Step 2 has `status=200` on the `page`, `linked`, `config` and `viser` lines.
- Step 2 has `joint_state joints=29` and the two lines `arm group=left_arm joints=7` and `arm group=right_arm joints=7`. The `x`, `y` and `z` values differ from run to run.

Known issues:

- **The simulated G1 lies on the floor after most starts.** In 3 of 4 starts the odometry had `z` near 0.06 right after the start, where a standing G1 has 0.75. The blueprint shows no MuJoCo window, so nothing on the screen tells. The pass list does not look at it. In 10.1 and 10.2a the robot stood after every start.
- The `EP Error` lines of 10.1, in `start.log`. Not a failure.
- `Unhandled error in async task on G1CollectionRecorder._loop: ProgrammingError: Cannot operate on a closed database.` with a traceback, when the blueprint is stopped. Not a failure.

Cleanup:

```bash
# vm
dimos stop
```

Each start leaves a recording `session_g1_<time>.db` in `~/.local/state/dimos/recordings/`.

## 10.4 Multiple Go2s

From release check 10.4. Time: about 4 minutes.

Two simulated Go2s run in one blueprint, each in its own namespace. Each has its MuJoCo window, its teleop window and its own odometry topic, and each moves only on its own command. The IPs only set the number of robots.

The check has two starts. With the two MuJoCo windows the simulations are too slow to see motion, so the motion part runs with `--viewer none`, which also turns the MuJoCo windows off. The commands go to each robot by RPC, not through its teleop window: the two teleop windows open on top of each other.

1. Start two robots with their windows.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   ROBOT_IPS=10.0.0.1,10.0.0.2 dimos --simulation run unitree-go2-multi-teleop --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 34 s.

2. Count the windows, then listen to each odometry topic for 30 s.

   ```bash
   # vm
   cd ~/work
   xwininfo -root -tree | grep -c '"MuJoCo : unitree_go2_scene[^"]*": ("MuJoCo"'
   xwininfo -root -tree | grep -c '"robot0/keyboardteleop": ("dimos"'
   xwininfo -root -tree | grep -c '"robot1/keyboardteleop": ("dimos"'
   timeout 30 dimos topic echo /robot0/odom > odom0.txt 2>&1; grep -c '^PoseStamped' odom0.txt
   timeout 30 dimos topic echo /robot1/odom > odom1.txt 2>&1; grep -c '^PoseStamped' odom1.txt
   ```

   Wait up to 120 s. It took 60 s. The output of a good run is `2`, `1`, `1`, then two numbers, here `14` and `15`.

3. Stop it, then start two robots without the MuJoCo windows.

   ```bash
   # vm
   cd ~/work
   dimos stop > stop.log 2>&1; echo "exit=$?"
   ROBOT_IPS=10.0.0.1,10.0.0.2 dimos --simulation --viewer none run unitree-go2-multi-teleop --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 25 to 26 s.

4. Drive robot0 forward for 10 s, then robot1, and measure both each time.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/go2_multi_move.py
   ```

   Wait up to 120 s. It took 32 to 34 s. The output of a good run:

   ```text
   command=robot0 robot0_moved_m=0.25 robot1_moved_m=0.00
   command=robot1 robot0_moved_m=0.01 robot1_moved_m=0.28
   RESULT ok
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints `2`, `1` and `1` for the windows.
- Step 2: both odometry counts are 3 or more. Measured: 14 and 15 in 30 s.
- Step 3 prints `exit=0` twice.
- Step 4 ends with `RESULT ok`. The helper asks for this: the commanded robot moved 0.10 m or more and the other one 0.05 m or less. Measured: 0.23 to 0.28 against 0.00 to 0.02.

Known issues:

- `Shadowed render took ... ms of the 50 ms frame budget; disabling shadows` in the log of the first start. The VM renders on the CPU. Not a failure.
- The odometry arrives at about 0.5 Hz in the first start and the robots walk at a twentieth of the commanded speed in the second one. Two simulations on the CPU of the VM are that slow. Not a failure.

Cleanup:

```bash
# vm
dimos stop
```

## 10.5 Go2 over DDS on the Jetson

From release check 10.5, the recording part. Time: about 1 minute. Needs `go2_dds_stairs.mcap` from 2.0. The hardware part needs a Go2 with a Jetson and is left out.

It proves that `dimos mem rerun` converts a recorded Go2 DDS session, writes the `.rrd` outside the read-only data folder, and opens the stock Rerun viewer of the image.

1. Convert the first 60 s of the recording. The command returns after the conversion and leaves the viewer open.

   ```bash
   # vm
   cd ~/work
   export DIMOS_DATA_DIR=~/dimos-data
   rm -f ~/.local/state/dimos/go2_dds_stairs.rrd
   dimos mem rerun go2_dds_stairs.mcap --seconds 60 > rerun.log 2>&1; echo "exit=$?"
   tr '\r' '\n' < rerun.log | grep "^wrote\|opening"
   echo "streams=$(tr '\r' '\n' < rerun.log | grep '%' | awk '{print $1}' | sort -u | tr '\n' ' ')"
   echo "bytes=$(stat -c %s ~/.local/state/dimos/go2_dds_stairs.rrd)"
   echo "in_data_folder=$(ls ~/dimos-data | grep -c '\.rrd$')"
   ```

   Wait up to 120 s. It took 14 to 38 s.

2. Wait 15 s. Then check that the viewer runs, and close it. Neither Ctrl+C nor `dimos stop` closes this viewer.

   ```bash
   # vm
   sleep 15
   echo "viewers=$(pgrep -f '[r]erun_cli/rerun .*go2_dds_stairs.rrd' | wc -l)"
   pkill -f '[r]erun_cli/rerun'; sleep 3
   echo "left=$(pgrep -f '[r]erun_cli/rerun' | wc -l)"
   rm -f ~/.local/state/dimos/go2_dds_stairs.rrd
   ```

   Wait up to 60 s.

Pass:

- Step 1 prints `exit=0` and these two lines:

  ```text
  wrote /home/tester/.local/state/dimos/go2_dds_stairs.rrd
    opening /home/tester/.local/state/dimos/go2_dds_stairs.rrd in rerun
  ```

- Step 1 prints `streams=color_image_h264 imu lidar odom sportmodestate `, `bytes=N` with N of 30000000 or more, and `in_data_folder=0`.
- Step 2 prints `viewers=1` and `left=0`.

Known issues:

- The viewer's `color_image_h264` panel shows `Failed to decode: Couldn't find an installation of the FFmpeg executable.` The image and the VM have no FFmpeg. The point cloud and the odometry are shown.
- The size of the `.rrd` differs by a few kilobytes between runs (44317687 to 44332395 bytes).

Cleanup: none. Step 2 closes the viewer and removes the `.rrd`.

## Left out

- 10.1: the agent part (`unitree-g1-agentic-sim`, `dimos mcp call move`, `dimos agent-send`). That blueprint does not exist in this version, see the top of this chapter. An agentic blueprint also needs an API key and the network.
- 10.2: `--scene-package office`. The image has no scene packages. The click in the DimOS Viewer is replaced by the RPC goal. The headset part of `unitree-g1-teleop` needs a Quest headset.
- 10.3 G1 navigation and arm teleop on hardware: needs a G1.
- 10.5, hardware part: needs a Go2 with a Jetson and a Mid-360.
- 10.6 FlowBase: needs the lab FlowBase. There is no mock.
