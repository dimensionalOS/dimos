# 10. Other robots

Needs the installed image and the desktop session. No robot, no network, no GPU. Check 10.5 needs a recording of [2.0](02_replay-and-simulation.md#20-supplying-recordings). Checks where a robot must move run with `--viewer none`, see "What the VM changes" in the README.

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
   rm -f ~/.local/state/dimos/8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.rrd
   dimos mem rerun 8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.mcap --seconds 60 > rerun.log 2>&1; echo "exit=$?"
   tr '\r' '\n' < rerun.log | grep "^wrote\|opening"
   echo "streams=$(tr '\r' '\n' < rerun.log | grep '%' | awk '{print $1}' | sort -u | tr '\n' ' ')"
   echo "bytes=$(stat -c %s ~/.local/state/dimos/8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.rrd)"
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
   rm -f ~/.local/state/dimos/8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.rrd
   ```

   Wait up to 60 s.

Pass:

- Step 1 prints `exit=0` and these two lines:

  ```text
  wrote /home/tester/.local/state/dimos/8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.rrd
    opening /home/tester/.local/state/dimos/8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.rrd in rerun
  ```

- Step 1 prints `streams=color_image_h264 imu lidar odom sportmodestate `, `bytes=N` with N of 30000000 or more, and `in_data_folder=0`.
- Step 2 prints `viewers=1` and `left=0`.

Known issues:

- The viewer's `color_image_h264` panel shows `Failed to decode: Couldn't find an installation of the FFmpeg executable.` The image and the VM have no FFmpeg. The point cloud and the odometry are shown.
- The size of the `.rrd` differs by a few kilobytes between runs (44317687 to 44332395 bytes).

Cleanup: none. Step 2 closes the viewer and removes the `.rrd`.

## Left out

- G1: `unitree-g1` runs only on a real G1. There is no simulation.
- 10.5, hardware part: needs a Go2 with a Jetson and a Mid-360.
- 10.6 FlowBase: needs the lab FlowBase. There is no mock.
