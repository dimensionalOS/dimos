# 8. Navigation, mapping and localization

Needs the installed image, the desktop session and the test tools in `~/ait`. Checks 8.2 and 8.5 need the recordings of [2.0](02_replay-and-simulation.md#20-supplying-recordings).

The native modules are prebuilt in the image, in `/opt/dimos/current/opt/native`. Nothing is built on the VM and Nix is not used. Checks 8.1 and 8.5 run six of the 15 native executables. [6.4](06_installation.md#64-the-libraries-load-on-this-machine) checks that the libraries of all 15 are found.

## 8.1 Go2 3D navigation in MuJoCo

From release check 8.1, with the planner calls of release check 7.3. Time: about 3 minutes. Needs no recording.

It proves that the four prebuilt native navigation modules of the image run on the target and drive the simulated Go2 to a goal. The goal is sent with the planner RPC `go_to` instead of a click in the viewer, and a second goal is cancelled with `stop_navigation`. The robot starts at (1.0, 1.0) in the generated office. (2.0, 2.0) and (5.5, 4.0) are free floor points in the same room.

1. Start the blueprint without the viewer and list the native processes.

   ```bash
   # vm
   cd ~/work
   dimos --viewer none run go2-sim-nav --daemon > start.log 2>&1; echo "exit=$?"
   pgrep -af '/opt/dimos/[^ ]*/opt/native/[^ ]*/bin/' | awk '{print $2}' | sort
   ```

   Wait up to 60 s. It took 8 to 14 s.

2. Send a goal 1.4 m from the start and wait for the planner's verdict.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/mls_goto.py goto 2.0 2.0 120; echo "exit=$?"
   ```

   Wait up to 150 s. It took 7 to 14 s.

3. Send a goal 4 m away, cancel it after the robot has walked 0.3 m, and check that the robot stands still.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/mls_goto.py stop 5.5 4.0 120; echo "exit=$?"
   ```

   Wait up to 150 s. It took 10 to 16 s.

4. Read the log, stop, and check that the native processes are gone.

   ```bash
   # vm
   cd ~/work
   dimos log --all > log.txt 2>&1
   echo "errors=$(grep -c 'Traceback\|panicked' log.txt)"
   dimos stop; echo "exit=$?"
   dimos status
   echo "native=$(pgrep -f '^/opt/dimos/[^ ]*/opt/native/[^ ]*/bin/' | wc -l)"
   ```

   Wait up to 60 s. It took 5 s.

5. Start again with the viewer, wait for the viewer and send the first goal again.

   ```bash
   # vm
   cd ~/work
   dimos run go2-sim-nav --daemon > start.log 2>&1; echo "exit=$?"
   for i in $(seq 24); do
     dimos log --all 2> /dev/null | grep -q "RerunWebSocketServer: viewer connected" && break
     sleep 5
   done
   echo "viewer=$(dimos log --all 2> /dev/null | grep -c 'RerunWebSocketServer: viewer connected')"
   dimos bundle-exec python3 ~/ait/mls_goto.py goto 2.0 2.0 120; echo "exit=$?"
   echo "mujoco_windows=$(xwininfo -root -tree | grep -ci mujoco)"
   ```

   Wait up to 300 s. It took 21 to 60 s: 9 to 29 s for the start, up to 15 s for the viewer and 7 to 14 s for the goal.

Pass:

- Step 1 prints `exit=0` and exactly these four paths, with the installed version in place of `<version>`:

  ```text
  /opt/dimos/<version>/opt/native/local_planner/bin/local_planner
  /opt/dimos/<version>/opt/native/mls_planner/bin/mls_planner
  /opt/dimos/<version>/opt/native/trajectory_follower/bin/trajectory_follower
  /opt/dimos/<version>/opt/native/voxel_ray_tracing/bin/voxel_ray_tracing
  ```

- Step 2 ends with a line that starts with `RESULT arrived` and prints `exit=0`. The line has `status=3`.
- Step 3 ends with a line that starts with `RESULT stopped` and prints `exit=0`. The line has `status=2 text='canceled'`.
- Step 4 prints `errors=0`, `exit=0`, `No running DimOS instance` and `native=0`.
- Step 5 prints `exit=0` twice, `viewer=1`, a line that starts with `RESULT arrived`, and `mujoco_windows=0`.

Known issues:

- `No transform found between frames` with `parent=odom child=base_link`, from `LocalPlannerNative`, once per second in the first seconds after a start. 1 to 13 lines, after 3 of 15 starts. Not a failure.
- `Sim running slower than real time` with `behind_s=1.1` to `1.3` in step 5. Up to 5 lines when the host is busy. The viewer renders on the CPU. Not a failure.
- The planner's text in steps 2 and 5 says `reached, 0.38 m from the goal` to `0.46 m`, and the helper prints `distance=0.03` to `0.19`. The helper measures on the floor plane. The planner's number includes the height of the robot's base above the goal.

Cleanup:

```bash
# vm
dimos stop
```

## 8.2 Go2 premap and relocalization

From release check 8.2. Time: about 9 minutes. Needs `go2_hongkong_office.db` from 2.0.

It proves that the image builds a premap from a recording with pose graph optimization, that a replay of the same recording finds its place in that premap and saves the joined map, and that a replay without a premap closes loops. All of it runs on the CPU. The maps are not opened in a viewer: `--no-gui` and `--viewer none`.

1. Build the premap in a new folder. Without a GPU the voxel grid runs on the CPU by itself.

   ```bash
   # vm
   rm -rf ~/work/premap && mkdir -p ~/work/premap && cd ~/work/premap
   export DIMOS_DATA_DIR=~/dimos-data
   dimos map global d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office --pgo --export --export-cloud --no-gui > map.log 2>&1; echo "exit=$?"
   tr '\r' '\n' < map.log | grep "^wrote" | sed "s|$PWD/||"
   echo "loops=$(tr '\r' '\n' < map.log | grep -c 'Loop closure detected')"
   stat -c '%s %n' go2_hongkong_office.map.db go2_hongkong_office_map.db go2_hongkong_office.rrd
   ```

   Wait up to 480 s. It took 210 to 230 s.

2. Replay the recording on the premap. Wait until the stack has saved the joined map, then stop.

   ```bash
   # vm
   cd ~/work/premap
   export DIMOS_DATA_DIR=~/dimos-data
   dimos --replay --replay-db d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office --viewer none run unitree-go2-map --map-file go2_hongkong_office --daemon > start.log 2>&1; echo "exit=$?"
   for i in $(seq 72); do
     dimos log --all 2> /dev/null | grep -q "PGO premap: saved" && break
     sleep 5
   done
   dimos log --all > log.txt 2>&1
   echo "loaded=$(grep -c "PGO premap loaded: map_file='go2_hongkong_office' keyframes=" log.txt)"
   echo "fix=$(grep -c "relocalize: fix" log.txt)"
   echo "attached=$(grep -c "PGO premap: attached" log.txt)"
   echo "settled=$(grep -c "PGO premap: settled" log.txt)"
   echo "backed_up=$(grep -c "PGO premap: backed up go2_hongkong_office.map.db" log.txt)"
   echo "saved=$(grep -c "PGO premap: saved" log.txt)"
   echo "backups=$(ls go2_hongkong_office.map.[0-9]*.db 2> /dev/null | wc -l)"
   echo "errors=$(grep -c "Traceback" log.txt)"
   dimos stop; echo "exit=$?"
   ```

   Wait up to 480 s. It took 108 to 133 s.

3. Replay the recording without a premap, from another folder. Wait for the first loop closure. It comes about 70 s into the recording. Then count the messages of 10 s on the two pose graph topics.

   ```bash
   # vm
   cd ~/work
   export DIMOS_DATA_DIR=~/dimos-data
   dimos --replay --replay-db d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office --viewer none run unitree-go2 --daemon > start.log 2>&1; echo "exit=$?"
   for i in $(seq 60); do
     dimos log --all 2> /dev/null | grep -q "Loop closure detected" && break
     sleep 5
   done
   timeout -s INT 10 dimos topic echo /pgo_loops > loops.txt 2>&1
   echo "loop_messages=$(grep -c '^LineSegments3D(' loops.txt)"
   timeout -s INT 10 dimos topic echo /pgo_keyframes > keyframes.txt 2>&1
   echo "keyframe_messages=$(grep -c '^PoseArray(' keyframes.txt)"
   dimos log --all > log.txt 2>&1
   echo "closures=$(grep -c 'Loop closure detected' log.txt)"
   echo "errors=$(grep -c 'Traceback' log.txt)"
   dimos stop; echo "exit=$?"
   ```

   Wait up to 420 s. It took 104 to 109 s.

Pass:

- Step 1 prints `exit=0` and three lines that start with `wrote go2_hongkong_office.rrd`, `wrote go2_hongkong_office_map.db (map_v1_cloud, frame map/v1)` and `wrote go2_hongkong_office.map.db (`. The third line names the keyframes and edges of the premap, for example `(340 keyframes, 376 edges)`.
- Step 1 prints `loops=N` with N of 50 or more, and three sizes that are each 1000000 or more.
- Step 2 prints `exit=0` twice, `loaded=1`, `settled=1`, `errors=0`, and `fix`, `attached`, `backed_up`, `saved` and `backups` each with 1 or more.
- Step 3 prints `exit=0` twice, `errors=0`, and `loop_messages`, `keyframe_messages` and `closures` each with 1 or more.

Known issues:

- The premap has 340 to 342 keyframes and 376 to 378 edges. The numbers differ a little between runs.
- `PGO premap: relocalization changed its mind, moving the attachment` in step 2, after the first `relocalize: fix`. The first fix can be in the wrong place. The stack corrects it with the next fix and settles after three fixes that agree. Not a failure.
- Each `relocalize: fix` takes 21 to 25 s on the CPU. Step 2 had 3 to 4 of them and 1 to 2 `PGO premap: attached` lines.

Cleanup:

```bash
# vm
dimos stop
rm -rf ~/work/premap
```

## 8.5 Mid-360 driver and Point-LIO

From release check 8.5, the replay part. Time: about 4 minutes. Needs `mid360_shake_stairs/mid360_shake_stairs.pcap` from 2.0.

It proves that the prebuilt Mid-360 driver replays a packet capture and that the prebuilt Point-LIO turns it into odometry. The capture is two minutes long and walks down about 7 m of stairs, so the odometry must end about 7 m below its start. The live part of the release check needs the lidar and is left out.

1. Start the replay and list the native processes. This blueprint always opens the DimOS Viewer, so the command does not pass `--viewer none`.

   ```bash
   # vm
   cd ~/work
   export DIMOS_MID360_PCAP=$HOME/dimos-data/d4ceef532f63b72ec2860003451df19b/mid360_shake_stairs/mid360_shake_stairs.pcap
   dimos run mid360-pointlio-replay --daemon > start.log 2>&1; echo "exit=$?"
   pgrep -af '/opt/dimos/[^ ]*/opt/native/[^ ]*/bin/' | awk '{print $2}' | sort
   ```

   Wait up to 60 s. It took 6 to 7 s.

2. At once, record the odometry until after the end of the capture. The command runs for 150 s.

   ```bash
   # vm
   cd ~/work
   timeout -s INT 150 dimos topic echo /odometry > odometry.txt 2>&1
   echo "odometry=$(grep -c '^Odometry' odometry.txt)"
   grep "Position" odometry.txt | tail -1
   ```

   Wait up to 200 s.

3. Read the log. The stack stays up after the capture has ended.

   ```bash
   # vm
   cd ~/work
   dimos log --all > log.txt 2>&1
   echo "replaying=$(grep -c "replaying capture .*pcap=$HOME/dimos-data/d4ceef532f63b72ec2860003451df19b/mid360_shake_stairs/mid360_shake_stairs.pcap" log.txt)"
   echo "ended=$(grep -c 'packet source ended' log.txt)"
   echo "viewer=$(grep -c 'RerunWebSocketServer: viewer connected' log.txt)"
   echo "errors=$(grep -c 'Traceback\|panicked' log.txt)"
   dimos status | grep -c "Blueprint: mid360-pointlio-replay"
   ```

   Wait up to 60 s.

Pass:

- Step 1 prints `exit=0` and exactly these two paths:

  ```text
  /opt/dimos/<version>/opt/native/mid360_native/bin/mid360_native
  /opt/dimos/<version>/opt/native/pointlio_native/bin/pointlio_native
  ```

- Step 2 prints `odometry=N` with N of 600 or more. The capture gives 10 poses per second.
- The `Position: [x, y, z]` line of step 2 has z below -5.0.
- Step 3 prints `replaying=1`, `ended=1`, `viewer=1`, `errors=0` and a last line `1`.

Known issues:

- `--viewer none` has no effect on this blueprint. The DimOS Viewer opens. So the check runs with the viewer.
- x and y of the last position differ between runs (x from -2.1 to 1.4). z was -7.21 to -7.54 in every run.

Cleanup:

```bash
# vm
dimos stop
```

## Left out

- 8.3 Mid-360 relocalization in replay: needs a 3.6 GB recording and its premap, 7 GB on disk, and plays for 13 minutes.
- 8.5, live part: needs a Mid-360 on the LAN.
- 8.6 Go2 path following controllers: needs a Go2.
- 8.7 Habitat simulation: Habitat is not in the image. `dimos run habitat-nav` stops with `Native module 'habitat-native' has no prebuilt binary`.
