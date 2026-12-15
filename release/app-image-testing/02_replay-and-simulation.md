# 2. Replay and simulation

Needs the installed image and the desktop session of [6.1](06_installation.md#61-install-on-a-fresh-machine). 2.0 copies five recordings from the host's data store into the VM (4.0 GB), for 2.1 and for the replay checks of the other chapters.

## 2.0 Supplying recordings

Not in the release plan. Time: about 4 minutes. Do it once per VM. Checks 2.1, 7.5, 8.2, 8.5 and 10.5 need it.

The image has no recordings. An operator makes one folder with the content of the image's `opt/data` and the recordings, and points `DIMOS_DATA_DIR` at it. This proves that the image reads data from such a folder.

1. Start a replay without a data folder. The image must refuse at once and name the recording.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos --replay --viewer none run unitree-go2 --daemon > start.log 2>&1; echo "exit=$?"
   echo "not_found=$(grep -c "FileNotFoundError: Data '8a19846a0adf5755815fd039492c0255/go2_short.db' not found" start.log)"
   dimos status
   ```

   Wait up to 60 s. It took 10 to 18 s.

2. Copy the image's data into a new folder. The copy is 979 MB.

   ```bash
   # vm
   chmod -R u+w ~/dimos-data 2> /dev/null; rm -rf ~/dimos-data
   cp -r /opt/dimos/current/opt/data ~/dimos-data; echo "exit=$?"
   ```

   Wait up to 60 s. It took 2 to 8 s.

3. Copy the recordings from the data store of the host. Each one is a folder named by its hash, which is also the layout of `DIMOS_DATA_DIR`. A recording that is missing in the store is downloaded first, which needs network on the host.

   ```bash
   # host
   VM=release/app-image-testing/vm/vm.sh
   store=$(uv run python -c "from dimos.utils.data import published_data_dir; print(published_data_dir())")
   folders=()
   for reference in 8a19846a0adf5755815fd039492c0255/go2_short.db e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice.db d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office.db 8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.mcap d4ceef532f63b72ec2860003451df19b/mid360_shake_stairs; do
     uv run python -c "from dimos.utils.data import get_data; get_data('$reference')"
     folders+=("$store/${reference%%/*}")
   done
   $VM copy ait "${folders[@]}" dimos-data/
   echo "exit=$?"
   ```

   Wait up to 480 s. The five files are 4.0 GB. It took 89 to 91 s.

   | File | Size in bytes | Used by |
   |---|---|---|
   | `8a19846a0adf5755815fd039492c0255/go2_short.db` | 229855232 | 2.1, 7.5 |
   | `e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice.db` | 499990528 | 2.1 |
   | `d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office.db` | 2462744576 | 8.2 |
   | `8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.mcap` | 395534726 | 10.5 |
   | `d4ceef532f63b72ec2860003451df19b/mid360_shake_stairs/mid360_shake_stairs.pcap` | 362367838 | 8.5 |

4. Ask the image for each file by its reference. `go2_sim` is data of the image. The others are the recordings.

   ```bash
   # vm
   export DIMOS_DATA_DIR=~/dimos-data
   dimos bundle-exec python3 - <<'PY'
   from dimos.utils.data import get_data

   for name in (
       "f4a154d8be7ba9855c8292fde5e051dd/go2_sim",
       "8a19846a0adf5755815fd039492c0255/go2_short.db",
       "e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice.db",
       "d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office.db",
       "8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.mcap",
       "d4ceef532f63b72ec2860003451df19b/mid360_shake_stairs/mid360_shake_stairs.pcap",
   ):
       path = get_data(name)
       print(path.stat().st_size, path)
   PY
   echo "exit=$?"
   ```

   Wait up to 60 s.

Pass:

- Step 1 prints `exit=1`, `not_found=N` with N of 1 or more, and `No running DimOS instance`.
- Steps 2 and 3 print `exit=0`.
- Step 4 prints six lines and `exit=0`. Every path starts with `/home/tester/dimos-data/`. The last five sizes are the sizes in the table.

From here on, a `# vm` block that reads a recording starts with `export DIMOS_DATA_DIR=~/dimos-data`. Without the variable the image reads its own `opt/data`, which is what the other chapters test.

The folder is only read. Output that DimOS normally writes next to a recording goes to `~/.local/state/dimos`.

## 2.1 Replay mode (no hardware)

From release check 2.1. Time: about 5 minutes. Needs `go2_short.db` and `go2_bigoffice.db` from 2.0.

It proves that the Go2 stack plays a recording that the operator supplied, from start to end, with the viewer open, and that the stack turns the recorded lidar into a map. The first run uses the default recording and waits for its end. The second run names a longer recording and counts messages while it plays.

1. Start the replay of the default recording, `go2_short`, with the viewer.

   ```bash
   # vm
   cd ~/work
   export DIMOS_DATA_DIR=~/dimos-data
   dimos --replay run unitree-go2 --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 120 s. It took 11 to 27 s.

2. Wait for the end of the recording. It is 60 s long and plays once. Then read the log and stop.

   ```bash
   # vm
   cd ~/work
   for i in $(seq 36); do
     dimos log --all 2> /dev/null | grep -q "Replay finished" && break
     sleep 5
   done
   dimos log --all > log.txt 2>&1
   echo "started=$(grep -cE "Replay started +source=8a19846a0adf5755815fd039492c0255/go2_short path=$HOME/dimos-data/8a19846a0adf5755815fd039492c0255/go2_short.db" log.txt)"
   echo "finished=$(grep -cE "Replay finished +source=8a19846a0adf5755815fd039492c0255/go2_short" log.txt)"
   echo "viewer=$(grep -c "RerunWebSocketServer: viewer connected" log.txt)"
   echo "errors=$(grep -c "Traceback" log.txt)"
   echo "running=$(dimos status | grep -c "Blueprint: unitree-go2")"
   dimos stop; echo "exit=$?"
   ```

   Wait up to 240 s. It took 47 to 64 s.

3. Start the memory blueprint on the longer recording, without the viewer. The recording is 292 s long.

   ```bash
   # vm
   cd ~/work
   export DIMOS_DATA_DIR=~/dimos-data
   dimos --replay --replay-db e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice --viewer none run unitree-go2-memory --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 120 s. It took 11 to 32 s.

4. At once, count the messages of 15 s on four topics. `global_map` is made by the stack from the recorded lidar. Then read the log and stop.

   ```bash
   # vm
   cd ~/work
   for topic in odom color_image lidar global_map; do
     timeout -s INT 15 dimos topic echo /$topic > echo_$topic.txt 2>&1
     echo "$topic=$(grep -c '^[A-Z][A-Za-z0-9]*(' echo_$topic.txt)"
   done
   dimos log --all > log.txt 2>&1
   echo "started=$(grep -cE "Replay started +source=e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice path=$HOME/dimos-data/e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice.db" log.txt)"
   echo "recorder_off=$(grep -c "Replay mode active" log.txt)"
   echo "errors=$(grep -c "Traceback" log.txt)"
   dimos stop; echo "exit=$?"
   ```

   Wait up to 180 s. It took 63 to 65 s.

Pass:

- Steps 1 and 3 print `exit=0`.
- Step 2 prints `started=1`, `finished=1`, `viewer=1`, `errors=0`, `running=1` and `exit=0`.
- Step 4 prints `odom=N` with N of 100 or more, `color_image=N` with N of 70 or more, `lidar=N` with N of 35 or more and `global_map=N` with N of 5 or more.
- Step 4 prints `started=1`, `recorder_off=1`, `errors=0` and `exit=0`.

The counts were 255 to 265 for `odom`, 194 to 201 for `color_image`, 101 to 109 for `lidar` and 18 to 22 for `global_map`.

Known issues: none.

Cleanup:

```bash
# vm
dimos stop
```

## 2.2 MuJoCo simulation

From release check 2.2. Time: about 12 minutes.

The image holds the MuJoCo scene, the robot model and the walking policy. The Go2 simulation starts from them without network, shows its windows, and the robot walks to a goal. The G1 simulation is in [10.1](10_robots.md). The agentic blueprint is in [11.1](11_online.md).

1. Start the simulation with its windows. Wait up to 540 s. It took 26 to 160 s. The first start with the viewer after a boot is the slow one.

   ```bash
   # vm
   cd ~/work
   SECONDS=0; dimos --simulation run unitree-go2 --daemon > start.log 2>&1; echo "start exit=$? after ${SECONDS}s"
   tail -8 start.log
   ```

2. Look at what runs.

   ```bash
   # vm
   cd ~/work
   dimos status
   echo "viewer connected: $(dimos log --all | grep -c 'RerunWebSocketServer: viewer connected')"
   echo "mujoco window: $(xwininfo -root -tree | grep -c '"MuJoCo : unitree_go2_scene')"
   echo "viewer process: $(pgrep -f '[d]imos-viewer --connect' | wc -l)"
   echo "odom: $(timeout 60 dimos topic echo /odom 2> /dev/null | grep -c PoseStamped)"
   ```

   Wait up to 150 s. It took 65 s.

3. Take a screenshot and read it.

   ```bash
   # host
   release/app-image-testing/vm/vm.sh shot ait
   ```

4. Stop.

   ```bash
   # vm
   dimos stop; echo "stop exit=$?"
   sleep 5
   dimos status
   echo "left: $(pgrep -f '^/opt/dimos/[0-9]' | wc -l)"
   echo "mujoco window: $(xwininfo -root -tree | grep -c '"MuJoCo : unitree_go2_scene')"
   ```

   Wait up to 90 s. It took 11 s.

5. Start the simulation again without the viewer and send the robot 1.5 m ahead. The robot starts at x=-1.0, y=1.0. The second command takes 1 to 3 minutes.

   ```bash
   # vm
   cd ~/work
   SECONDS=0; dimos --viewer none --simulation run unitree-go2 --daemon > start.log 2>&1; echo "start exit=$? after ${SECONDS}s"
   dimos bundle-exec python3 ~/ait/go2_goto.py 0.5 1.0 300 2> /dev/null | tail -3
   echo "arrived lines: $(dimos log --all | grep -c 'arrived=True')"
   dimos stop; echo "stop exit=$?"
   ```

   Wait up to 540 s. It took 66 s.

Pass:

- Step 1 prints `start exit=0` and `start.log` has the lines `All modules started`, `Health check passed` and `DimOS running in background` near its end.
- Step 2: `dimos status` prints a `Run ID` that ends in `-unitree-go2` and `Blueprint: unitree-go2`. `viewer connected: 1`. `mujoco window:` is at least 1. The baseline is 2, because the X server lists the window and its frame. `viewer process: 1`. `odom:` is at least 1.
- Step 3: the screenshot shows a window titled `MuJoCo : unitree_go2_scene (unitree_go1 stand-in)` with a four-legged robot on a grey floor and office furniture. Behind it is the viewer window, with `rerun.io` in its top left corner and an orange `Software rasterizer` label. The MuJoCo window covers most of the viewer. Judge the viewer by what shows around it: its top bar and its side panels with text in them. The small `Keyboard Teleop` panel at the bottom right belongs to the viewer. The MuJoCo window is not black.
- Step 4: `Stopped with SIGTERM` and `stop exit=0`. Then `No running DimOS instance`, `left: 0` and `mujoco window: 0`.
- Step 5: `start exit=0`, a line that starts with `RESULT arrived`, `arrived lines:` at least 1, `stop exit=0`.

Known issues:

- `Shadowed render took ... ms of the 50 ms frame budget; disabling shadows` in the log. The VM renders on the CPU.
- `libEGL warning: egl: failed to create dri2 screen` in the log of the run without the viewer.
- With the viewer the simulation runs far below real time (about one odometry message per second). This is why step 2 asks for one message only and the goal is sent without the viewer. A goal that is sent with the viewer open ends with `initial rotation timed out`. Do not test that.
- In step 5 the log has `Robot is stuck. Replanning.` several times before the arrival. The simulation is slower than the planner expects. `go2_goto.py` sends the goal again when the planner gives up, so `attempts=2` or `attempts=3` in the `RESULT` line is still a pass.
- A screenshot taken in the first seconds after step 1 can show the viewer still empty. Take another one after 30 s before you judge it.
- Step 4: the log of the stopped run has `X Error of failed request:  GLXBadDrawable`, in some runs also `MuJoCo process did not stop gracefully, killing`, and in about half of the runs the kernel log has a crash of `python3`. The MuJoCo process crashes when its window goes away. `dimos stop` still prints `Stopped with SIGTERM` and nothing is left. [6.9](06_installation.md#69-nothing-crashed) counts these crashes at the end.

Cleanup:

```bash
# vm
dimos stop
```

## 2.4 Recording and playback

From release check 2.4. Time: about 8 minutes.

A run is recorded to `~/.local/state/dimos/recordings/<run-id>/memory.db`, the installed image's place for recordings. The recording is summarized, converted for Rerun and played back twice.

1. Record the simulation for 90 seconds.

   ```bash
   # vm
   cd ~/work
   dimos --record --viewer none --simulation run unitree-go2 --daemon > start.log 2>&1; echo "start exit=$?"
   dimos status | sed -n 's/.*Run ID: *//p' > run-id.txt; cat run-id.txt
   dimos log --all | grep -c "Recording to"
   sleep 90
   dimos stop; echo "stop exit=$?"
   ls -la ~/.local/state/dimos/recordings/"$(cat run-id.txt)"/
   ```

   Wait up to 360 s. It took 120 s.

2. Summarize it.

   ```bash
   # vm
   cd ~/work
   REC=~/.local/state/dimos/recordings/"$(cat run-id.txt)"/memory.db
   dimos mem summary "$REC" > summary.txt 2>&1; echo "summary exit=$?"
   grep -E "^│ (lidar|odom|color_image|global_costmap|tf) " summary.txt | cut -c1-70
   ```

   Wait up to 60 s. It took 2 s.

3. Convert it for Rerun. The command opens the stock Rerun viewer and returns. Close the viewer afterwards.

   ```bash
   # vm
   cd ~/work
   REC=~/.local/state/dimos/recordings/"$(cat run-id.txt)"/memory.db
   dimos mem rerun "$REC" > rerun.log 2>&1; echo "rerun exit=$?"
   tail -2 rerun.log
   ls -la "${REC%.db}.rrd"
   sleep 20
   echo "viewer process: $(pgrep -f 'rerun_cli/[r]erun' | wc -l)"
   pkill -f 'rerun_cli/[r]erun'; sleep 3
   echo "viewer process after: $(pgrep -f 'rerun_cli/[r]erun' | wc -l)"
   ```

   Wait up to 150 s. It took 30 s.

4. Play it back with the `replay` blueprint.

   ```bash
   # vm
   cd ~/work
   REC=~/.local/state/dimos/recordings/"$(cat run-id.txt)"/memory.db
   dimos --viewer none --replay-db "$REC" run replay --daemon > start.log 2>&1; echo "start exit=$?"
   echo "odom: $(timeout 20 dimos topic echo /odom 2> /dev/null | grep -c PoseStamped)"
   echo "color_image: $(timeout 20 dimos topic echo /color_image 2> /dev/null | grep -c Image)"
   dimos log --all | grep -c "Replay started"
   dimos stop; echo "stop exit=$?"
   ```

   Wait up to 300 s. It took 52 s.

5. Run the Go2 stack on the recording instead of a robot.

   ```bash
   # vm
   cd ~/work
   REC=~/.local/state/dimos/recordings/"$(cat run-id.txt)"/memory.db
   dimos --viewer none --replay --replay-db "$REC" run unitree-go2 --daemon > start.log 2>&1; echo "start exit=$?"
   echo "odom: $(timeout 20 dimos topic echo /odom 2> /dev/null | grep -c PoseStamped)"
   echo "global_costmap: $(timeout 30 dimos topic echo /global_costmap 2> /dev/null | grep -c -v Listening)"
   dimos log --all | grep -c "Replay started"
   dimos stop; echo "stop exit=$?"
   ```

   Wait up to 300 s. It took 65 s.

Pass:

- Step 1: `start exit=0`, a run id that ends in `-unitree-go2`, then `1`, `stop exit=0`, and `memory.db` is larger than 1 MB.
- Step 2: `summary exit=0` and five rows, one each for `lidar`, `odom`, `color_image`, `global_costmap` and `tf`. Each row has the stream, its type and then its number of items. That number is above 0.
- Step 3: `rerun exit=0`. `rerun.log` ends with a `wrote .../memory.rrd` line and an `opening .../memory.rrd in rerun` line. `memory.rrd` is larger than 1 MB. `viewer process: 1`, then `viewer process after: 0`.
- Step 4: `start exit=0`, `odom:` and `color_image:` are both at least 5, then `1`, then `stop exit=0`.
- Step 5: `start exit=0`, `odom:` at least 5, `global_costmap:` at least 1, then `1`, then `stop exit=0`.

Known issues:

- The recording is about 85 s long and does not loop. Steps 4 and 5 read the topics right after the start for that reason. If you rerun a step by hand, start it again first.

Cleanup:

```bash
# vm
dimos stop
pkill -f 'rerun_cli/[r]erun'
```

## Left out

- **2.3 DimSim browser simulation.** DimSim is not in the image.
