# 5. CLI and Python API

Needs the installed image and the desktop session of [6.1](06_installation.md#61-install-on-a-fresh-machine). All checks here use the Go2 simulation without the viewer, which starts in about 30 seconds.

Checks 5.2 to 5.5 run the agentic blueprint with its two modules that need an API key turned off: `--disable agent --disable speak-skill`. The MCP server and the skills stay. The agent itself is tested in [chapter 11](11_online.md).

Terminal programs (`dimos spy`, `dimos top`) have no terminal in a `# vm` block. The checks run them under `script`, which gives them one, stop them with `timeout`, and read what they drew. `timeout` then reports exit code 124. That is expected.

## 5.0 Command line basics

No release check of its own. Time: 1 minute.

The command line starts, lists its commands and blueprints, and reports cleanly when nothing runs.

1. Help, blueprint list and an unknown blueprint.

   ```bash
   # vm
   rm -rf ~/work/cli && mkdir -p ~/work/cli && cd ~/work/cli
   dimos --help > help.txt 2>&1; echo "help exit=$?"
   grep -c "Usage: dimos \[OPTIONS\] COMMAND \[ARGS\]" help.txt
   for c in run status stop log restart list show-config topic spy top rerun-bridge host mcp agent-send evals apriltag graph shell; do
     grep -aqE "^.{1,3} $c +" help.txt || echo "missing command $c"
   done
   dimos list > list.txt 2>&1; echo "list exit=$?"
   head -1 list.txt; grep -c '^  ' list.txt
   for b in unitree-go2 unitree-go2-cockpit unitree-go2-agentic unitree-g1 xarm7-planner-coordinator keyboard-teleop-xarm7; do
     grep -qx "  $b" list.txt || echo "missing blueprint $b"
   done
   dimos run no-such-blueprint > bad.txt 2>&1; echo "bad exit=$?"
   grep -c "Unknown blueprint or module: no-such-blueprint" bad.txt
   ```

   Wait up to 60 s. It took 10 s.

2. The commands of a running instance, with nothing running.

   ```bash
   # vm
   dimos status 2>&1; echo "status exit=$?"
   dimos stop 2>&1; echo "stop exit=$?"
   dimos restart 2>&1; echo "restart exit=$?"
   ```

Pass:

- Step 1 prints `help exit=0`, then `1`, and no line that starts with `missing command`.
- Step 1 prints `list exit=0`, then `Built-in blueprints:`, then a number of 150 or more (191 on image 0.0.16), and no line that starts with `missing blueprint`.
- Step 1 prints `bad exit=1`, then `1`.
- Step 2 prints exactly these six lines:

  ```text
  No running DimOS instance
  status exit=0
  No running DimOS instance
  stop exit=1
  No running DimOS instance to restart
  restart exit=1
  ```

Known issues:

- `dimos --version` does not exist. It prints `No such option: --version` and exits with 2. The version of the installed image is the target of the link `readlink /opt/dimos/current`.
- `dimos log` with nothing running shows the log of the last run and exits with 0. On a machine that never ran a blueprint it prints `No log files found` and exits with 1. The check does not test it, because the result depends on what ran before. Check 5.1 tests it after a run.

## 5.1 Daemon lifecycle

From release check 5.1. Time: about 4 minutes.

```bash
# vm
cd ~/work
dimos --viewer none --simulation run unitree-go2 --daemon > start.log 2>&1; echo "start exit=$?"
dimos status > status1.txt; echo "status exit=$?"; cat status1.txt
dimos log -n 50 > log50.txt; echo "log exit=$? lines=$(wc -l < log50.txt)"
timeout 10 dimos log -f > follow.txt 2>&1; echo "follow exit=$? lines=$(wc -l < follow.txt)"
dimos log --json -n 5 | head -1 | cut -c1-80
```

Wait up to 300 s. It took 38 s.

```bash
# vm
cd ~/work
SECONDS=0; dimos restart > restart.log 2>&1; echo "restart exit=$? after ${SECONDS}s"
dimos status > status2.txt; cat status2.txt
echo "odom: $(timeout 20 dimos topic echo /odom 2> /dev/null | grep -c PoseStamped)"
dimos stop; echo "stop exit=$?"
dimos status
echo "left: $(pgrep -f '^/opt/dimos/[0-9]' | wc -l)"
dimos log -n 5 | wc -l
```

Wait up to 420 s. It took 49 s.

Pass:

- `start exit=0`.
- `status exit=0`. `status1.txt` has the five fields `Run ID`, `PID`, `Blueprint: unitree-go2`, `Uptime` and `Log`, and the `Log` path starts with `/home/tester/.local/state/dimos/logs/`.
- `log exit=0` with at least 10 lines.
- `follow exit=124` with at least 10 lines. 124 means that `log -f` was still following when `timeout` ended it.
- The `--json` line starts with `{"event":`.
- `restart exit=0` within 300 s. The baseline is 21 s. `status2.txt` has `Blueprint: unitree-go2` and a `PID` and a `Run ID` that differ from `status1.txt`.
- `odom:` is at least 5.
- `Stopped with SIGTERM`, `stop exit=0`, `No running DimOS instance`, `left: 0`.
- The last line is `5`: `dimos log` still shows the log of the stopped run.

Known issues: none.

## 5.2 MCP CLI

From release check 5.2, in simulation. Time: about 4 minutes.

The skills are reachable through the MCP server on port 9990, and a skill moves the robot.

```bash
# vm
cd ~/work
dimos --viewer none --simulation run unitree-go2-agentic --disable agent --disable speak-skill --daemon > start.log 2>&1; echo "start exit=$?"
dimos mcp list-tools > tools.json 2>&1; echo "list-tools exit=$?"
dimos bundle-exec python3 -c 'import json; t = sorted(x["name"] for x in json.load(open("tools.json"))); print(len(t), "move_to" in t, "observe" in t)'
dimos mcp status > mcp-status.json 2>&1; echo "status exit=$?"
dimos bundle-exec python3 -c 'import json; s = json.load(open("mcp-status.json")); print("McpServer" in s["modules"], "GO2Connection" in s["modules"])'
dimos mcp call observe > observe.txt 2>&1; echo "observe exit=$?"; head -c 70 observe.txt; echo; wc -c < observe.txt
```

Wait up to 300 s. It took 35 s.

Then move 1 m ahead. The block first sleeps 30 s so the first map exists. The move takes up to 3 minutes.

```bash
# vm
cd ~/work
sleep 30
dimos mcp call move_to --arg x=1.0 --arg relative=true --timeout 300 > move.txt 2>&1; echo "move exit=$?"; cat move.txt
dimos stop; echo "stop exit=$?"
```

Wait up to 420 s. It took 60 s.

Pass:

- `start exit=0`.
- `list-tools exit=0` and the next line is a number of at least 15 followed by `True True`. The baseline is 20 tools.
- `status exit=0` and `True True`.
- `observe exit=0`. `observe.txt` starts with `{'type': 'image_url', 'image_url': {'url': 'data:image/jpeg;base64,` and is larger than 5000 bytes.
- `move exit=0` and `move.txt` starts with `Navigation goal reached. Robot is at x=`. The robot starts at x=-1.0, so the `x=` after `Robot is at` is above -0.8. The baseline is -0.25 to -0.5.
- `stop exit=0`.

Known issues:

- `Module ref unsatisfied because provider is disabled; installing no-op proxy` in the start output. That is the disabled agent.

Cleanup:

```bash
# vm
dimos stop
```

## 5.3 Python API

From release check 5.3, in simulation and without the image window. Time: about 4 minutes.

```bash
# vm
cd ~/work
dimos --viewer none --simulation run unitree-go2-agentic --disable agent --disable speak-skill --daemon > start.log 2>&1; echo "start exit=$?"
sleep 30
dimos bundle-exec python3 - 2> /dev/null <<'PY'
from dimos import Dimos

app = Dimos.connect()
print("modules", len(app.list_modules()))
print("skill", app.skills.move_to(x=1.0, relative=True))
image = app.peek_stream("color_image", timeout=5.0).to_opencv()
print("image", image.shape, "contrast", float(image.std()) > 5.0)
print("state", app.ReplanningAStarPlanner.get_state())
PY
echo "python exit=$?"
dimos status | grep -c "Blueprint: unitree-go2-agentic"
dimos stop; echo "stop exit=$?"
```

Wait up to 540 s. It took 88 s.

Pass:

- `start exit=0`.
- `modules` with a number of at least 10. The baseline is 14.
- `skill Navigation goal reached. Robot is at x=` with a value above -0.8. The robot starts at x=-1.0.
- `image (360, 640, 3) contrast True`.
- `state NavigationState.IDLE`.
- `python exit=0`, then `1`: leaving the Python client does not stop the blueprint.
- `stop exit=0`.

Known issues:

- The Python client can print zenoh warnings such as `Received ReplyData for unknown Query` to stderr. The block sends stderr to `/dev/null` for that reason.

Cleanup:

```bash
# vm
dimos stop
```

## 5.4 dimos shell

From release check 5.4, in simulation. Time: about 3 minutes.

`dimos shell` needs a terminal. `script` gives it one and the commands are typed in with pauses.

```bash
# vm
cd ~/work
dimos --viewer none --simulation run unitree-go2 --daemon > start.log 2>&1; echo "start exit=$?"
(sleep 45; printf 'print("STATE", app.ReplanningAStarPlanner.get_state())\n'; sleep 10; printf 'modules()\n'; sleep 10; printf 'exit\n'; sleep 5) \
  | timeout 240 script -qec "dimos shell" shell.txt > /dev/null 2>&1; echo "shell exit=$?"
grep -c "Attached to run .*(unitree-go2)" shell.txt
grep -c "STATE NavigationState.IDLE" shell.txt
grep -c "ReplanningAStarPlanner" shell.txt
dimos status | grep -c "Blueprint: unitree-go2"
dimos stop; echo "stop exit=$?"
```

Wait up to 480 s. It took 94 s.

Pass:

- `start exit=0` and `shell exit=0`.
- The three `grep` counts are at least `1`, `1` and `2`.
- Then `1`: leaving the shell does not stop the blueprint.
- `stop exit=0`.

Known issues:

- `WARNING: your terminal doesn't support cursor position requests (CPR).` in `shell.txt`. It comes from `script`.
- Tab completion is not tested.

Cleanup:

```bash
# vm
dimos stop
```

## 5.5 Module configuration

From release check 5.5, in simulation. Time: about 2 minutes.

```bash
# vm
cd ~/work
dimos --viewer none --simulation run unitree-go2-agentic --disable agent --disable speak-skill --mcpserver.port 9992 --daemon > start.log 2>&1; echo "start exit=$?"
ss -ltn | grep -E ':(9990|9992) ' | awk '{print $4}'
dimos mcp modules > modules.json 2>&1; echo "modules exit=$?"
dimos bundle-exec python3 -c 'import json; m = json.load(open("modules.json"))["modules"]; print("SpeakSkill" in m, "McpServer" in m, "ObserveSkill" in m)'
dimos stop; echo "stop exit=$?"
dimos run unitree-go2-agentic --help > run-help.txt 2>&1; echo "help exit=$?"; grep -c -- "--mcpserver.port" run-help.txt
```

Wait up to 300 s. It took 35 s.

The global settings and the blueprint help, with nothing started:

```bash
# vm
mkdir -p ~/work && cd ~/work
dimos show-config > show-config.txt 2>&1; echo "show-config exit=$?"
grep -E "^(simulation|viewer|transport):" show-config.txt
dimos --simulation --transport lcm --viewer none show-config | grep -E "^(simulation|viewer|transport):"
dimos run unitree-go2 --help > run-help.txt 2>&1; echo "run-help exit=$?"
grep -c "Blueprint configuration options:" run-help.txt
grep -c -- "--rerun-open, --rerunbridgemodule.rerun-open" run-help.txt
dimos --viewer none run unitree-go2 --help > run-help-none.txt 2>&1; echo "run-help-none exit=$?"
grep -c "rerunbridgemodule\." run-help-none.txt
```

Wait up to 120 s. It took 8 s.

Pass:

- `start exit=0`.
- Exactly one listening address: `127.0.0.1:9992`.
- `modules exit=0` and `False True True`.
- `stop exit=0`.
- `help exit=0` and a count of at least `1`.
- The second block prints `show-config exit=0`, then `simulation: `, `viewer: rerun` and `transport: zenoh`, then `simulation: mujoco`, `viewer: none` and `transport: lcm`.
- It prints `run-help exit=0`, then `1`, then `1`, then `run-help-none exit=0`, then `0`: without the viewer the blueprint has no Rerun bridge and so none of its options.

Known issues: none.

Cleanup:

```bash
# vm
dimos stop
```

## 5.6 Transports and topics

From release check 5.6. Time: 4 minutes.

`dimos topic echo`, `dimos topic send` and `dimos spy` work against a running simulation on Zenoh. Then the same simulation runs on LCM. Its start applies the multicast setup with sudo.

1. Start the simulation on Zenoh, the default transport.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   rm -f echo_*.txt spy*.txt send.txt
   dimos --simulation --viewer none run unitree-go2 --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 300 s. It took 24 s.

2. Echo the odometry for 10 s.

   ```bash
   # vm
   cd ~/work
   timeout 10 dimos topic echo /odom > echo_odom.txt 2>&1; echo "exit=$?"
   grep -c "^PoseStamped(pos=" echo_odom.txt
   ```

3. Echo `/cmd_vel` in the background and send 20 messages to it. The message turns the robot slowly on the spot.

   ```bash
   # vm
   cd ~/work
   systemd-run --user --unit ait-echo --collect bash -c 'exec /usr/local/bin/dimos topic echo /cmd_vel > ~/work/echo_cmd_vel.txt 2>&1'
   sleep 5
   for i in $(seq 1 20); do
     dimos topic send /cmd_vel 'Twist(Vector3(0, 0, 0), Vector3(0, 0, 0.1))' > send.txt 2>&1 || echo "send $i failed"
     sleep 0.5
   done
   sleep 2
   systemctl --user stop ait-echo
   head -1 send.txt
   echo "received=$(grep -c '^Twist' echo_cmd_vel.txt)"
   ```

   Wait up to 180 s. It took 50 s.

4. Run the spy on Zenoh for 12 s and read its table.

   ```bash
   # vm
   cd ~/work
   script -qfec "timeout -s INT 12 dimos spy --transport zenoh" spy_raw.txt < /dev/null > /dev/null 2>&1; echo "exit=$?"
   sed 's/\x1b\[[0-9;?<>=]*[a-zA-Z]//g' spy_raw.txt | tr '\r' '\n' > spy.txt
   row='(^| )zenoh +[0-9]+[.][0-9] +(-|[0-9]+ms|[0-9]+[.][0-9]s) +[0-9]+([.][0-9])?s +dimos(-domains/[A-Za-z0-9_.-]+)?/'
   grep -aE "$row(odom|color_image|lidar)( |$)" spy.txt | tail -3
   for topic in odom color_image lidar; do echo "$topic=$(grep -acE "$row$topic( |$)" spy.txt)"; done
   ```

5. Stop it. Start the simulation on LCM.

   ```bash
   # vm
   cd ~/work
   dimos stop; echo "stop exit=$?"
   dimos --transport lcm --simulation --viewer none run unitree-go2 --daemon > start_lcm.log 2>&1; echo "exit=$?"
   ip route show table all | grep -c "^224.0.0.0/4 dev lo"
   ip link show lo | grep -c "MULTICAST"
   sysctl -n net.core.rmem_max net.core.rmem_default
   ```

   Wait up to 300 s. It took 25 s.

6. Echo the odometry on LCM for 10 s. Then on Zenoh for 10 s, where nothing must arrive now.

   ```bash
   # vm
   cd ~/work
   timeout 10 dimos --transport lcm topic echo /odom > echo_odom_lcm.txt 2>&1; echo "exit=$?"
   grep -c "^PoseStamped(pos=" echo_odom_lcm.txt
   timeout 10 dimos topic echo /odom > echo_odom_zenoh.txt 2>&1; echo "exit=$?"
   grep -c "^PoseStamped(pos=" echo_odom_zenoh.txt
   ```

7. Run the spy on LCM for 12 s.

   ```bash
   # vm
   cd ~/work
   script -qfec "timeout -s INT 12 dimos spy --transport lcm" spy_lcm_raw.txt < /dev/null > /dev/null 2>&1; echo "exit=$?"
   sed 's/\x1b\[[0-9;?<>=]*[a-zA-Z]//g' spy_lcm_raw.txt | tr '\r' '\n' > spy_lcm.txt
   row='(^| )lcm +[0-9]+[.][0-9] +(-|[0-9]+ms|[0-9]+[.][0-9]s) +[0-9]+([.][0-9])?s +/'
   grep -aE "$row(odom|color_image|lidar)( |$)" spy_lcm.txt | tail -3
   for topic in odom color_image lidar; do echo "$topic=$(grep -acE "$row$topic( |$)" spy_lcm.txt)"; done
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints `exit=124`, then a number of 5 or more (measured 19 to 28).
- Step 3 prints no line with `failed`. It prints `Sent to /cmd_vel: Twist:`. It prints `received=` with a number from 1 to 20. See the known issue.
- Step 4 prints `exit=124`, then up to three rows with `zenoh`, `Hz`, `Max Gap` (in ms or s, or `-`), `Age` and a topic such as `dimos-domains/work-1a2b3c4d/odom` or the legacy `dimos/odom`. The counts for `odom=`, `color_image=` and `lidar=` are each at least 1.
- Step 5 prints `stop exit=0`, `exit=0`, then `1`, then `1`, then `67108864` twice.
- Step 6 prints `exit=124`, a number of 5 or more (measured 28 to 30), `exit=124` and `0`.
- Step 7 prints `exit=124`, then up to three rows with `lcm`, `Hz`, `Max Gap`, `Age` and a topic such as `/odom`. The counts for `odom=`, `color_image=` and `lidar=` are each at least 1.

Known issues:

- **`dimos topic send` loses messages.** It publishes once and closes at once. Of 20 sends, 3, 8, 10 and 12 arrived at the running `echo` in four runs. Only 0 of 20 is a failure.
- On the first LCM start `start_lcm.log` has `System configuration changes are recommended/required:` with four `sudo` lines (`ip link set lo multicast on`, `ip route add 224.0.0.0/4 dev lo`, two `sysctl -w net.core.rmem_...`) and then `System configuration completed.` DimOS applies them itself, because the VM has sudo without a password. On a later start in the same boot the lines are missing. Both are fine.
- `dimos spy` without `--transport` also watches LCM. Before the first LCM start of step 5 it prints `LCM self test failed!!` and `Check your routing tables and firewall settings`, and its table comes up only after more than 10 s. This is why step 4 names the transport. After step 5 the plain `dimos spy` comes up at once.

Cleanup:

```bash
# vm
systemctl --user stop ait-echo 2>/dev/null
dimos stop
```

## 5.7 dtop

From release check 5.7. Time: 2 minutes.

With `--dtop` the coordinator publishes resource statistics of its workers. The check reads that topic the way dtop does, and then starts the monitor itself, as `dimos top` and through a link named `dtop`.

1. Start the simulation with `--dtop`.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos --dtop --simulation --viewer none run unitree-go2 --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 300 s. It took 25 s.

2. Read three messages from the statistics topic.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/resource_stats.py
   ```

   Wait up to 60 s. It took 5 s.

3. Run the monitor for 10 s, first as `dimos top`, then through a link named `dtop`.

   ```bash
   # vm
   cd ~/work
   script -qfec "timeout -s INT 10 dimos top" top_raw.txt < /dev/null > /dev/null 2>&1; echo "exit=$?"
   sed 's/\x1b\[[0-9;?<>=]*[a-zA-Z]//g' top_raw.txt | tr '\r' '\n' > top.txt
   for m in coordinator GO2Connection PGOVoxelMapper CostMapper ReplanningAStarPlanner MovementManager; do echo "$m=$(grep -ac "$m" top.txt)"; done
   mkdir -p ~/work/bin && ln -sfn /opt/dimos/current/AppRun ~/work/bin/dtop
   script -qfec "timeout -s INT 10 $HOME/work/bin/dtop" dtop_raw.txt < /dev/null > /dev/null 2>&1; echo "exit=$?"
   sed 's/\x1b\[[0-9;?<>=]*[a-zA-Z]//g' dtop_raw.txt | tr '\r' '\n' > dtop.txt
   echo "dtop GO2Connection=$(grep -ac GO2Connection dtop.txt)"
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints `messages=3 coordinator_alive=True`, then `modules CostMapper GO2Connection MovementManager PGOVoxelMapper PatrollingModule ReplanningAStarPlanner WavefrontFrontierExplorer`, then `PASS`.
- Step 3 prints `exit=124`, then six lines `<name>=<number>` with a number of 1 or more each (measured 17), then `exit=124` and `dtop GO2Connection=` with a number of 1 or more (measured 18).

Known issues:

- `dimos topic echo /resource_stats` prints nothing. The statistics are a Python dict, and `echo` only decodes typed messages. Not a failure.

Cleanup:

```bash
# vm
dimos stop
```

## 5.8 Rerun viewer modes

From release check 5.8. Time: 5 minutes.

Three ways to get at the Rerun data without the DimOS Viewer window: the web viewer, a saved `.rrd` file, and a bridge that is started on its own next to a run without a viewer. The release check uses a replay. The image has no recordings, so this uses the simulation.

The page of the web viewer is checked over HTTP only. See the known issues.

1. Web viewer. Close Firefox, then start the simulation with `rerun-open web`.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   pkill -f '[f]irefox'; sleep 2
   dimos --simulation run unitree-go2 --rerunbridgemodule.rerun-open web --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 300 s. It took 40 s.

2. Read the log line and fetch the page and its files.

   ```bash
   # vm
   dimos log --all | grep -c "Rerun web viewer ready at http://localhost:9878/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A"
   dimos bundle-exec python3 ~/ait/rerun_check.py web
   ```

3. Close the browser, then stop.

   ```bash
   # vm
   pkill -f '[f]irefox'; sleep 2
   dimos stop; echo "stop exit=$?"
   ```

   Wait up to 90 s. It took 5 s.

4. Saved file. Start with `rerun-open none` and `rerun-save true`, let it run for 20 s, stop.

   ```bash
   # vm
   cd ~/work
   dimos --simulation run unitree-go2 --rerunbridgemodule.rerun-open none --rerunbridgemodule.rerun-save true --daemon > start.log 2>&1; echo "exit=$?"
   sleep 20
   dimos status | awk '/Run ID/ {print $3}' > run_id.txt
   dimos stop; echo "stop exit=$?"
   ```

   Wait up to 300 s. It took 60 s.

5. Read the file with the image's Rerun package.

   ```bash
   # vm
   cd ~/work
   RRD=~/.local/state/dimos/recordings/$(cat run_id.txt)/rerun.rrd
   dimos log --all | grep -c "Saving the Rerun stream.*path=$RRD"
   stat -c %s "$RRD"
   dimos bundle-exec python3 ~/ait/rerun_check.py entities "$RRD" /world/color_image /world/odom /world/lidar /world/global_map /world/global_costmap
   ```

6. Bridge on its own. Start the simulation with `--viewer none`. Start `dimos rerun-bridge` next to it, with the web viewer and with saving on, and let it run for 25 s.

   ```bash
   # vm
   cd ~/work
   dimos --simulation --viewer none run unitree-go2 --daemon > start.log 2>&1; echo "exit=$?"
   systemd-run --user --unit ait-bridge --collect /usr/local/bin/dimos rerun-bridge --rerun-open web --rerun-save true
   sleep 25
   dimos bundle-exec python3 ~/ait/rerun_check.py web | tail -1
   journalctl --user -u ait-bridge --since "-60s" --no-pager -o cat | grep -c "bridge listening on Zenoh"
   ```

   Wait up to 300 s. It took 50 s.

7. Stop the bridge with Ctrl+C (SIGINT to its main process), close the browser, read the file it saved, stop the simulation.

   ```bash
   # vm
   cd ~/work
   systemctl --user kill --kill-whom=main --signal=SIGINT ait-bridge; sleep 5
   systemctl --user is-active ait-bridge
   pkill -f '[f]irefox'
   RRD="$(ls -t ~/.local/state/dimos/recordings/*/rerun.rrd | head -1)"
   echo "$RRD"
   dimos bundle-exec python3 ~/ait/rerun_check.py entities "$RRD" /world/color_image /world/odom
   dimos stop; echo "stop exit=$?"
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints `1`, then `page status=200 viewer=True`, a line for `re_viewer.js` and one for `re_viewer_bg.wasm` with `status=200`, then `PASS`.
- Step 3 prints `stop exit=0`.
- Step 4 prints `exit=0` and `stop exit=0`.
- Step 5 prints `1`, then a size above 100000 (measured 1.8 to 2.3 MB), then `entities` with a number of 15 or more (measured 23), the list of them, and `PASS`. `PASS` means the list has `/world/color_image`, `/world/odom`, `/world/lidar`, `/world/global_map` and `/world/global_costmap`.
- Step 6 prints `exit=0`, `PASS` and a number of 1 or more.
- Step 7 prints `inactive`, then a path whose folder name is a time stamp such as `20261128-093828` (the bridge has no run id), then `entities` with a number of 5 or more (measured 10 and 11), the list of them, and `PASS`. `PASS` means the list has `/world/color_image` and `/world/odom`. It prints `stop exit=0`.

Known issues:

- `RerunWarning: RRD file has no footer/manifest: ... This is a legacy format` from the reader in steps 5 and 7. The file that `rerun --save` writes has no footer. The reader reads it anyway. Not a failure.
- With `rerun-open web` DimOS asks the desktop to open the page in Firefox. In the VM that is not reliable: the tab stayed dark (the page draws with WebGL and the VM has no GPU), and in 2 of 6 starts Firefox came up without the page. This is why the check looks at the HTTP replies and at the saved file, takes no screenshot and does not ask for a browser.
- In steps 1 and 4 the simulation opens its `MuJoCo` window, because the viewer is not `none`. Not a failure.
- **`dimos stop` while the browser of the web viewer is open.** Step 3 closes Firefox first. With the Firefox that DimOS started still open, `dimos stop` prints `Escalated to SIGKILL after SIGTERM timeout` and takes 31 to 35 s (2 of 2 tries). With Firefox closed first it prints `Stopped with SIGTERM` after 4 to 5 s (4 of 4).
- The bridge of step 6 logs `System configuration changes are recommended/required:` with four `sudo` lines about multicast and socket buffers when check 5.6 did not run before it. It only reports them. Not a failure.

Cleanup:

```bash
# vm
systemctl --user stop ait-bridge 2>/dev/null
pkill -f '[f]irefox'
dimos stop
```

## 5.9 Blueprint graph and docs site

From release check 5.9. Time: 1 minute.

Neither command can do its work on an installed image: `dimos graph` needs Graphviz and `dimos docs` needs a checkout. The check pins that both say so and exit, without a traceback.

1. Run both.

   ```bash
   # vm
   mkdir -p ~/work/cli && cd ~/work/cli
   rm -f go2.svg
   dimos graph unitree-go2 --output go2.svg > graph.txt 2>&1; echo "graph exit=$?"
   cat graph.txt; ls go2.svg 2>&1
   timeout 20 dimos docs > docs.txt 2>&1; echo "docs exit=$?"
   cat docs.txt
   grep -c "Traceback" graph.txt docs.txt
   ```

   Wait up to 60 s. It took 8 s.

Pass:

- It prints `graph exit=1` and the line `Graphviz executable 'dot' was not found on PATH. Install Graphviz with 'sudo apt install graphviz' (Ubuntu/Debian) or 'brew install graphviz' (macOS).`
- `ls` reports that `go2.svg` does not exist.
- It prints `docs exit=1` and the two lines `No mkdocs.yml found. The docs are built from a source checkout;` and `read them online at https://docs.dimensional.org/`.
- It prints `graph.txt:0` and `docs.txt:0`.

## 5.10 Host daemon

From release check 5.10. Time: 1 minute.

A Host starts in the foreground with a name and a tag from the environment. `doctor`, `ls` and `describe` find it. After it stops, `ls` finds nothing. No blueprint runs.

1. Start the Host as a user unit and wait until it answers.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos host ls
   systemd-run --user --unit ait-host --collect -E HOST__NAME=lab -E HOST__TAGS=release-test /usr/local/bin/dimos host start --foreground
   for i in $(seq 1 30); do dimos host ls | grep -q "^lab " && break; sleep 1; done
   echo "tries=$i"
   journalctl --user -u ait-host --since "-60s" --no-pager -o cat | grep "Host up" | tail -1
   ```

   Wait up to 120 s. It took 5 s.

2. Ask it.

   ```bash
   # vm
   version=$(readlink /opt/dimos/current); echo "image version=$version"
   dimos host doctor; echo "doctor exit=$?"
   dimos host ls; echo "ls exit=$?"
   dimos host describe lab; echo "describe exit=$?"
   ```

   Wait up to 60 s. It took 8 s.

3. Stop it and list again.

   ```bash
   # vm
   systemctl --user stop ait-host; echo "unit stop exit=$?"
   dimos host ls; echo "ls exit=$?"
   ls ~/.config/dimos/host.env 2>&1
   ```

Pass:

- Step 1 first prints `No dimos Hosts answered (tried 0 router(s))`. It prints `tries=` with a number below 30. Its last line has `Host up`, `name=lab`, `listen=['tcp/127.0.0.1:7447']` and `'release-test': ''`.
- Step 2 first prints `image version=<version>`, where `<version>` is the installed image version. `doctor` prints exactly these ten lines, then `doctor exit=1`:

  ```text
  OK    Host config (HOST__* in the environment or .env) is valid
  OK    Host identity is readable
  OK    The configured Host port is free or held by this Host
  WARN  Other machines can reach this Host  (Only this machine can reach it: dimos host config listen=iface/<name>)
  WARN  Code revision is a clean git commit, so Hosts can match on it  (not a commit: <version>)
  FAIL  The dimos-host systemd user unit is installed and enabled  (not installed)
  SKIP  The installed systemd unit matches this checkout  (unit not installed)
  SKIP  Lingering is on, so the unit starts at boot without a login  (unit not installed)
  OK    The local Host is running and answers on its router
  OK    The running Host serves this checkout's code revision
  ```

- `ls` prints a table with one Host: name `lab`, tags that include `arch=x86_64`, `cpus=8`, `ram_gb=15` and `release-test`, address `tcp/127.0.0.1:7447`, revision `<version>`, runs `-`. Then `ls exit=0`.
- `describe lab` prints five lines that start with `Host ID:` (32 hex digits), `Name:          lab`, `Tags:` (includes `release-test`), `Revision:      <version>` and `Runs:          -`. Then `describe exit=0`.
- Step 3 prints `unit stop exit=0`, `No dimos Hosts answered (tried 0 router(s))` and `ls exit=0`. `host.env` does not exist: a Host that is started this way writes no settings.

Known issues:

- `doctor exit=1` and the `FAIL` line are expected. Only `dimos host install` sets up the systemd unit, and the check does not install one. The release plan expects four lines that are not `OK`. The image has a fifth, the `WARN` about the code revision, because an installed image has no git commit.
- The tags `free_cpus` and `free_ram_gb` change with the load. `free_cpus=0` right after a simulation is normal.

Cleanup:

```bash
# vm
systemctl --user stop ait-host 2>/dev/null
```

## Left out

- **5.6, `dimos spy` without `--transport`.** Slow to come up before the LCM setup exists, see the known issue of 5.6.
- **5.8, opening the saved `.rrd` in the viewer.** A window that needs judgement. The check reads the file instead.
- **5.9, the SVG and the docs site.** They need Graphviz and a checkout with the docs group. The check pins the two refusals.
- **5.11 Native module examples.** They need Nix and the `examples` folder of a checkout.
- **5.12 External blueprint packages.** Needs `uv pip install` into the Python environment. The image is read-only, has no `uv`, and the packaging README names no way to add a package.
- **5.13 Cold-cache arm startup.** Converted, in [chapter 3](03_manipulation.md).
- **5.14 Cloud sign-in and data.** Needs a Dimensional cloud account.
