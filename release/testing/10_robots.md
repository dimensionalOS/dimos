# 10. Other robots

Go2 hardware checks are in [hardware](09_hardware.md). This checklist covers the G1, several Go2s at once, the Go2 over DDS and the FlowBase. Simulation and replay checks need no robot. Hardware checks name what they need.

## 10.3 G1 on hardware

Needs a G1 and a computer on its network (`192.168.123.x`), see the [G1 guide](../../docs/platforms/humanoid/g1/index.md). Support the robot while it starts, with a gantry or a spotter.

```bash
uv run dimos run unitree-g1
# In another terminal:
uv run dimos topic echo /fsm_id
uv run dimos topic send /fsm_command 'String("damp")'
uv run dimos topic send /fsm_command 'String("start")'
uv run dimos topic send /cmd_vel 'Twist(Vector3(0.2, 0, 0), Vector3(0, 0, 0))'
```

Then stop it and run `uv run dimos run unitree-g1 --choice Controller=joints`.

Expected result: `fsm_id` changes after each `fsm_command`, the G1 steps forward on `cmd_vel` and stops about a second later. With `Controller=joints` the robot damps and `joint_state` reports 29 joints.

## 10.4 Multiple Go2s

No robot is needed. In simulation the IP count sets the number of robots, and the simulated motion does not use those robot addresses. Zenoh may still warn that it cannot connect to the listed IPs.

```bash
ROBOT_IPS=10.0.0.1,10.0.0.2 uv run dimos --simulation run unitree-go2-multi-teleop
# In another terminal:
uv run dimos topic echo /robot0/odom
```

* Two MuJoCo windows open, with teleop windows titled `robot0/keyboardteleop` and `robot1/keyboardteleop`.
* Focus one teleop window and hold W. Only that robot walks. Repeat with the other window.

Expected result: each teleop window drives only its own robot, and the echo prints poses from robot0 only.

## 10.5 Go2 over DDS on the Jetson

Needs a Go2 whose Jetson has a dimos checkout and nix, a Mid-360 on the robot, the dimos Host running on the Jetson (see the [Host daemon check](05_cli-and-api.md#510-host-daemon)), and a laptop that reaches the Jetson on port 7447. Without the Host `go2-nav` stops with `no Host router on this machine`.

A Host listens only on loopback by default, and then the laptop viewer shows no camera or map. If `uv run dimos host config` prints `listen` as `tcp/127.0.0.1:7447`, open the Host with the first two commands below. `tcp/0.0.0.0` listens on every interface, and `go2-nav` still reaches the Host on loopback. With `iface/<name>` as the first endpoint `go2-nav` stops with `the Host router listens on ...`. Anyone who reaches port 7447 can run code on the Jetson, so use a network you trust. `uv run dimos host config listen=` and a restart close the Host again.

```bash
# On the Jetson:
uv run dimos host config listen=tcp/0.0.0.0
uv run dimos host restart   # also starts a Host that is not running
uv run dimos run go2-nav --mid360.lidar-ip <lidar-ip>
# On the laptop:
uv run dimos --zenoh-connect tcp/<robot-ip>:7447 run go2-nav-viewer
# No hardware: play a recorded Go2 DDS session.
uv run dimos mem rerun 8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.mcap --seconds 60
```

* Hardware: the DimOS Viewer shows the camera, the odometry and the surface map. Click a point in the 3D view. The robot drives there.
* Recording: `mem rerun` opens the stock "Rerun Viewer", separate from the DimOS Viewer. The command returns after conversion. `--seconds 60` limits the recording data converted, not how long the viewer stays open. Close the viewer window by hand before the next check. Ctrl+C and `dimos stop` do not close it after the command has returned.

The recording step downloads `go2_dds_stairs.mcap` if needed (about 395 MB) into the data store, `~/.cache/dimos/data`, and writes `~/.local/state/dimos/8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.rrd` on each run (about 44 MB for this command). Both files remain after the viewer closes, using about 439 MB in total. If you need to reclaim that space, remove the `.rrd` file after closing the viewer, and run `dimos cache clean` to remove downloaded data.

Expected result: the robot reaches the clicked goal, and the recording plays its point cloud, odometry and camera in Rerun.

## 10.6 FlowBase holonomic base

Needs the lab FlowBase powered on, with its controller reachable from the laptop at `172.6.2.20:11323`. There is no mock or simulated FlowBase.

```bash
uv run dimos run coordinator-flowbase-keyboard-teleop
```

* The log prints `Connected to FlowBase at 172.6.2.20:11323` and a "Keyboard Teleop" window opens.
* With the window focused, W and S drive forward and back, Q and E strafe left and right, and A and D turn left and right. Space stops the base.

Expected result: the base moves in the direction of each key, and it stops when the keys are released or Space is pressed.
