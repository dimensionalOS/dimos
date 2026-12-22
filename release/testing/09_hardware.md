# 9. Hardware checks

The Go2 checks require a connected robot and room to perform the described movements. Agentic checks need the configured credentials. Audio checks need a microphone and speakers. The camera checks need a webcam, a RealSense and a Luxonis OAK-D. Follow the [Go2 setup guide](../../packages/dimos-unitree/docs/platforms/quadruped/go2/index.md) and the shared setup in the release testing plan.

Run each foreground blueprint separately. Use another terminal for commands that interact with it, and stop it before moving to the next check.

## 9.1 Test launching multiple blueprints

```bash
uv run dimos run unitree-go2 keyboard-teleop
```

Expected result: the Keyboard Teleop window drives the robot, and after Ctrl+C on `dimos` the robot lies down.

## 9.2 Commanding the robot from rerun

```bash
uv run dimos run unitree-go2
```

* Click on a point on the 3D view in the Rerun window. The robot should travel there.
* Control the robot with WASD. (This is a bit finicky.)

Expected result: the robot walks to the clicked point, and WASD drives it.

## 9.3 Agentic movement skills

```bash
uv run dimos run unitree-go2-agentic
# In another terminal:
uv run humancli
```

Type "move forward 2 meters" in `humancli`, then "move back 3 meters".

Expected result: the robot performs each requested movement.

## 9.4 dimos agent-send

```bash
uv run dimos run unitree-go2-agentic
# In another terminal:
uv run dimos agent-send "move forward 4 meters"
uv run dimos agent-send "say hello"
```

Expected result: the robot moves forward, both commands appear in `humancli` when it is running, and the greeting plays through the speakers.

## 9.5 Audio commands

Needs a microphone.

```bash
uv run dimos run unitree-go2-agentic-cockpit
```

* Open http://127.0.0.1:7780/, hold the talk button next to the chat input, say "please rotate 180 degrees", and release.

Expected result: the transcript shows the text and the robot turns about 180 degrees.

## 9.6 Follow person

Needs a person in the camera view and `ALIBABA_API_KEY` with access to the `qwen-vl-max` model used by `follow_person` for its initial detection. The agent often starts `look_out_for` first, which detects with the local Moondream model on the GPU and passes its detection to `follow_person`. In that case Qwen is not called.

```bash
uv run dimos run unitree-go2-agentic
# In another terminal, once the agent is up:
uv run dimos agent-send "follow the person wearing ..."
```

Replace `...` with a description of the person present.

Expected result: the robot follows that person.

## 9.7 Sport commands

```bash
uv run dimos run unitree-go2-agentic
# In another terminal:
uv run dimos agent-send "show the heart symbol"
```

Expected result: the robot performs the requested gesture.

## 9.8 demo-camera

```bash
uv run dimos run demo-camera
```

Expected result: the webcam feed appears in Rerun, drawn on the camera frustum in the 3D view. If the view only shows the lines of the frustum, scroll to zoom out until the picture comes into view.

## 9.9 Go2 discovery and connection

Needs a Bluetooth adapter and the Unitree account the robot is bound to. Go2 firmware 1.1.15 and newer needs the AES-128 key.

```bash
uv run dimos go2tool discover
uv run dimos go2tool connect-wifi --ssid <wifi> --password <password>
uv run dimos go2tool discover
uv run unitree-fetch-aes-key --email <email> --device-type Go2 --sn <serial>
GO2CONNECTION__AES_128_KEY=<key> uv run dimos --robot-ip <ip> run unitree-go2
```

* `connect-wifi` scans for 5 seconds, lists the robots it found and asks `Select device`. Press Enter to take the only one.
* `unitree-fetch-aes-key` asks for the password of the Unitree account.

Expected result: the first `discover` lists the robot as a BLE row with its serial. `connect-wifi` prints "Provisioned." with the serial. The second `discover` also lists a LAN row with the robot's IP. The key tool prints a box with the `Key` line. `unitree-go2` connects with that key.

## 9.10 Go2 rage mode

Clear the area first. Rage mode drives at up to about 2.5 m/s.

```bash
uv run dimos run unitree-go2-webrtc-rage-keyboard-teleop
```

Expected result: WASD drives the robot noticeably faster than the normal keyboard teleop.

## 9.11 Go2 drive and record

```bash
uv run dimos --record run unitree-go2-joystick-record
uv run dimos --replay-db recordings/<run-id>/memory.db run replay
```

* Drive with W/S, A/D and Q/E in the keyboard window, then press Ctrl+C. The "Recording to ..." log line names the recording.

Expected result: Rerun shows the camera, the lidar and a `cmd_vel` plot that moves while you drive. The replay plays the drive back without the robot.

## 9.12 RealSense camera

Needs an Intel RealSense D4xx on USB 3. The first start builds the capture binary with nix.

```bash
uv run dimos run real-sense-camera-vis --enable-pointcloud true
```

Expected result: Rerun shows live Color, Depth, ir_left and ir_right panes, and the 3D view shows the colored point cloud in front of the camera. If no camera is found, the log shows "RealSense start: Config cannot be resolved by any active devices / stream combinations." and the blueprint keeps running with an empty viewer.

## 9.13 OAK camera

Needs a Luxonis OAK-D (RVC2, for example an OAK-D S2) and its SDK, which a checkout has (`dimos-hardware[oak]` from PyPI). On Linux the user needs the Luxonis udev rule (see `packages/dimos-hardware/python/dimos/hardware/sensors/camera/oak/README.md`).

```bash
uv run dimos run oak-camera-vis --enable-pointcloud true
```

* Stop it with Ctrl+C and run the same command again at once.

Expected result: the log shows "OAK streaming" with the device name and the USB speed, and Rerun shows live Color and Depth panes and the colored point cloud in front of the camera in 3D. Run again right after the stop, it streams again within a minute. If no camera is found, the log repeats "OAK not ready, trying again" and the blueprint keeps running with an empty viewer.
