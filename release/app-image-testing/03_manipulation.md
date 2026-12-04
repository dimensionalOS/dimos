# 3. Manipulation

Needs the installed image and the desktop session. No arm, no network, no GPU. The robot descriptions come from the image (`/opt/dimos/current/opt/robot_assets`), so nothing is cloned. The screen must be 1280x800, the size of a new clone.

The checks read and move the arms with `~/ait/arm_check.py`. It talks to the running blueprint through the Python API (`Dimos.connect()`, `dimos.manipulation.sdk.Arm`) and ends with `RESULT ok` or `RESULT failed: ...`. The planning viewer is Viser at http://127.0.0.1:8095. `curl` is not installed in the VM, so the helper fetches the page. With a keyboard blueprint the helper's output has two lines from pygame near its top (`pygame 2.6.1 ...` and `Hello from the pygame community...`). Ignore them.

The release plan starts the xArm and Lite6 blueprints "without an arm address". In this version that needs `--choice arm=mock`. The commands below have it.

## 3.1 Motion planning in Viser

From release check 3.1. Time: about 1 minute, about 2 minutes when it is the first arm start after the install.

The Lite6 planner starts on a mock arm and serves Viser. The arm is moved through the SDK (`Arm.from_app`, `joints`, `move_joints`), by a joint-space plan over RPC (`plan_to_joints`, `preview_plan`, `execute`), in a straight line (`move_linear`, the Cartesian planner) and to a pose (`move_pose`, inverse kinematics plus a joint-space plan). These calls stand in for the Plan, Preview and Execute buttons of the Viser panel.

1. Start the planner on the mock arm.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos run lite6-planner-coordinator --choice arm=mock --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 67 to 78 s on the first two starts after the install and 14 to 18 s after that.

2. Read the state and move the arm.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/arm_check.py cartesian
   ```

   Wait up to 60 s. It took 7 to 11 s. The output of a good run:

   ```text
   viser url=http://127.0.0.1:8095 status=200
   joint_state joints=6 names=arm/joint1,arm/joint2,arm/joint3,arm/joint4,arm/joint5,arm/joint6
   arm group=manipulator joints=6 gripper=none x=0.0870 y=-0.0000 z=0.0700
   move_joints group=manipulator status=COMPLETED error_rad=0.0000
   plan_to_joints group=manipulator status=SUCCEEDED RoboPlan path found
   preview_plan group=manipulator status=SUCCEEDED
   execute group=manipulator status=COMPLETED error_rad=0.0000
   move_linear group=manipulator status=COMPLETED dz=0.0500
   move_pose group=manipulator status=COMPLETED dy=0.0491
   RESULT ok
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 ends with `RESULT ok`.
- Step 2 has the line `viser url=http://127.0.0.1:8095 status=200`.
- Step 2 has one line each that starts with `move_joints`, `plan_to_joints`, `preview_plan`, `execute`, `move_linear` and `move_pose`.

Known issues:

- `MockJointConnection: no command in 0.1 s, halting` in `start.log` and in the log, many times. The mock arm says that nothing commands it. Not a failure.
- Without `--choice arm=mock` the start ends with `Error: Invalid blueprint configuration: xarmconnection.ip: Field required` and exit code 2. That is the real arm asking for its address. Not a failure of the image.

Not converted: dragging the target gizmo and the "Feasibility: feasible" label in the browser. The calls above run the same planner.

Cleanup:

```bash
# vm
dimos stop
```

## 3.2a Keyboard teleop of the mock xArm7

From release check 3.2. Time: about 2 minutes.

The xArm7 keyboard blueprint starts on a mock arm and opens the "Keyboard Teleop" window. Keys typed into the window move the end effector and the gripper.

1. Start the blueprint.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos run keyboard-teleop-xarm7 --choice arm=mock --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 26 to 30 s.

2. Find the window and read the arm. The first command prints the point to click, the middle of the window.

   ```bash
   # vm
   xwininfo -root -tree | awk '/"Keyboard Teleop": \("dimos"/ {split($NF, a, "+"); print "click", a[2] + 300, a[3] + 200}'
   dimos bundle-exec python3 ~/ait/arm_check.py
   ```

   Wait up to 60 s. It took 5 to 8 s. On a 1280x800 screen the first line is `click 640 437`. The `arm` line of a good run:

   ```text
   arm group=manipulator joints=7 gripper=1.00 x=0.2060 y=0.0000 z=-0.0515
   ```

3. Click the window at the point from step 2 and hold W for 2 s. W is +X at 0.05 m/s. Put the two numbers of the `click` line in place of `640 437` when they differ.

   ```bash
   # host
   VM=release/app-image-testing/vm/vm.sh
   $VM mouse ait click 640 437; sleep 1; $VM keys ait 11; sleep 2; $VM keys ait 91; sleep 1
   ```

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/arm_check.py | grep '^arm'
   ```

4. Press `]`, which closes the gripper. Wait 2 s and read the arm.

   ```bash
   # host
   release/app-image-testing/vm/vm.sh keys ait 1b 9b; sleep 2
   ```

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/arm_check.py | grep '^arm'
   ```

5. Press `[`, which opens the gripper. Wait 2 s and read the arm.

   ```bash
   # host
   release/app-image-testing/vm/vm.sh keys ait 1a 9a; sleep 2
   ```

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/arm_check.py | grep '^arm'
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints a `click X Y` line and ends with `RESULT ok`. It has the lines `viser url=http://127.0.0.1:8095 status=200` and `joint_state joints=8 ...`.
- Step 3: `x` is at least 0.05 larger than in step 2. Measured: `x` went from 0.2060 to 0.31 when the key was held for 2 s, and to 0.72 on a busy host, where the release came late. How far it goes depends on how long the host takes to send the release.
- Step 4: the `arm` line has `gripper=0.00`. `x` is the same as in step 3.
- Step 5: the `arm` line has `gripper=1.00`.

Known issues:

- `MockJointConnection: no command in 0.1 s, halting` in the log, as in 3.1. Not a failure.

Cleanup:

```bash
# vm
dimos stop
```

## 3.2b The other arms on mock hardware

From release check 3.2. Time: about 7 minutes.

Each arm blueprint of the release check starts offline from the robot descriptions in the image, publishes its joint state and serves Viser. The keyboard blueprints open their window. The planner blueprints plan and execute a move of each arm. The xArm and Lite6 run on the mock connection, the Piper runs in MuJoCo, and the OpenYAM and OpenArm blueprints use the mock connection that `--simulation` gives them.

Do steps 1 to 3 for each row of this table. `START` is the start command, `MODE` is the argument of the helper. You may send the three blocks from a host script, one row after the other.

| Row | START | MODE | Window | `joint_state joints=` | `arm group=` lines |
|---|---|---|---|---|---|
| xarm6 | `dimos run keyboard-teleop-xarm6 --choice arm=mock` | `state` | yes | 7 | `manipulator` |
| lite6 | `dimos run keyboard-teleop-lite6 --choice arm=mock` | `state` | yes | 6 | `manipulator` |
| piper | `dimos --simulation run keyboard-teleop-piper` | `state` | yes, and MuJoCo | 7 | `manipulator` |
| openyam | `dimos --simulation run keyboard-teleop-openyam` | `state` | yes | 7 | `manipulator` |
| openyam-planner | `dimos --simulation run keyboard-teleop-openyam-planner --visualization.backend viser` | `state` | yes | 7 | `manipulator` |
| openyam-coordinator | `dimos --simulation run openyam-planner-coordinator --visualization.backend viser` | `joints` | no | 7 | `manipulator` |
| dual-openyam | `dimos --simulation run dual-openyam-planner-coordinator --visualization.backend viser` | `joints` | no | 14 | `left_manipulator`, `right_manipulator` |
| openarm | `dimos --simulation run openarm-planner-coordinator --visualization.backend viser` | `joints` | no | 16 | `left_arm`, `right_arm` |

1. Start the blueprint of the row.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   START --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 11 to 30 s.

2. Count the teleop windows and the MuJoCo windows, then run the helper.

   ```bash
   # vm
   xwininfo -root -tree | grep -c '"Keyboard Teleop": ("dimos"'
   xwininfo -root -tree | grep -c '"MuJoCo : [^"]*": ("MuJoCo"'
   dimos bundle-exec python3 ~/ait/arm_check.py MODE
   ```

   Wait up to 90 s. It took 2 to 15 s.

3. Stop it.

   ```bash
   # vm
   cd ~/work
   dimos stop > stop.log 2>&1; echo "exit=$?"
   dimos status
   ```

   Wait up to 60 s. It took 2 to 6 s.

Pass, for each row:

- Step 1 prints `exit=0`.
- Step 2: the first line is `1` when the row says "yes" under Window and `0` when it says "no". The second line is `1` for the row `piper` (its window is "MuJoCo : piper_scene") and `0` for every other row.
- Step 2 ends with `RESULT ok` and has the line `viser url=http://127.0.0.1:8095 status=200`.
- Step 2: the `joint_state joints=` number and the groups of the `arm group=` lines are those of the row.
- Rows with `joints`: each arm has a `move_joints ... status=COMPLETED`, a `plan_to_joints ... status=SUCCEEDED`, a `preview_plan ... status=SUCCEEDED` and an `execute ... status=COMPLETED` line.
- Step 3 prints `exit=0` and `No running DimOS instance`.

Report one verdict for the check. Name the rows that failed in the note.

Known issues:

- `MockJointConnection: no command in 0.1 s, halting` in the log, as in 3.1. Not a failure.
- Row `piper`: `MujocoArmConnection: no command in 0.1 s, halting` in the log, and once after the start `robot 'arm' has not reported on arm_joint_state; is the connection module's joint_state remapped onto it?`. The simulation had not sent its first joint state yet. Not a failure.

Not converted: `keyboard-teleop-a750`. It has no mock and needs the real A-750 arm.

Cleanup:

```bash
# vm
dimos stop
```

## 3.5 WebXR teleop page

From release check 3.5. Time: about 1 minute.

The WebXR blueprint starts the xArm7 in MuJoCo and serves the teleop page over HTTPS with a certificate it makes itself. The headset part of the release check is not converted.

1. Start the blueprint.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos --simulation run teleop-webxr-xarm7 --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 25 to 26 s.

2. Fetch the page, the files it links and its configuration. Then count the MuJoCo window and read the arm.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/teleop_page.py
   grep -c "WebXR teleop web server started" ~/work/start.log
   xwininfo -root -tree | grep -c '"MuJoCo : xarm7 scene": ("MuJoCo"'
   dimos bundle-exec python3 ~/ait/arm_check.py | tail -1
   ```

   Wait up to 60 s. It took 8 to 9 s. The output of a good run:

   ```text
   page status=200 bytes=740
   linked /brand/tokens.css status=200 bytes=3803
   linked /static/teleop.css status=200 bytes=1728
   linked /static/teleop.js status=200 bytes=26027
   config status=200 session_modes=['immersive-ar', 'immersive-vr']
   RESULT ok
   2
   1
   RESULT ok
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints `RESULT ok` twice.
- Step 2: the count of `WebXR teleop web server started` is 1 or more. Measured: 2, one line for `https://localhost:8443/teleop` and one for the address of the VM.
- Step 2: the count of MuJoCo windows is `1`.
- Step 2 has `status=200` on the `page` line, on every `linked` line and on the `config` line.

Known issues:

- `robot 'arm' has not reported on arm_joint_state; is the connection module's joint_state remapped onto it?` once in the log, right after the start. The simulation had not sent its first joint state yet. Not a failure.
- `MujocoArmConnection: no command in 0.1 s, halting` in the log. Nothing commands the arm. Not a failure.

Cleanup:

```bash
# vm
dimos stop
```

## 3.7 R1 Pro planar-base planning

From release check 3.7. Time: about 1 minute.

The R1 Pro preview starts on mock hardware from the description in the image. The planning group `moving_base` is planned and executed by RPC. The mock base ends at the targets, and a turn from 3 rad to -3 rad is planned the short way, through pi.

1. Start the blueprint.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos run r1pro-planar-preview --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 19 to 23 s.

2. Plan and execute the base moves.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/r1pro_base.py
   ```

   Wait up to 120 s. It took 29 to 30 s. The output on this image:

   ```text
   plan fast status=SUCCEEDED end=3.000 0.000 0.000
   preview fast status=SUCCEEDED
   execute fast status=ABORTED message='base is 0.512 m / 0.000 rad off the trajectory' base=0.344 0.000 0.000
   plan drive status=SUCCEEDED end=6.000 0.000 0.000
   execute drive status=COMPLETED message='' base=6.005 0.000 0.000
   plan turn status=SUCCEEDED end=6.000 0.000 3.000
   execute turn status=COMPLETED message='' base=6.000 -0.000 3.011
   plan back status=SUCCEEDED end=6.000 0.000 3.283
   RESULT known: fast ABORTED: base is 0.512 m / 0.000 rad off the trajectory
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 ends with `RESULT ok` or with `RESULT known: fast ABORTED: base is 0.5.. m / 0.000 rad off the trajectory`.
- The four `plan` lines have `status=SUCCEEDED`. The `plan back` line ends with `3.283`, which is 2 pi - 3.
- `execute drive` and `execute turn` have `status=COMPLETED`.

Known issues:

- **The full-speed drive is aborted, every time.** `execute fast` prints `status=ABORTED message='base is 0.5.. m / 0.000 rad off the trajectory'` with the base near x=0.33. The log then has many lines `Failed to send a command to r1pro: r1pro/base_forward told 1.0..., outside -1.0..1.0` and one `MockBaseConnection: no command in 0.1 s, halting`. The base task asks for more than the 1.0 m/s limit of the joint, the command is refused, and the base stops. This is the release check's first step (base_x to 6.0 at the default speed). The helper therefore drives and turns at half speed (`speed_scale=0.5`), which works every time.
- A full-speed plan that drives and turns at once (x 6.0, yaw 3.0) was aborted in 1 run of 7 for the same reason. The helper does not use it.

Cleanup:

```bash
# vm
dimos stop
```

## 5.13 Cold-cache arm startup

From release check 5.13. Time: about 1 minute.

With an empty cache folder and no network the xArm7 blueprint still starts, because the robot descriptions are in the image. Nothing is cloned. DimOS writes only converted meshes into the cache.

1. Start the blueprint with an empty cache folder.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   mktemp -d > cold_cache.txt
   XDG_CACHE_HOME="$(cat cold_cache.txt)" dimos run keyboard-teleop-xarm7 --choice arm=mock --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 240 s. It took 19 to 20 s.

2. Read the arm and look at what is in the cache folder.

   ```bash
   # vm
   cd ~/work
   CACHE="$(cat cold_cache.txt)"
   dimos bundle-exec python3 ~/ait/arm_check.py | tail -1
   find "$CACHE" -mindepth 1 -maxdepth 4 -not -path '*/mesa_shader_cache/*' | sed "s|$CACHE/||" | sort
   echo "sources=$(find "$CACHE" -path '*/robot_assets/sources' | wc -l)"
   echo "git_dirs=$(find "$CACHE" -name .git | wc -l)"
   echo "meshes=$(find "$CACHE/dimos/robot_assets/derived" -name '*.obj' | wc -l)"
   echo "cloning=$(dimos log --all | grep -c 'Cloning robot assets')"
   ```

   Wait up to 60 s. It took 5 s. The output of a good run:

   ```text
   RESULT ok
   dimos
   dimos/robot_assets
   dimos/robot_assets/derived
   dimos/robot_assets/derived/drake_meshes
   mesa_shader_cache
   sources=0
   git_dirs=0
   meshes=16
   cloning=0
   ```

3. Stop it and remove the cache folder.

   ```bash
   # vm
   cd ~/work
   dimos stop > stop.log 2>&1; echo "exit=$?"
   rm -rf "$(cat cold_cache.txt)" cold_cache.txt
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints `RESULT ok`, `sources=0`, `git_dirs=0` and `cloning=0`.
- Step 2 prints `meshes=` with a number above 0. Measured: 16.
- Step 3 prints `exit=0`.

Known issues:

- `mesa_shader_cache` in the cache folder. The graphics library of the VM writes it for the pygame window. Not a failure.

The release check expects a clone of the xArm assets into the cache. The image must not clone, so the check is turned around.

## Left out

- 3.1, 3.2: the Viser browser part (dragging the target gizmo, the "Feasibility" label, the Plan, Preview and Execute buttons). The same planner is called by RPC.
- 3.2 `keyboard-teleop-a750`: needs the real A-750 arm, it has no mock.
- 3.3 xArm pick and place (`xarm-grasp`, `xarm-grasp-graspgenx`): needs a CUDA or MPS GPU. On the VM the blueprint starts, but `ManipulationLocalize.state()` stays at `not ready: loading siglip, owlv2, edgetam weights` and the log has no error. The loader fails with `RuntimeError: EdgeTAM requires a CUDA or MPS device`.
- 3.4 Agentic xArm: needs the agent credentials, the network and a CUDA or MPS GPU.
- 3.5: the headset part (controller tracking, grip and trigger). Needs a Meta Quest or PICO headset.
- 3.6 Imitation learning data collection: needs a headset, and `prepare` builds the LeRobot environment from 3 GB of downloads. The image does not ship the isolated Python modules.
- 3.8 Galaxea A1Z: needs the arm and its CAN interface.
- 3.9 xArm7 and xArm6 planning: needs the real arms.
