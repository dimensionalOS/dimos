# Bring up a new OpenYAM arm

A checklist for a newly arrived OpenYAM arm, from the box to an agent-driven cell. Each
step names the tool and what it leaves on disk. It was written while bringing up arm
DIM-00129 in December 2026; the numbers in it are that arm's.

Support the arm whenever a program that drives it stops or restarts: stopping turns the
motors off and the arm falls.

## 1. Label it

Each arm carries a `DIM-xxxxx` serial sticker. Every per-arm file below is named after
it. A single-arm connection reads its files from one place,
`~/.local/state/dimos/arms/openyam/`, so it cannot tell two arms apart: keep each arm's
files under its serial and copy them into place for the arm that is plugged in (see
[Per-arm files](#per-arm-files)).

## 2. CAN and motors

```bash skip
dimos hardware can setup can0
```

Check every motor answers before anything else. Send each one the Damiao *disable* frame
on its own ID and watch for its reply on ID + 0x10 (in a second terminal:
`candump can0`):

```bash skip
for id in 1 2 3 4 5 6 8; do cansend can0 00$id#FFFFFFFFFFFFFFFD; sleep 0.05; done
```

All seven (joints 1-6 on 0x11-0x16, the gripper on 0x18) must answer. Don't use the
0x7FF read-status broadcast (0xCC): only joint 1 answers it, and the arm looks broken
when it isn't. A motor that answers with a fault code (an over-temperature latch, for
example) needs Anvil's support before the arm is used.

## 3. Gravity and gains

Fit the arm's link masses and holding gains with the
[Damiao arm calibration](/docs/capabilities/manipulation/arm_calibration.md):

```bash skip
dimos run openyam-calibrate --openyamconnection.can-port can0 \
    --calibrationmodule.floor-z-m -0.076 --calibrationmodule.min-x-m 0.1
```

The URDF's base frame is at joint 1, 7.6 cm above the bottom of the base housing: for an
arm standing on the table, the table is at z = -0.076. The fit goes to
`openyam/calibration.json`; copy it to `openyam/calibration.DIM-xxxxx.json`.

This calibration sets how the joints are *held*, not where they *are*: an error in a
joint's zero stays (step 5).

## 4. Cameras

The OpenYAM wrist cameras (Sunplus "USB CAMERA 4K", 1bcf:2d4f) all report the same
serial number, so only the USB port tells them apart. Use the
`/dev/v4l/by-path/...-usb-0:<port>:1.0-video-index0` path and keep each arm's camera in
its own port. The head camera is a RealSense (D455 on the reference cell): never open it
from two programs at once; it then needs unplugging to recover. Plug it into a USB 3 port
of its own, not through a USB 2 hub: on the USB 2 bus with the wrist camera and the CAN
adapter, its streams starve the CAN adapter, whose send buffer then fills and faults the
arm's connection.

## 5. Cell calibration: cameras and joint zeros

With the arm and cameras where they will stay, a ChArUco board taped to the table
(4 x 3 squares of 60 mm, 45 mm DICT_4X4_50 markers) and the `openyam-harness` running:

```bash skip
python experimental/openyam_cell/calibrate_cameras.py                 # first calibration
python experimental/openyam_cell/calibrate_cameras.py collect --load  # load-spread poses
python experimental/openyam_cell/fit_sag.py RUN RUN ...               # compare models
python experimental/openyam_cell/calibrate_cameras.py solve RUN RUN ...
```

Runs are folders under `openyam/camera_calibration/`. `solve` fits, from every run's wrist
pictures together, the wrist lens and the camera's mount on the gripper, the board on the
table, and the zero errors of joints 2-5. Its RMS reprojection error should be about 2 px;
it refuses to write above 3 px. It writes:

| File | Holds |
|---|---|
| `openyam/head_camera.json` | the head camera's pose in the world (table top, under joint 1) |
| `openyam/wrist_camera.json` | the wrist lens and its mount on the grasp point |
| `openyam/joint_correction.json` | joint zero offsets (and, if fitted, compliances) |

**Joint zero errors are large enough to matter.** Arm DIM-00129's joint 2 reads 4.1 deg
less than its true angle, joint 4 1.7 deg more: the grasp point is 3.2 cm lower at home
than the encoders say. It is a fixed zero error, not flex under the arm's weight: poses
spanning -4.5 to +2 N m of shoulder torque fit offsets best, and a fitted compliance comes
out at zero. Expect each arm to have its own.

`openyam-harness` applies the correction whenever `openyam/joint_correction.json` exists; its
log says `OpenYAM joint correction from ...`. Turn it off with
`--openyamconnection.joint-correction off`. Other OpenYAM blueprints run without it unless
given `--openyamconnection.joint-correction <file>`.

Then the joint states, tf, the planner and the robot API carry true angles, and joint and
end-effector targets are taken as true. The learned tracker still sees encoder angles.
The wrist camera's mount from `solve` assumes the correction is on.

### When the head camera moves

Moving the head camera (closer to the work, say) only needs its pose measured again, with
the harness running and nothing moving:

```bash
python experimental/openyam_cell/calibrate_cameras.py head --dry   # measure, write nothing
python experimental/openyam_cell/calibrate_cameras.py head
```

It poses the head from 8 pictures of the board, which must not have moved (`solve` recorded
where it lies) and must be mostly in view (20 of its 30 points). It prints how far the camera moved and how many
pixels the old pose puts the work area off, and keeps the wrist camera, joint correction and
`link_to_optical` as they are. Restart the harness (hold the arm) to use it. The D455's
depth is best beyond about 0.6 m; closer, it gets unreliable.

### The head camera's depth

The harness measures the height of an object only the head camera sees from the
RealSense's depth (the robot API's `height_policy`, `depth` by default). For that it runs
the head as dimOS's [`RealSenseCamera`](/dimos/hardware/sensors/camera/realsense/README.md),
a native module built with Nix ([native modules](/docs/usage/native_modules.md); the
`dimensionalos` Cachix cache has it prebuilt), and needs the device's own extrinsic from
`camera_link` to its colour optical frame. With the harness stopped (hold the arm), once:

```bash
python experimental/openyam_cell/calibrate_cameras.py link
```

It records `link_to_optical` in `head_camera.json` (`solve` keeps it). Without Nix or the
extrinsic, the harness runs the head as a colour camera and says so in its log; then Depth
Pro 2 estimates the head's depth too, as it does the wrist's (`--choice depth_type=model`
asks for that outright).

## 6. Check it

```bash skip
python experimental/openyam_cell/check_joint_correction.py
```

It moves the wrist camera to poses the calibration never used and prints how far the
board drawn from tf lands from the board the camera sees: about 3 px median on DIM-00129
with the correction on, 13 px without. It ends with the grasp point 10 cm over the
board's centre, gripper straight down. The grasp point (`arm_tcp`) is midway between the
fingers, 2.0 cm in from their tips, so a tape measure to the fingertips should read the
printed height minus 2 cm. On DIM-00129 that came within 5 mm, against 2.4 cm off
without the correction.

## Per-arm files

| File | From | Per |
|---|---|---|
| `openyam/calibration.json` | step 3 | arm |
| `openyam/joint_correction.json` | step 5 | arm |
| `openyam/wrist_camera.json` | step 5 | arm and its camera |
| `openyam/head_camera.json` | step 5 | cell |

Keep a `NAME.DIM-xxxxx.json` copy of each per-arm file, and copy them into place when the
arm is swapped. A wrong `calibration.json` drives the arm with another arm's masses; a
wrong `joint_correction.json` puts it centimetres off.

## Known issues

- The learned tracker settles 1-2 mm from target at home but about 9 mm at full reach.
  The stock controller with gravity compensation settles about 1 cm low at home.
- The tracker runs on a single physical arm only; Dual OpenYAM, calibration, teaching and
  simulation use stock position control.
- The Dual OpenYAM model uses the i2rt YAM's dimensions, not OpenYAM's.
- A robot-API move can fail with "no pose ... in tf" while the planner is busy: the tf
  lookup tolerance is half a control step against tf at 10 Hz. Retrying works.
