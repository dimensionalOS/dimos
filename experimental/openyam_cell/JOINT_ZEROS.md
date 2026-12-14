# OpenYAM arm 129: the grasp point sat 3 cm low (joint zero errors, not sag)

Measured 2026-12-13 from three wrist-camera calibration runs of a ChArUco board taped to
the table, under `~/.local/state/dimos/arms/openyam/camera_calibration/`:
- `20261213-202744` and `…-204327`: camera calibration
- `…-205811`: `calibrate_cameras.py collect --load`, poses picked to spread the shoulder's
  gravity torque

The steps for a new arm are in
[docs/capabilities/manipulation/openyam_bringup.md](../../docs/capabilities/manipulation/openyam_bringup.md).

## Two errors

| | What | Size | Encoders see it? |
|---|---|---|---|
| A | Joint zero errors | grasp point **3.2 cm low** at home, 1.9 cm off sideways | **No**: tf, the planner and the robot API were all off by it |
| B | Tracking error after a move | tracker: 1–2 mm at home, 9 mm at reach | Yes: `Move.error_mm`, `state()` |

A tape measure at home agrees with A: about 38 cm from the table to the grasp point,
where the model says 40.6 cm.

## A: fixed zero offsets; flex fits worse

Each model was fitted with the wrist lens, the camera's mount and the board, then scored
on each run it was not fitted to ([`fit_sag.py`](fit_sag.py)). Over 30 pictures the
gravity torque ranged from −4.5 to +2.0 N m at joint 2, and only 1.1–2.4 N m at joint 3.

| Model (joints) | All runs (px) | Held out (px) | Fitted |
|---|---|---|---|
| none | 5.41 | 5.90 | – |
| offsets 2,3 | 2.32 | 2.83 | +2.53°, −2.15° |
| offsets 2,3 + flex 2,3 | 2.24 | 3.20 | flex unstable |
| offsets 2,3,4 | 1.99 | 2.50 | +4.10°, −0.02°, −1.50° |
| offsets 2,3,4 + flex 2 | 1.99 | 2.59 | j2 flex **+0.024 ±0.03 °/Nm** |
| **offsets 2,3,4,5** | **1.95** | **2.34** | **+4.09°, +0.12°, −1.73°, −0.57°** |

- **There is no measurable flex.** Joint 2's compliance comes out at zero once joint 4
  is fitted. Every flex term made the held-out score worse.
- **The split between joints 2, 3 and 4 is only roughly determined:** their axes are
  parallel. Run sets disagree on joint 2 by about 1.3°, yet all put the grasp point
  3.2 cm low at home. The correction at the grasp point is what's well measured.
- The likely cause is the motors' zero set a few degrees off true at assembly. Re-zeroing
  joints 2 and 4 against a jig would fix it in hardware; the software correction does the
  same without touching the motors.

## The correction

[`joint_correction.py`](../../dimos/robot/manipulators/openyam/joint_correction.py) holds
an offset plus a compliance times the gravity torque for each joint.
`OpenYamConnection(joint_correction=<file>)` (`--openyamconnection.joint-correction`) applies
it. It's off by default, except in `openyam-harness`, which applies `joint_correction.json`
whenever it exists (`--openyamconnection.joint-correction off` turns it off).
- Joint states are published in true angles, so tf, the planner and the robot API see
  true angles.
- Joint and end-effector targets are taken as true and converted to encoder angles before
  they're sent.
- The learned tracker works in encoder angles throughout, with its FK made true; its
  measured hold is unchanged.

`calibrate_cameras.py solve RUN ...` now fits joints 2–5 and writes `joint_correction.json`
beside the camera files. The wrist camera's mount it writes assumes the correction is on.

## B: tracking, by controller

Same moves; the error is measured 2 s after `goto` returns. The reach target was
(0.131, −0.342, 0.202), pitch 55°.

| Move | Learned tracker (default) | Stock MIT + gravity comp (`--openyamconnection.use-rl-policy false`) |
|---|---|---|
| Home, when `goto` returns | 5–8 mm | 6.5 mm and 57 mm (still moving) |
| Home, settled | **1.2–1.8 mm** | 11–12 mm low |
| Reach, when `goto` returns | 12.5–14 mm | 21 mm |
| Reach, settled | 9.4 mm (7 mm sideways, 6 mm low) | **4.8 mm** |

Gravity compensation can't fix A: it changes who supplies the torque, not where the
joint is. For B, the tracker is the better controller overall. Its 9 mm at reach could be
closed by small integral action on settled joint goals in the connection.

## Checked on the arm (2026-12-13)

[`check_joint_correction.py`](check_joint_correction.py) moves the wrist camera to poses
from another random draw than the calibration's. At each it measures how far the board
drawn from tf lands from the board the camera sees. It ends hovering the grasp point
10 cm over the board's centre, gripper straight down; the fingertips are 2.0 cm below the
grasp point.

| | Correction off (old camera files) | Correction on (`solve` over 3 runs) |
|---|---|---|
| Wrist board error, median | 12.8 px (4 poses saw the board; one read 758 px) | **2.7 px** (4 poses; worst 9 px, near the lens edge) |
| Hover: fingertips, as the robot believed / by tape | 7.5 cm / **5.1 cm** (2 in): 2.4 cm off | 7.4 cm / **6.9 cm** (2.7 in): 5 mm off |

The fitted correction also predicted the uncorrected reading in advance: 4.9 cm, against
the 5.1 cm measured. The ~5 mm left matches the tracker's shortfall at that pose (it
stopped 5–6 mm short of the target).
