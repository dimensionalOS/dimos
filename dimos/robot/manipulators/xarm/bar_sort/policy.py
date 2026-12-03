# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Bar sorting, code as policy, v0.

Loop: look at the clutter basket, take the highest bar (nothing lies on it), grasp it
across its width, carry it high, lay it in the next free slot of its colour's row, back.

python policy.py [--dry] [--max N]
  --dry   plan every move, execute none (no motion)
"""

import json
import math
import os
from pathlib import Path
import time

# Run data (rows, logs, results, the picker's API key) lives outside the repo.
DATA = Path(os.environ.get("BAR_SORT_DATA", Path.home() / "barsort_xarm6"))

import itertools

import cv2
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation as R

from dimos.manipulation.sdk import Arm, MotionError
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.porcelain.dimos import Dimos
from dimos.robot.manipulators.xarm.bar_sort.cap import world_cloud
from dimos.robot.manipulators.xarm.bar_sort.detect import basket_floor, clear_for_fingers, pile_top
from dimos.robot.manipulators.xarm.bar_sort.picker import (
    ask_api,
    ask_file,
    bar_from_ends,
    check_single,
    draw_choice,
)
from dimos.robot.manipulators.xarm.bar_sort.scene import (
    CLUTTER,
    CLUTTER_WALLS,
    SORT_FAR,
    SORT_NEAR,
)

# ---- tunables (autoresearch edits these and the functions below) ----
OBS_FAR = (
    0.46,
    -0.24,
    0.42,
)  # 5 cm lower: 0.47 is out of reach there.  # 12-02: 8 cm farther out, before calling the pick area empty
OBS_ALT = (
    0.30,
    -0.24,
    0.47,
)  # 12-02: 8 cm toward the base: the fingers hide the tape's near strip from OBS_POSE; ghosts there blocked edge bars. Was (0.38, -0.20).    # 12-01 20:00: tape box           # 12-01: second look, 7 cm toward the near rim: the gripper's own finger hides that strip from OBS_POSE
OBS_POSE = (
    0.38,
    -0.24,
    0.47,
)  # 12-01 20:00: sees the whole tape box; was (0.373, -0.275, 0.42)          # TCP over the clutter basket, camera centred on it
GHOST_AREA = (
    max(CLUTTER[0] - 0.06, 0.12),
    CLUTTER[1] + 0.06,
    CLUTTER[2] - 0.06,
    min(CLUTTER[3] + 0.06, SORT_NEAR[2] - 0.01),
)
CLUTTER_INNER = (CLUTTER[0] + 0.01, CLUTTER[1] - 0.01, CLUTTER[2] + 0.01, CLUTTER[3] - 0.01)
WAYPOINT_Z = 0.30  # retry height when a pose's IK collides
TRAVEL_Z_FAR = 0.16  # carry height over the top basket (rod box above it)
LIFT_Z_FAR = 0.22  # lift this high before a carry to the top basket (from 16 cm no plan)
TRAVEL_Z = 0.18  # fingertips while carrying: held bar bottom ~17 cm, 8 cm over the rails (8.5 cm); 12-03 speed: was 0.22, 0.16 left no margin (user)
PRE_DZ = 0.10  # above a grasp / place before the straight descent
# 12-02: the blueprint's speed cap went 0.2 -> 0.35; moves near bars and rims run at NEAR
# of it (0.21, as before), moves through open air at the full cap
NEAR = 0.6
LIFT_SLOW = 0.17  # speed scale for the first 2 cm of the lift after a grasp (0.06 of the arm's limit, as before)
LIFT_STEPS = (
    0.02,
)  # slip logging (12-01): the lift after a grasp goes up in these steps, then the rest of PRE_DZ; the opening is read after each
GRASP_DEPTH = 0.018  # fingertips below the bar's top face: bars are 1.8-2.5 cm; the floor and side limits stop it sooner. At 1.5 cm a firm 2.5 cm bar slipped out twice (11-30)
SIDE_CONTACT = 0.010  # how far the fingers may press on what lies beside the bar. 0.015 (12-01): a finger rode a floor-lying neighbour, caught the top edge, slipped
PINCH = 0.012  # a grip this much narrower than the bar is a pinch on its top edge
FINGER_OPEN = 0.056  # widest opening near a bar, m: the planning model holds the gripper at 5.7 cm (drive 0.34, 12-01)
FLOOR_CLEAR = 0.008  # lowest TCP above the floor: the tips swing 3 mm past it as they close (floor reads 0.0, a flat bar's top 2.0)
MIN_GRIP = 0.011  # shallowest grasp tried: shallower, the tips only catch the bar's rounded top edge and close to 1.5-3 cm
if (
    not CLUTTER_WALLS
):  # 12-01 evening: bars flat on the counter stand only 1.2-1.6 cm (top 0.012, counter -0.004)
    FLOOR_CLEAR, MIN_GRIP = 0.005, 0.010
    SIDE_CONTACT = 0.004  # 12-02: on the counter a neighbour is a solid bar: a finger 1 cm into it stopped on it
TILTS_DEG = (
    0,
    12,
    -12,
    16,
    -16,
    20,
    -20,
    30,
    -30,
)  # 30: the wall-side finger rises clear of a rim          # lean about the bar's axis, so the palm clears a rim
GHOST_MARGIN = 0.010  # map cut starts this far above what the photo sees in each cell
GHOST_CELL = 0.04  # 12-01: 4 cm cells, 12 cm radius: ~25 cut calls, not ~90 (5-7 s per pick)
GHOST_RADIUS = 0.12  # only cells this near the bar: the arm comes down over it (each cut is an RPC)
END_KEEP = 0.035  # grasp at least this far in from a bar end
KNUCKLE_OUT, KNUCKLE_UP, RAIL_TOP = (
    0.057,
    0.06,
    0.085,
)  # gripper knuckles: reach from the TCP across, height above the tips; rail top with margin
NUDGE = 0.025  # slide a flush bar this far from its neighbour
MAX_NUDGES = 3
WALL_NUDGE_ON = True  # 12-02 evening: back on with the rail checks in rail_nudge (user OK)
WALL_NUDGE_ZONE = 0.07  # a bar this near the sort basket's near rail, out of reach: slide it away
RAIL_BAR_GAP = (
    0.015  # every corner of the bar this far from the rail line (not caught under the rim)
)
RAIL_PRESS_GAP = (
    0.035  # the pressing fingers' centre this far from the rail line; the planner checks the rest
)
RAIL_TARGET = 0.085  # slide until the bar's centre is this far from the rail
RAISED = 0.03  # a bar whose top stands this high rests on others: tried last
CRIMP = 0.015  # the soft crimped seal at each end of a bar
HELD = "held_bar"  # the bar in the fingers, in the planner and the riding map filter
HAND_LINKS = [
    "link_tcp",
    "xarm_gripper_base_link",
    "left_finger",
    "right_finger",
    "left_inner_knuckle",
    "right_inner_knuckle",
    "left_outer_knuckle",
    "right_outer_knuckle",
]  # may touch the held bar
SIDE_GAP = 0.007  # counter: both sides of a straight grasp this much below the bar's top
ANGLED_TRIES = 12  # angled grasps planned per bar, best first
FAILED_FREE = 0.10  # a missed bar is tried again once a bar this near it is placed, m
PATH_BLOCKED = 0.5  # angled grasp refused when this share of both closing paths is above the tip
ANGLES_DEG = (
    0,
    15,
    -15,
    30,
    -30,
    45,
    -45,
    60,
    -60,
    70,
    -70,
    80,
    -80,
)  # angled grasps: fingers' closing line vs the bar's width
FINGER_RIM = 0.010  # finger outer edge at least this far inside a rim
KNUCKLE_OUT, KNUCKLE_UP, RAIL_TOP = (
    0.060,
    0.06,
    0.085,
)  # knuckles: reach across from the TCP, height above the tips; rail top with margin
RIM_MARGIN = 0.005  # beyond the finger reach toward a rim (rim_clear)
GRASP_OFFSETS = (
    0.0,
    0.015,
    -0.015,
    0.03,
    -0.03,
    0.04,
    -0.04,
    0.05,
    -0.05,
)  # out to near the ends: an end often sticks out of a pile  # along the bar from its centre, m
OPEN_MARGIN = 0.010  # opening = bar width + this: fingers land close to the bar
OPEN_WIDE = 0.065  # on the counter, a lone bar: wider than the planning model's 5.7 cm gripper
OPEN_MIN, OPEN_MAX = 0.050, 0.056  # bars are 3.6-4.6 cm wide: 5-7 mm room each side at most
GRIPPER_MAX = 0.085  # full opening, m
PLACE_CLEAR = 0.010  # bar bottom above the basket floor at release
BAR_T = 0.018  # bar thickness, for the release height
CUT_PAD = 0.05  # the target's map cut reaches this far past the bar and fingers
CUT_WAIT = 0.8  # s for the cut to reach the planner's map (12-01: was 2.5, plus a second 1 s wait)
REACH_BUDGET = 8.0  # s of grasp planning per candidate bar, then the next one
WIDE_GRIP = 0.050  # fingers stopped wider than this: on top of the bar or a neighbour, not round it (11-30: 0.053-0.056 were all empty)
if not CLUTTER_WALLS:
    WIDE_GRIP = 0.053  # 12-02: no rail to pinch; a wide Kirkland bar held at 0.051 was let go
EMPTY_GRIP = 0.004  # opening left after closing on nothing, m: empty reads ~0.000; a soft bar squeezed to 0.0115 was held (12-01)
ROW_X = (
    0.358,
    0.228,
    0.540,
)  # 12-01 20:00: rows 0, 1 in the lower basket, row 2 in the top basket's near half
ROW_BIN = (SORT_NEAR, SORT_NEAR, SORT_FAR)  # one basket per colour (user, 12-01)
_OLD_ROW_X = (0.373, 0.243)  # near-left basket: top row, bottom row (bar centres)
SLOT_Y = (0.125, 0.065, 0.005)  # 12-01 20:00: basket y -0.088..0.195
_OLD_SLOT_Y = (
    0.105,
    0.045,
    -0.015,
)  # slots along each row (planner-checked reach), bars long along x


def slot_of(n):
    """The n-th bar of a row: its y and its layer (the first layer fills, then the second)."""
    return SLOT_Y[n % len(SLOT_Y)], n // len(SLOT_Y)


def layer_lift(n):
    """Release height above the first layer for the n-th bar of a row; capped past a full row."""
    return min(slot_of(n)[1] * LAYER_H, PLACE_TIP_MAX - PLACE_TIP_MIN)


PLACE_TIP_MIN = 0.030  # lowest release: floor wires at z ~0.005, bar bottom ~1.5 cm above them
LAYERS = 5  # bars per slot, stacked: 15 a row is full (user, 12-03); 5th layer releases at ~11.8 cm, inside the above_baskets cut
LAYER_H = 0.022  # release this much higher per layer below: a bar lies ~2 cm high
CAP = len(SLOT_Y) * LAYERS  # bars per row
PILE_MARGIN = 0.008  # release this much over the measured pile: it is a rough estimate
PLACE_TIP_MAX = 0.14  # past a full row: release no higher than this, onto the pile (12-03)
COLOUR_MATCH = 35.0  # Lab distance for "same type"

LOG = DATA / "runs" / time.strftime("%Y%m%d-%H%M%S")
ROWS_FILE = DATA / "rows.json"  # which slots are filled, kept across runs
MISSED_FILE = DATA / "missed.json"  # bars missed in recent runs, told to the picker
RESULTS = DATA / "results.tsv"  # one line per cycle, across runs: what autoresearch reads
PLACE_SEEN = 0.010  # a placed bar: slot footprint this much above the basket floor


class ArmStoppedError(MotionError):
    """The arm did not follow a move: stop the run, a person must look at it."""


def down(yaw: float, tilt: float = 0.0) -> np.ndarray:
    """Gripper pointing down, fingers closing across yaw's direction; tilt leans it about
    its own x axis (the bar's long axis), so the palm rises on one side."""
    return (R.from_euler("z", yaw) * R.from_euler("x", math.pi) * R.from_euler("x", tilt)).as_quat()


def rim_clear(c, ax, opening, tip=None):
    """The fingers stay clear of the clutter rims. Toward a rim across the bar (the way the
    fingers open), a finger reaches opening/2 + its 1.2 cm thickness; along the bar, the finger's
    half width, 3 cm. 12-01: one flat 6 cm rule refused bars lying alone by a wall."""
    if not CLUTTER_WALLS:
        return True
    x0, x1, y0, y1 = CLUTTER
    across = (-ax[1], ax[0])
    for d, nrm in (
        (c[0] - x0, (1, 0)),
        (x1 - c[0], (1, 0)),
        (c[1] - y0, (0, 1)),
        (y1 - c[1], (0, 1)),
    ):
        a_al = abs(ax[0] * nrm[0] + ax[1] * nrm[1])
        a_ac = abs(across[0] * nrm[0] + across[1] * nrm[1])
        if d < a_ac * (opening / 2 + 0.012 + RIM_MARGIN) + a_al * (0.030 + RIM_MARGIN):
            return False
    return True


def angled_grasps(bar, xyz, opening):
    """Grasps with the fingers closing at an angle to the bar, near its middle or across a
    corner (12-01: bars lying along a rim, or pressed beside a neighbour on one side, had no
    straight grasp). Each finger must land on free space, inside the rim with a margin, and
    so must the knuckles when they pass at rail height; the fingers squeeze a chord of the
    bar that fits the opening. Returns [(score, gx, gy, gyaw, tip, dyaw, off)], best first."""
    b = bar["yaw"]
    ax = np.array([math.cos(b), math.sin(b)])
    nv = np.array([-math.sin(b), math.cos(b)])
    c0 = np.array([bar["cx"], bar["cy"]])
    hL, hW = (
        bar["L"] / 2 - (0.006 if CLUTTER_WALLS else CRIMP),
        min(bar["W"], 0.046) / 2,
    )  # stay off the soft crimps
    # 12-02: on the counter, corner grasps took the crimped end and it pulled out (3 of 5
    # misses): the fingers close on the body, as far in from the ends as a straight grasp
    reach = bar["L"] / 2 - END_KEEP if not CLUTTER_WALLS else hL + 0.02
    # 12-02 speed: only the points near the bar (the whole photo took ~0.5 s per bar)
    P = xyz.reshape(-1, 3)
    near = (
        ~np.isnan(P[:, 2])
        & (P[:, 2] < 0.25)
        & (np.abs(P[:, 0] - c0[0]) < bar["L"] / 2 + 0.08)
        & (np.abs(P[:, 1] - c0[1]) < bar["L"] / 2 + 0.08)
    )
    X, Y, Z = P[near, 0], P[near, 1], P[near, 2]
    x0, x1, y0, y1 = CLUTTER
    out = []
    for dyaw_deg in ANGLES_DEG:
        dy = math.radians(dyaw_deg)
        cu, cv = -math.sin(dy), math.cos(dy)  # closing direction in bar coords
        cdir = ax * cu + nv * cv
        perp = np.array([-cdir[1], cdir[0]])
        for off in np.arange(
            -reach, reach + 0.0001, 0.005
        ):  # by a rim, past the ends too: corner grasps
            # the closing line through (off, 0) clipped to the bar's rectangle
            lo, hi = -1.0, 1.0
            for g, d, h in ((off, cu, hL), (0.0, cv, hW)):
                if abs(d) < 1e-9:
                    if abs(g) > h:
                        lo, hi = 1.0, -1.0  # parallel and outside: the line misses the bar
                    continue
                t1, t2 = sorted(((-h - g) / d, (h - g) / d))
                lo, hi = max(lo, t1), min(hi, t2)
            chord = hi - lo
            if chord < 0.025 or chord > opening - 0.008:
                continue
            # 12-02: at an angle one finger lands nearer an end than off: a -30 deg grasp 3.4 cm
            # off the middle held the crimp and the bar slid out on the lift
            if not CLUTTER_WALLS and abs(off) + abs(cu) * opening / 2 > bar["L"] / 2 - END_KEEP:
                continue
            mid = c0 + ax * off + cdir * (lo + hi) / 2
            sides = []
            for sgn in (1, -1):
                fc = mid + sgn * cdir * (opening / 2 + 0.006)
                rel = np.stack([X - fc[0], Y - fc[1]], -1)
                a_ = rel @ cdir
                p_ = rel @ perp
                m = (np.abs(a_) < 0.007) & (np.abs(p_) < 0.011)
                sides.append(
                    float(np.percentile(Z[m], 90)) if m.sum() > 15 else 0.10
                )  # 12-02: 75 missed a bar edge under the inner face
            if (
                not CLUTTER_WALLS
                and max(sides) > bar["top"] + bar.get("slope", 0.0) * off - SIDE_GAP
            ):
                continue  # 12-02: as for straight grasps, a finger would land on a neighbour as tall as the bar
            tip0 = max(
                bar["top"] - GRASP_DEPTH, bar["floor"] + FLOOR_CLEAR, max(sides) - SIDE_CONTACT
            )
            # 12-03: a flush neighbour on both sides: one finger landed on it (2 of 6 angled
            # misses on saved looks, 1 of 12 good angled picks refused); nudge them apart instead
            if not CLUTTER_WALLS:
                blocked = []
                for sgn in (1, -1):
                    rel = np.stack([X - mid[0], Y - mid[1]], -1)
                    a_ = sgn * (rel @ cdir)
                    m = (
                        (a_ > (hi - lo) / 2 + 0.007)
                        & (a_ < opening / 2 + 0.015)
                        & (np.abs(rel @ perp) < 0.012)
                    )
                    blocked.append(float((Z[m] > tip0 + 0.005).mean()) if m.sum() > 20 else 0.0)
                if min(blocked) > PATH_BLOCKED:
                    continue
            # deep first; else shallow, the knuckles riding above the rail (12-01: a bar flush
            # along a rim had no grasp with the knuckles at rail height)
            for tip in (tip0, max(tip0, RAIL_TOP - KNUCKLE_UP)):
                if bar["top"] - tip < min(MIN_GRIP, 0.6 * (bar["top"] - bar["floor"])):
                    continue
                pts = []  # finger corners, and knuckle corners when they pass at rail height
                for sgn in (1, -1):
                    for r, w, mg in ((opening / 2 + 0.012, 0.011, FINGER_RIM),) + (
                        ((KNUCKLE_OUT, 0.02, 0.008),) if tip + KNUCKLE_UP < RAIL_TOP else ()
                    ):
                        for q in (-1, 1):
                            pts.append((mid + sgn * cdir * r + q * perp * w, mg))
                if CLUTTER_WALLS and not all(
                    x0 + mg < pt[0] < x1 - mg and y0 + mg < pt[1] < y1 - mg for pt, mg in pts
                ):
                    continue
                score = (
                    abs(dyaw_deg) / 15.0
                    + abs(off) / 0.02
                    + 0.5 * (tip - (bar["top"] - GRASP_DEPTH)) / 0.005
                )
                out.append(
                    (
                        score,
                        float(mid[0]),
                        float(mid[1]),
                        gripper_yaw(b + dy),
                        float(tip),
                        dyaw_deg,
                        float(off),
                    )
                )
                break
    out.sort()
    return out


def gripper_yaw(bar_yaw: float) -> float:
    """Fingers close across the bar; pick the equivalent yaw nearest 0."""
    y = (bar_yaw + math.pi / 2) % math.pi - math.pi / 2
    return y


def lab(rgb):
    import cv2

    return cv2.cvtColor(np.uint8([[rgb]]), cv2.COLOR_RGB2LAB)[0, 0].astype(float)


class Policy:
    def __init__(self, dry: bool, picker: str = "api"):
        self.dry = dry
        self.picker = picker
        self.rec = {}  # this cycle's result line
        self.app = Dimos.connect()
        self.arm = Arm.from_app(self.app)
        self.mm = self.app.ManipulationModule
        self.box_filter = self.app.PointCloudBoxFilter
        self.riding = self.app.RidingBoxFilter
        self.rows = {}  # row index -> {"lab": ref, "n": filled}
        if ROWS_FILE.exists():
            for k, v in json.loads(ROWS_FILE.read_text()).items():
                self.rows[int(k)] = {
                    "lab": np.array(v["lab"]),
                    "n": v["n"],
                    "rgb": v["rgb"],
                    "label": v.get("label", ""),
                }
        self.failed = []  # (x, y, r, cycle, placed then): bars just missed, skipped a while
        self.n_placed = 0
        self.look_far = self.edge_far = False
        self.k = 0
        self.holding = False
        self.last_ends = None
        self.run_refused = []  # (ends, why) refused this run since the last grasp: the pile is unchanged, so tell the picker
        self.missed = []  # (ends, why) of bars missed lately: the picker is told, so it tries others
        if MISSED_FILE.exists():
            self.missed = [tuple(m) for m in json.loads(MISSED_FILE.read_text())][-4:]
        LOG.mkdir(parents=True, exist_ok=True)
        self.t0 = time.time()

    def save_rows(self):
        if self.dry:
            return  # 12-02: a dry run counted a place that never happened
        ROWS_FILE.write_text(
            json.dumps(
                {
                    k: {
                        "lab": np.asarray(v["lab"]).tolist(),
                        "n": v["n"],
                        "rgb": v["rgb"],
                        "label": v.get("label", ""),
                    }
                    for k, v in self.rows.items()
                }
            )
        )

    # ---- logging ----
    def log(self, **kv):
        kv["t"] = round(time.time() - self.t0, 1)
        print(json.dumps(kv), flush=True)
        with open(LOG / "log.jsonl", "a") as f:
            f.write(json.dumps(kv) + "\n")

    # ---- motion: plan, then execute unless dry ----
    def pose(self, xyz, yaw, what="pose", tilt=0.0, speed=None):
        q = down(yaw, tilt)
        tag = f"{what} {tuple(round(v, 3) for v in xyz)} yaw={math.degrees(yaw):.0f}"
        if self.dry:
            r = self.mm.plan_to_poses(
                {
                    "manipulator": PoseStamped(
                        frame_id="world", position=Vector3(*xyz), orientation=Quaternion(*q)
                    )
                }
            )
            if not r.succeeded:
                raise MotionError(tag, r)
            return
        try:
            self.arm.move_pose(xyz, orientation=q, speed_scale=speed)
        except MotionError as e:
            # IK starts from the current joints; through a high waypoint it often lands elsewhere
            try:
                here = self.arm.pose().position
                if here.z < WAYPOINT_Z - 0.01:
                    self.arm.move_linear(dz=WAYPOINT_Z - here.z)
                self.arm.move_pose((xyz[0], xyz[1], max(WAYPOINT_Z, xyz[2])), orientation=q)
                if xyz[2] < WAYPOINT_Z:
                    self.arm.move_pose(xyz, orientation=q)
                self.log(step="waypoint_retry", what=what, ok=True)
            except MotionError as e2:
                raise MotionError(tag, e2.args[1] if len(e2.args) > 1 else e2) from e
        self.arrived(xyz, tag)

    def arrived(self, xyz, tag):
        """The arm is where the move said: a locked or faulted arm returns from moves without moving."""
        here = self.arm.pose().position
        err = math.dist((here.x, here.y, here.z), xyz)
        if err > 0.02:
            raise ArmStoppedError(
                tag, f"arm is {err:.3f} m from the target: locked or in an error state"
            )

    def linear(self, dz, speed=None):
        if self.dry:
            return
        z0 = self.tcp_z()
        self.arm.move_linear(dz=dz, speed_scale=NEAR if speed is None else speed)
        if abs(self.tcp_z() - (z0 + dz)) > 0.02:
            raise ArmStoppedError(
                f"linear {dz:+.3f}", "arm did not move: locked or in an error state"
            )

    def descend(self, bar, yaw):
        """Straight down onto the bar. If the path check refuses it (12-01: a bar by the far
        wall, every pose fine), check the pose every 1 cm on the way down; all clear, go down
        without the path check. Any pose refused: the grasp is skipped."""
        try:
            return self.linear(-PRE_DZ)
        except ArmStoppedError:
            raise
        except MotionError as e:
            why = str(e)[:100]
        q = down(yaw, bar.get("tilt", 0.0))
        for dz in np.arange(0.0, PRE_DZ + 1e-6, 0.01):
            r = self.mm.plan_to_poses(
                {
                    "manipulator": PoseStamped(
                        frame_id="world",
                        position=Vector3(bar["gx"], bar["gy"], bar["tip"] + dz),
                        orientation=Quaternion(*q),
                    )
                }
            )
            if not r.succeeded:
                self.log(step="descend_refused", dz=round(float(dz), 3), why=why)
                raise MotionError("descend", r)
        self.log(step="descend_stepwise", why=why)
        z0 = self.tcp_z()
        self.arm.move_linear(dz=-PRE_DZ, check_collision=False, speed_scale=NEAR)
        if abs(self.tcp_z() - (z0 - PRE_DZ)) > 0.02:
            raise ArmStoppedError("descend", "arm did not move")

    def retrace(self, dz, speed=None):
        """Straight back up the path the fingers just came down. If the planner refuses it
        (what it now sees beside the fingers), go up unchecked: that path was clear a moment ago."""
        if self.dry:
            return
        try:
            self.linear(dz, speed)
        except ArmStoppedError:
            raise
        except MotionError as e:
            self.log(step="retrace_unchecked", why=str(e)[:120])
            z0 = self.tcp_z()
            self.arm.move_linear(
                dz=dz, check_collision=False, speed_scale=NEAR if speed is None else speed
            )
            if abs(self.tcp_z() - (z0 + dz)) > 0.02:
                raise ArmStoppedError(f"retrace {dz:+.3f}", "arm did not move")

    def lift_traced(self, dz, k, watch):
        """Slip logging (12-01): when holding, retrace dz in steps and read the opening after
        each. 12-02 speed: no photos (they cost ~1 s each), one stop after the slow first step."""
        if self.dry or not watch:
            return self.retrace(dz)
        trace = [(0.0, round(self.opening(), 4))]
        steps = [s for s in LIFT_STEPS if s < dz]
        steps.append(dz - sum(steps))
        up = 0.0
        try:
            for s in steps:
                # 12-01: a bar pressed against a neighbour slid out between 2 and 5 cm; the
                # first part goes slowly so the neighbour lets go instead of pulling it out
                self.retrace(s, LIFT_SLOW if up < 0.02 else None)
                up += s
                trace.append((round(up, 3), round(self.opening(), 4)))
        finally:
            self.log(step="lift_trace", trace=trace)

    def snap(self, tag):
        rgb, _ = world_cloud(self.app, settle=0.3)
        Image.fromarray(rgb).save(LOG / f"{tag}.jpg")

    def grip(self, opening_m, wait=1.5, settle=False):
        """With settle, return as soon as the fingers stop moving (at most wait s)."""
        if self.dry:
            return
        target = float(np.clip(opening_m, 0, GRIPPER_MAX))
        start = self.opening() if settle else 0.0
        self.arm.set_gripper_position(float(np.clip(opening_m / GRIPPER_MAX, 0, 1)))
        if not settle:
            time.sleep(wait)
            return
        t0, last, still = time.time(), None, 0
        time.sleep(0.25)
        while time.time() - t0 < wait:
            now = self.opening()
            still = still + 1 if last is not None and abs(now - last) < 0.0005 else 0
            # 12-02 speed: one still reading (was two); 12-02: but only once the fingers have
            # moved (or 0.8 s passed): a close read "still" before it started, at full open
            moved = abs(now - start) > 0.003 or abs(now - target) < 0.003
            if still >= 1 and (moved or time.time() - t0 > 0.8):
                return
            last = now
            time.sleep(0.1)

    def opening(self):
        return float(self.arm.state().gripper_position or 0.0) * GRIPPER_MAX

    def tcp_z(self):
        return float(self.arm.pose().position.z)

    # ---- perception ----
    def to_look(self, obs=None):
        """One planned move (12-02: the straight lines from the top basket failed every cycle
        and fell back to this after a stop). If it is refused: straight up, then across."""
        obs = obs or OBS_POSE
        if self.dry:
            return self.pose(obs, 0.0, "look")
        try:
            return self.pose(obs, 0.0, "look")
        except ArmStoppedError:
            raise
        except MotionError as e:
            self.log(step="to_look_linear", why=str(e)[:100])
        try:
            p = self.arm.pose().position
            if obs[2] - p.z > 0.01:
                self.arm.move_linear(dz=obs[2] - p.z, speed_scale=1.0)
            p = self.arm.pose().position
            if math.hypot(obs[0] - p.x, obs[1] - p.y) > 0.01:
                self.arm.move_linear(dx=obs[0] - p.x, dy=obs[1] - p.y, speed_scale=1.0)
            self.arrived(obs, "look")
            if (
                abs(
                    gripper_yaw(
                        R.from_quat([*self.arm.pose().orientation.to_tuple()]).as_euler("zyx")[0]
                    )
                )
                > 0.05
            ):
                self.pose(obs, 0.0, "look")  # wrong wrist yaw for the photo: fix it in place
        except ArmStoppedError:
            raise
        except MotionError as e:
            self.log(step="to_look_failed", why=str(e)[:100])
            raise

    def look(self, tag):
        alt = getattr(self, "look_alt", False)
        far = self.look_far
        self.to_look(OBS_FAR if far else OBS_ALT if alt else OBS_POSE)
        self.rec["look_alt"] = alt
        rgb, xyz = world_cloud(self.app, settle=0.3)
        Image.fromarray(rgb).save(LOG / f"{tag}.jpg")
        np.save(LOG / f"{tag}_xyz.npy", xyz.astype(np.float32))
        return rgb, xyz

    @staticmethod
    def top_at(bar, off):
        """The bar's top where the grasp is: a leaning bar is higher at one end."""
        return bar["top"] + bar.get("slope", 0.0) * off

    def tilted_tip(self, bar, tilt, side, off=0.0):
        """TCP height for a tilted grasp: the lower fingertip stays off the floor and only
        presses SIDE_CONTACT on what lies beside the bar. None if that cannot hold."""
        top = self.top_at(bar, off)
        sides = side if isinstance(side, (list, tuple)) else (side, side)
        h = (
            bar["open"] / 2 * math.sin(tilt)
        )  # tilt > 0 raises the +v finger by h, lowers the -v one
        if math.cos(gripper_yaw(bar["yaw"]) - bar["yaw"]) < 0:
            h = -h  # the gripper faces the other way along the bar
        tip = top - GRASP_DEPTH
        for zs, dz in zip(sides, (h, -h), strict=False):
            tip = max(
                tip,
                bar["floor"] + FLOOR_CLEAR - dz,  # each fingertip stays off the floor
                zs - SIDE_CONTACT - dz,
            )  # and only brushes what lies on its side
        # 12-02: a thin bar (1.3 cm) only needs 60% of its thickness in the fingers
        need = min(MIN_GRIP, 0.6 * (top - bar["floor"]))
        if (
            top - tip < need or top - (tip + abs(h)) < need / 2
        ):  # too shallow: the raised finger must still reach the bar
            return None
        return tip

    def angled(self, bar):
        """The bar's angled grasps, worked out on first use."""
        if bar.get("angled") is None:
            bar["angled"] = angled_grasps(bar, bar["_xyz"], OPEN_MAX)[:ANGLED_TRIES]
        return bar["angled"]

    def reachable(self, bar):
        """Plan only, with the target cut out of the map: each clear place along the bar,
        upright first, then leaning. Sets gx, gy, tip and tilt to the first that plans."""
        yaw = gripper_yaw(bar["yaw"])
        if not any(
            self.tilted_tip(bar, math.radians(t), sd, off) is not None
            for t in TILTS_DEG
            for off, _, _, sd in bar["clear_offsets"]
        ) and not self.angled(bar):
            return "no grasp height: fingers would press too deep on a neighbour"  # no map cuts, no planning
        # most likely first: small tilts, near the centre; a time budget per bar (12-01: a hard
        # bar took ~28 s, up to 180 plan calls, before the next candidate was tried)
        tries = sorted(
            (
                (t, off, gx, gy, sd)
                for t in TILTS_DEG
                for off, gx, gy, sd in bar["clear_offsets"]
                if self.tilted_tip(bar, math.radians(t), sd, off) is not None
            ),
            key=lambda c: (abs(c[0]), abs(c[1])),
        )
        self.cut(bar)
        msg = "no clear grasp place"
        t0 = time.time()
        self.rec["plan_calls"] = self.rec.get("plan_calls", 0)
        try:
            for tilt_deg, off, gx, gy, side in tries:
                if time.time() - t0 > REACH_BUDGET:
                    msg += f" (budget {REACH_BUDGET:.0f} s spent)"
                    break
                tilt = math.radians(tilt_deg)
                if True:
                    tip = self.tilted_tip(bar, tilt, side, off)
                    # the end pose and points along the straight descent to it: the knuckles,
                    # 6-12 cm above the tips, pass what lies beside the bar on the way down
                    for dz in (0.0, 0.03, 0.06, PRE_DZ):
                        r = self.mm.plan_to_poses(
                            {
                                "manipulator": PoseStamped(
                                    frame_id="world",
                                    position=Vector3(gx, gy, tip + dz),
                                    orientation=Quaternion(*down(yaw, tilt)),
                                )
                            }
                        )
                        self.rec["plan_calls"] += 1
                        if not r.succeeded:
                            break
                    if r.succeeded:
                        bar.update(
                            gx=gx,
                            gy=gy,
                            grasp_offset=off,
                            side_max=max(side),
                            sides=side,
                            tip=tip,
                            tilt=tilt,
                            top=self.top_at(bar, off),
                            slope=0.0,
                        )  # from here on, the top where it is held
                        bar["cut_live"] = (
                            True  # the grasp keeps this map cut: no second cut and wait
                        )
                        return None
                    msg = f"tilt {tilt_deg} offset {off:+.3f}: {str(r.message)[:70]}"
            # angled and corner grasps (upright), own budget
            t1 = time.time()
            for score, gx, gy, gyaw, tip, dyaw, off in self.angled(bar):
                if time.time() - t1 > REACH_BUDGET:
                    break
                for dz in (0.0, 0.03, 0.06, PRE_DZ):
                    r = self.mm.plan_to_poses(
                        {
                            "manipulator": PoseStamped(
                                frame_id="world",
                                position=Vector3(gx, gy, tip + dz),
                                orientation=Quaternion(*down(gyaw, 0.0)),
                            )
                        }
                    )
                    self.rec["plan_calls"] += 1
                    if not r.succeeded:
                        break
                if r.succeeded:
                    bar.update(
                        gx=gx,
                        gy=gy,
                        gyaw=gyaw,
                        dyaw=dyaw,
                        grasp_offset=off,
                        tip=tip,
                        tilt=0.0,
                        open=OPEN_MAX,
                        top=self.top_at(bar, off),
                        slope=0.0,
                        cut_live=True,
                    )
                    self.log(
                        step="angled_grasp", dyaw=dyaw, off=round(off, 3), score=round(score, 2)
                    )
                    return None
                msg = f"angled {dyaw} deg offset {off:+.3f}: {str(r.message)[:60]}"
            return msg
        finally:
            self.rec["plan_s"] = round(self.rec.get("plan_s", 0) + time.time() - t0, 1)
            if not bar.get("cut_live"):
                self.box_filter.clear_box("target")
                self.clear_ghosts()

    def clear_ghosts(self):
        for n in getattr(self, "ghost_names", []):
            self.box_filter.clear_box(n)
        self.ghost_names = []

    def hold(self, bar):
        """The bar is in the fingers: the planner carries it on the TCP, checked against
        everything else, and the map leaves it out wherever the hand takes it. Its planner
        box is a little smaller than the bar, so where it lies now (on the counter, against
        a neighbour) is not already a collision."""
        if self.dry:
            return
        here = self.arm.pose()
        p, q = here.position, here.orientation
        world_tcp = np.eye(4)
        world_tcp[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        world_tcp[:3, 3] = [p.x, p.y, p.z]
        height = max(bar["top"] - bar["floor"], 0.012)
        world_bar = np.eye(4)
        world_bar[:3, :3] = R.from_euler("z", bar["yaw"]).as_matrix()
        world_bar[:3, 3] = [bar["cx"], bar["cy"], bar["floor"] + height / 2]
        quat = R.from_matrix(world_bar[:3, :3]).as_quat()
        size = [max(bar["L"] - 0.02, 0.04), max(bar["W"] - 0.012, 0.02), max(height - 0.008, 0.006)]
        centre = world_bar[:3, 3] + [0.0, 0.0, 0.002]
        self.mm.remove_obstacle(HELD)
        self.mm.add_obstacle(
            HELD,
            Pose(position=Vector3(*centre), orientation=Quaternion(*quat)),
            "box",
            size,
            None,
            HAND_LINKS,
        )
        if not self.mm.attach_obstacle(HELD, "link_tcp", HAND_LINKS):
            self.log(step="hold", ok=False, why="planner would not attach the bar")
        tcp_bar = np.linalg.inv(world_tcp) @ world_bar
        self.riding.ride_box(
            HELD,
            Pose(
                position=Vector3(*tcp_bar[:3, 3]),
                orientation=Quaternion(*R.from_matrix(tcp_bar[:3, :3]).as_quat()),
            ),
            Vector3(bar["L"] + 0.03, bar["W"] + 0.03, height + 0.03),
            "link_tcp",
        )

    def unhold(self, planner_only=False):
        """Out of the planner (before the bar goes down into its slot, the floor and the bars
        there would block it); with planner_only False, back into the map too."""
        if self.dry:
            return
        self.mm.remove_obstacle(HELD)
        if not planner_only:
            self.riding.drop_box(HELD)

    def note_nudge(self, bar, xyz):
        """A bar refused only because a neighbour lies flush against one long side, with
        free counter on the other: remember it, to slide it NUDGE over to the free side."""
        if CLUTTER_WALLS:
            return
        nv = np.array([-math.sin(bar["yaw"]), math.cos(bar["yaw"])])
        ax = np.array([math.cos(bar["yaw"]), math.sin(bar["yaw"])])
        X, Y, Z = xyz[..., 0], xyz[..., 1], xyz[..., 2]
        ok = ~np.isnan(Z) & (Z < 0.25)
        half_w = bar["W"] / 2 if bar["W"] < 0.05 else 0.02
        free = []
        for sgn in (1, -1):
            rel = np.stack([X - bar["cx"], Y - bar["cy"]], -1)
            a_, v_ = rel @ ax, (rel @ nv) * sgn
            # the strip the bar slides into, and a finger's width past it
            m = (
                ok
                & (np.abs(a_) < bar["L"] / 2)
                & (v_ > half_w + 0.005)
                & (v_ < half_w + NUDGE + 0.02)
            )
            # 12-02: the floor estimate read 1 cm under the bare counter beside a flush pair
            # (0.003 vs -0.007) and the free side was missed: free = lower than any bar's top
            free.append(
                m.sum() > 50
                and float(np.percentile(Z[m], 95)) < min(bar["floor"] + 0.012, bar["top"] - 0.010)
            )
        if free[0] != free[1]:
            d = (nv if free[0] else -nv).tolist()
            # 12-02: of two flush bars, push the one whose free side faces away from the baskets
            if self.nudgeable is None or d[1] < self.nudgeable["dir"][1]:
                self.nudgeable = {"bar": bar, "dir": d}

    def rail_nudge(self, bar):
        """A bar out of reach beside the lower basket's near rail (y = SORT_NEAR[2]): press on its
        end farthest from the rail and slide it straight away, or None if that is not clearly
        safe. 12-02 14:12 the first wall nudge pressed a bar caught under the rim and the arm
        stopped beside the wire: the bar, the fingers and the planner must all keep clear."""
        rail = SORT_NEAR[2]
        if not (SORT_NEAR[0] - 0.05 < bar["cx"] < SORT_NEAR[1] + 0.05):
            return None
        ax = np.array([math.cos(bar["yaw"]), math.sin(bar["yaw"])])
        nv = np.array([-ax[1], ax[0]])
        c = np.array([bar["cx"], bar["cy"]])
        corners = [
            c + ax * a * bar["L"] / 2 + nv * b * bar["W"] / 2 for a in (-1, 1) for b in (-1, 1)
        ]
        gap = rail - max(p[1] for p in corners)
        if gap < RAIL_BAR_GAP:
            self.log(
                step="rail_nudge", ok=False, why=f"bar {gap:.3f} m from the rail: may be under it"
            )
            return None
        # press on the body, on the end away from the rail
        s = bar["L"] / 2 - 0.03
        press = min((c + ax * s, c - ax * s), key=lambda p: p[1])
        if rail - press[1] < RAIL_PRESS_GAP:
            self.log(
                step="rail_nudge",
                ok=False,
                why=f"press point {rail - press[1]:.3f} m from the rail",
            )
            return None
        dist = float(np.clip(bar["cy"] - (rail - RAIL_TARGET), 0.03, 0.06))
        # the planner (rail walls in its model, its gripper held open: wider than the closed
        # fingers) must call the press pose and the end of the slide free
        # fingers (closed to press) lined up along the rail: in the planner's model they are
        # open, and that way they open along the rail, not toward it
        yaw = gripper_yaw(math.pi / 2)
        self.cut(bar)
        try:
            for xy in (press, press - np.array([0.0, dist])):
                for z in (bar["top"] + 0.06, bar["top"] + 0.01):
                    r = self.mm.plan_to_poses(
                        {
                            "manipulator": PoseStamped(
                                frame_id="world",
                                position=Vector3(float(xy[0]), float(xy[1]), z),
                                orientation=Quaternion(*down(yaw)),
                            )
                        }
                    )
                    if not r.succeeded:
                        self.log(step="rail_nudge", ok=False, why=f"planner: {str(r.message)[:80]}")
                        return None
        finally:
            self.box_filter.clear_box("target")
            self.clear_ghosts()
        self.log(
            step="rail_nudge",
            ok=True,
            press=[round(float(v), 3) for v in press],
            dist=round(dist, 3),
        )
        return {
            "bar": bar,
            "dir": [0.0, -1.0],
            "dist": dist,
            "press": [float(v) for v in press],
            "yaw": yaw,
        }

    def nudge(self, n):
        """Press closed fingertips on the bar's top and slide it over, then lift."""
        bar, d = n["bar"], np.array(n["dir"])
        yaw = n.get("yaw", gripper_yaw(bar["yaw"]))
        self.log(
            step="nudge",
            cx=round(bar["cx"], 3),
            cy=round(bar["cy"], 3),
            dir=[round(v, 2) for v in d],
        )
        if self.dry:
            return
        self.cut(bar)
        self.grip(0.0, wait=1.0)
        try:
            px, py = n.get("press", (bar["cx"], bar["cy"]))
            self.pose((px, py, bar["top"] + 0.06), yaw, "nudge_above")
            press = bar["top"] - 0.004
            self.arm.move_linear(
                dz=press - (bar["top"] + 0.06), check_collision=False, speed_scale=0.17
            )
            self.arm.move_linear(
                dx=float(d[0]) * n.get("dist", NUDGE),
                dy=float(d[1]) * n.get("dist", NUDGE),
                check_collision=False,
                speed_scale=0.17,
            )
            self.arm.move_linear(dz=0.08, check_collision=False, speed_scale=0.17)
        finally:
            self.box_filter.clear_box("target")
            self.clear_ghosts()
            self.grip(OPEN_MIN, wait=0.5)

    def cut(self, bar):
        self.unhold()  # left by a place that failed
        floor = bar["floor"]
        cut = Pose(
            position=Vector3(bar["cx"], bar["cy"], (floor + bar["top"]) / 2 + 0.05),
            orientation=Quaternion(*R.from_euler("z", bar["yaw"]).as_quat()),
        )
        self.box_filter.set_box(
            "target",
            cut,
            Vector3(
                bar["L"] + CUT_PAD,
                bar.get("open", FINGER_OPEN) + CUT_PAD,
                bar["top"] - floor + 0.12,
            ),
            "world",
        )
        # 12-01: the map kept ghosts of bars already taken (up to 8.5 cm over a 2 cm bar);
        # cut the basket's inside above what the fresh photo sees
        self.ghost_names = []
        near = [
            c
            for c in bar.get("ghost_cells", [])
            if math.hypot(c[0] - bar["cx"], c[1] - bar["cy"]) < GHOST_RADIUS
        ]
        for i, (gx, gy, top) in enumerate(near):
            z0 = top + GHOST_MARGIN
            self.box_filter.set_box(
                f"ghost_{i}",
                Pose(position=Vector3(gx, gy, (z0 + 0.30) / 2)),
                Vector3(GHOST_CELL, GHOST_CELL, 0.30 - z0),
                "world",
            )
            self.ghost_names.append(f"ghost_{i}")
        time.sleep(CUT_WAIT)

    def choose(self, rgb, xyz, k=0):
        """One picker call lists up to 4 bars; each is checked with depth (fast), and only one
        that passes is planned. All refused: ask once more, telling the picker why."""
        last = None
        refused = []  # (ends, why): told to the picker so it picks another bar
        picks = 0
        # 12-02: the last call's other candidates, on a fresh photo from the same pose: if one
        # still passes depth and reach, no picker call this cycle
        spares, self.spares = getattr(self, "spares", []), []
        if spares and not getattr(self, "look_alt", False) and not self.look_far:
            for j, cand in enumerate(spares):
                bar, why = self.check_cand(cand, rgb, xyz, f"{k * 10:02d}_r{j}")
                if bar is not None and self.reachable(bar) is None:
                    self.log(step="reused_pick", cand=j, of=len(spares))
                    self.spares = [c for c in spares if c is not cand]
                    return bar, None, []
            self.log(step="reuse_failed", n=len(spares))
        for call in range(2):
            told = self.run_refused[-8:] + [r for r in refused if r not in self.run_refused]
            cands, why = self.ask(rgb, xyz, k * 10 + call, told)
            if cands is None:
                return None, why, []
            ok = []
            for j, cand in enumerate(
                cands
            ):  # depth checks on all (fast), then plan the most exposed first
                picks += 1
                self.rec["picks"] = picks
                bar, why = self.check_cand(cand, rgb, xyz, f"{k * 10 + call:02d}_{j}")
                if bar is not None:
                    ok.append((j, cand, bar))
                    continue
                self.log(step="pick_refused", cand=j, why=why)
                refused.append((cand["ends"], why))
                self.run_refused.append((cand["ends"], why))
                last = why
            # 12-02: bars resting on others (top 3 cm or more over the floor) slipped out in
            # 4 of 6 grasps, bars lying flat in 1 of 9: the flat ones first
            # 12-02: angled grasps (no straight one clear) missed 6 of 29, the fingers landing on
            # neighbours: bars with a straight grasp go first
            ok.sort(
                key=lambda t: (
                    CLUTTER_WALLS and t[2]["rim_d"] < 0.07,
                    not t[2].get("clear_offsets"),
                    t[2]["top"] - t[2]["floor"] >= RAISED,
                    -t[2]["exposure"],
                )
            )
            self.log(step="ranked", order=[(j, round(b["exposure"], 3)) for j, _, b in ok])
            for j, cand, bar in ok:
                why = self.reachable(bar)
                if why is None:
                    self.spares = [c for jj, c, _ in ok if jj != j]
                    return bar, None, []
                why = f"gripper cannot reach it: {why}"
                # 12-02: bars beside the sort basket's near wall: the fingers would hit it.
                # Slide such a bar away from the wall, toward the pick area.
                # Off (12-02 14:12): its first push stopped the arm after 7 mm beside the basket
                # wall (likely the bar caught under the rim wire); needs a safer push first.
                if (
                    WALL_NUDGE_ON
                    and not CLUTTER_WALLS
                    and bar["cy"] > SORT_NEAR[2] - WALL_NUDGE_ZONE
                ):
                    n = self.rail_nudge(bar)
                    if n is not None:
                        self.nudgeable = n
                self.log(step="pick_refused", cand=j, why=why)
                refused.append((cand["ends"], why))
                self.run_refused.append((cand["ends"], why))
                last = why
        return None, f"{picks} picks refused; last: {last}", ["refused"]

    def ask(self, rgb, xyz, k, refused):
        """The picker's candidate bars, best first; or (None, why)."""
        try:
            X, Y = xyz[..., 0], xyz[..., 1]
            keep = (
                (X > CLUTTER_INNER[0])
                & (X < CLUTTER_INNER[1])
                & (Y > CLUTTER_INNER[2])
                & (Y < CLUTTER_INNER[3])
            )
            if (
                keep.any()
            ):  # depth holes on shiny wrappers, inside the basket's image area, stay bright
                vs, us = np.nonzero(keep)
                hole = np.zeros_like(keep)
                hole[vs.min() : vs.max() + 1, us.min() : us.max() + 1] = True
                keep |= hole & np.isnan(X)
            room = [f"{r['label']}: {CAP - r['n']} places left" for r in self.rows.values()]
            ans = (
                ask_api(
                    rgb,
                    LOG,
                    k,
                    None,
                    refused,
                    keep,
                    hint="Room in the sorted rows - "
                    + "; ".join(room)
                    + ". Any colour may be picked; a full row's colour goes in the other row.",
                )
                if self.picker == "api"
                else ask_file(rgb, LOG, k)
            )
        except Exception as e:
            return None, f"picker: error {type(e).__name__}: {str(e)[:120]}"
        self.rec["api_s"] = self.rec.get("api_s", 0) + ans.get("api_s", 0)
        if "none" in ans:
            return None, f"picker: {ans['none']}"
        return ans["cands"], None

    def scene_cells(self, xyz):
        """Per photo: the pile's top and, per 3 cm cell, the highest thing seen (map ghosts lie above)."""
        if getattr(self, "_cells_for", None) is xyz:
            return self._cells
        X, Y = xyz[..., 0], xyz[..., 1]
        # median-filtered (speckle); 3 cm in from the rims (wires); under 25 cm (the camera sees its own fingers)
        Z = xyz[..., 2]
        Zm = cv2.medianBlur(np.nan_to_num(Z, nan=-1).astype(np.float32), 5)
        x0, x1, y0, y1 = CLUTTER
        m = (
            (X > x0 + 0.03)
            & (X < x1 - 0.03)
            & (Y > y0 + 0.03)
            & (Y < y1 - 0.03)
            & ~np.isnan(Z)
            & (Z < 0.25)
            & (Zm < 0.25)
        )
        pile_top = float(np.percentile(Zm[m], 99.8)) if m.sum() > 500 else 0.10
        cells = []
        xi, yi = (
            GHOST_AREA[:2],
            GHOST_AREA[2:],
        )  # 12-02: past the tape too: a bar on its edge kept ghosts under the fingers
        for cx0 in np.arange(xi[0], xi[1] - 1e-6, GHOST_CELL):
            for cy0 in np.arange(yi[0], yi[1] - 1e-6, GHOST_CELL):
                cm = (
                    (X >= cx0)
                    & (X < cx0 + GHOST_CELL)
                    & (Y >= cy0)
                    & (Y < cy0 + GHOST_CELL)
                    & ~np.isnan(Z)
                    & (Z < 0.25)
                    & (Zm < 0.25)
                )
                top = (
                    float(np.percentile(Zm[cm], 99)) if cm.sum() > 30 else pile_top
                )  # unseen: the pile's top
                cells.append((float(cx0 + GHOST_CELL / 2), float(cy0 + GHOST_CELL / 2), top))
        self._cells_for, self._cells = xyz, (pile_top, cells, basket_floor(xyz, CLUTTER_INNER)[0])
        return self._cells

    def check_cand(self, ans, rgb, xyz, tag):
        """Depth checks on one candidate: one bar, in the clutter basket, fingers land clear,
        some grasp height works. (bar, None) or (None, why). No planning here."""
        bar, err = bar_from_ends(xyz, ans["ends"])
        if err:
            return None, err
        # 12-03: an end at the photo's edge: 5 of 12 such picks missed (3 slips this run)
        H, W = xyz.shape[:2]
        if (
            not self.look_far
            and min(min(u, v, W - 1 - u, H - 1 - v) for u, v in bar["ends_px"]) < 8
        ):
            self.edge_far = True
            return None, "an end is at the photo's edge (more may be out of view): far look first"
        x0, x1, y0, y1 = CLUTTER_INNER
        if not (x0 < bar["cx"] < x1 and y0 < bar["cy"] < y1):
            return None, "that bar is outside the clutter basket (already sorted): never pick it"
        # 12-03: refused until a bar near it is moved (a miss after 2 cycles hit the same
        # neighbour again); the run loop's fresh try forgets them when nothing else is left
        for fx, fy, r, _k0, _n0 in self.failed:
            if math.hypot(bar["cx"] - fx, bar["cy"] - fy) < r:
                return (
                    None,
                    "missed it just now (likely pinned under a neighbour): another bar first",
                )
        bad = check_single(bar)
        draw_choice(rgb, bar, LOG / f"pick_{tag}_chosen.jpg", ok=bad is None)
        if bad:
            return None, bad
        bar["pile_top"], bar["ghost_cells"], bar["floor"] = self.scene_cells(xyz)
        self.centre_across(bar, xyz)
        (u1, v1), (u2, v2) = bar["ends_px"]
        px = [
            rgb[int(v1 + (v2 - v1) * t), int(u1 + (u2 - u1) * t)]
            for t in np.linspace(0.25, 0.75, 15)
        ]
        bar["rgb"] = np.median(np.array(px, float), 0).round().tolist()
        bar["label"] = str(ans.get("colour", "")).strip().lower()
        # 12-01: W often saturates (neighbours at the same height); fully open, a finger landed on one
        bar["open"] = float(np.clip(bar["W"] + OPEN_MARGIN, OPEN_MIN, OPEN_MAX))
        x0, x1, y0, y1 = CLUTTER
        if (
            CLUTTER_WALLS
            and min(bar["cx"] - x0, x1 - bar["cx"], bar["cy"] - y0, y1 - bar["cy"]) < 0.07
        ):
            bar["open"] = float(
                np.clip(bar["W"] + 0.006, 0.042, OPEN_MIN)
            )  # by a wall: the wall-side finger fits between bar and rail, never past it
        tip = max(bar["top"] - GRASP_DEPTH, bar["floor"] + FLOOR_CLEAR)
        # slide the grasp along the bar to where both fingers land clear
        ax = np.array([math.cos(bar["yaw"]), math.sin(bar["yaw"])])
        c0 = np.array([bar["cx"], bar["cy"]])
        x0, x1, y0, y1 = CLUTTER
        # 12-02: a lone bar whose width saturates (5.4 cm) left 1 mm a side at 5.6 cm and both
        # fingers stayed open on it, twice: on the counter, open wider first where both sides
        # are clear that far out (no rims there; the depth check tests the real opening)
        opens = [bar["open"]]
        if not CLUTTER_WALLS:
            wide = float(np.clip(bar["W"] + 0.016, OPEN_MIN, OPEN_WIDE))
            if wide > bar["open"] + 0.002:
                opens = [wide, bar["open"]]
        for bar["open"] in opens:
            clear = []
            for off in GRASP_OFFSETS:  # nearest the centre first
                if abs(off) > bar["L"] / 2 - END_KEEP:
                    continue  # too near an end: the fingers slide off it
                c = c0 + ax * off
                if not rim_clear(
                    c, ax, bar["open"], max(bar["top"] - GRASP_DEPTH, bar["floor"] + FLOOR_CLEAR)
                ):
                    continue  # 12-01: a finger took the far rim instead of the bar
                sides = clear_for_fingers(
                    dict(bar, cx=float(c[0]), cy=float(c[1])),
                    xyz,
                    bar["open"],
                    GRASP_DEPTH,
                    per_side=True,
                )
                # 12-01: one side free is enough: a tilt raises the finger on the high side
                if not CLUTTER_WALLS and max(sides) > self.top_at(bar, off) - SIDE_GAP:
                    continue  # 12-02: flat neighbours as tall as the bar: a finger lands on one (7 of 8 misses)
                if min(sides) <= self.top_at(bar, off) - MIN_GRIP + SIDE_CONTACT:
                    clear.append((off, c, sides))
            if clear:
                break
        # 12-03 speed: angled grasps (~1-2 s a bar) only when needed: no straight grasp
        # here, or none of them plans (reachable); same checks, same result
        bar["_xyz"], bar["angled"] = xyz, None
        if not clear and not self.angled(bar):
            self.note_nudge(bar, xyz)
            return (
                None,
                "fingers would press on a neighbour, or the rim is too near, everywhere along it (no angled grasp either)",
            )
        if not clear:
            a = bar["angled"][0]
            bar.update(
                clear_offsets=[],
                gx=a[1],
                gy=a[2],
                tip=a[4],
                side_max=0.0,
                exposure=bar["top"] - a[4] - GRASP_DEPTH,
                rim_d=float(
                    min(
                        bar["cx"] - CLUTTER[0],
                        CLUTTER[1] - bar["cx"],
                        bar["cy"] - CLUTTER[2],
                        CLUTTER[3] - bar["cy"],
                    )
                ),
            )
            return bar, None
        bar["clear_offsets"] = [
            (float(o), float(c[0]), float(c[1]), [float(z) for z in sd]) for o, c, sd in clear
        ]
        off, c, side = clear[0]
        bar["grasp_offset"] = float(off)
        bar["gx"], bar["gy"] = float(c[0]), float(c[1])
        bar["tip"], bar["side_max"] = tip, max(clear[0][2])
        if not any(
            self.tilted_tip(bar, math.radians(t), sd, o) is not None
            for t in TILTS_DEG
            for o, _, _, sd in bar["clear_offsets"]
        ):
            if not self.angled(bar):
                return None, "no grasp height: fingers would press too deep on a neighbour"
            bar["clear_offsets"] = []  # only angled grasps are left
        # how far the bar stands above what is beside it, best place along it: the most exposed goes first
        bar["exposure"] = max(
            (self.top_at(bar, o) - max(sd) for o, _, _, sd in bar["clear_offsets"]),
            default=bar["top"] - bar["angled"][0][4] - GRASP_DEPTH if bar.get("angled") else -1.0,
        )
        x0, x1, y0, y1 = CLUTTER  # bars by a wall go last: the easy ones first (user, 12-01)
        bar["rim_d"] = float(min(bar["cx"] - x0, x1 - bar["cx"], bar["cy"] - y0, y1 - bar["cy"]))
        return bar, None

    def centre_across(self, bar, xyz):
        """Centre the bar across its axis on its top face in depth, and measure its width:
        the picker's ends can be 1-2 cm off, enough to land a finger on the bar's top."""
        c, s_ = math.cos(bar["yaw"]), math.sin(bar["yaw"])
        rel = xyz[..., :2] - [bar["cx"], bar["cy"]]
        u = rel[..., 0] * c + rel[..., 1] * s_
        v = -rel[..., 0] * s_ + rel[..., 1] * c
        Z = xyz[..., 2]
        m = (
            ~np.isnan(Z)
            & (np.abs(u) < bar["L"] * 0.3)
            & (np.abs(v) < 0.045)
            & (Z > bar["top"] - 0.008)
            & (
                Z < bar["top"] + 0.03
            )  # 12-02: not the gripper's own fingers (z ~0.45) seen over the bar
        )
        if m.sum() < 50:
            return
        lo, hi = np.percentile(v[m], 5), np.percentile(v[m], 95)
        # 12-02: a neighbour 3 cm off at nearly the bar's height pulled the 5-95% span (and the
        # centre) between the two, twice onto the same lone bar: centre on the one continuous
        # raised band across the bar nearest the picker's line instead
        band = self.raised_band(u, v, Z, bar)
        if band is not None:
            lo, hi = band
        shift = float(np.clip((lo + hi) / 2, -0.03, 0.03))
        bar["cx"] += -s_ * shift
        bar["cy"] += c * shift
        bar["W"] = float(np.clip(hi - lo, 0.036, 0.054))
        bar["centre_shift"] = round(shift, 4)
        self.log(step="centre_across", shift=round(shift, 4), W=round(bar["W"], 3))

    @staticmethod
    def raised_band(u, v, Z, bar, step=0.0025):
        """(lo, hi) across the bar of the continuous run of bins (median height over the
        middle of the bar) within 6 mm of its top, the one nearest v = 0; None if none."""
        mid = ~np.isnan(Z) & (np.abs(u) < bar["L"] * 0.3) & (Z < bar["top"] + 0.03)
        edges = np.arange(-0.05, 0.05 + 1e-9, step)
        high = []
        for a, b in itertools.pairwise(edges):
            m = mid & (v >= a) & (v < b)
            high.append(m.sum() >= 8 and float(np.median(Z[m])) > bar["top"] - 0.006)
        runs, start = [], None
        for i, h in enumerate([*high, False]):
            if h and start is None:
                start = i
            elif not h and start is not None:
                runs.append((edges[start], edges[i]))
                start = None
        runs = [r for r in runs if r[1] - r[0] >= 0.015]  # a bar is at least 1.5 cm wide
        if not runs:
            return None
        return min(runs, key=lambda r: 0.0 if r[0] <= 0.0 <= r[1] else min(abs(r[0]), abs(r[1])))

    # ---- sorting ----
    def slot_for(self, bar):
        """One basket per colour: a colour keeps to the basket its first bar went in; a new
        colour takes an empty basket. A full basket overflows into the other one."""
        label = bar.get("label") or "?"
        bins = {}
        for i, row in self.rows.items():
            bins.setdefault(ROW_BIN[i], set()).add(row.get("label"))
        mine = [b for b, labs in bins.items() if label in labs]
        if not mine:
            mine = [b for b in dict.fromkeys(ROW_BIN) if b not in bins]
        for i in range(len(ROW_X)):
            if ROW_BIN[i] not in mine:
                continue
            row = self.rows.get(i)
            if row is None:
                self.rows[i] = {"lab": lab(bar["rgb"]), "n": 0, "rgb": bar["rgb"], "label": label}
                return i, (ROW_X[i], SLOT_Y[0])
            if row.get("label") == label and row["n"] < CAP:
                return i, (ROW_X[i], slot_of(row["n"])[0])
        # its basket is full (or a third colour): any free place, so every bar gets in
        for i in range(len(ROW_X)):
            if i not in self.rows:
                self.rows[i] = {"lab": lab(bar["rgb"]), "n": 0, "rgb": bar["rgb"], "label": label}
                self.log(step="overflow", label=label, row=i)
                return i, (ROW_X[i], SLOT_Y[0])
        open_rows = sorted((r["n"], i) for i, r in self.rows.items() if r["n"] < CAP)
        if not open_rows:
            # 12-03 (user): full rows never stop the sort while bars are left: its own row
            # first, else the least filled, stacked on the pile
            own = [i for i, r in self.rows.items() if r.get("label") == label]
            i = own[0] if own else min((r["n"], i) for i, r in self.rows.items())[1]
            self.log(step="past_full", label=label, row=i, n=self.rows[i]["n"])
            return i, (ROW_X[i], slot_of(self.rows[i]["n"])[0])
        i = open_rows[0][1]
        self.log(step="overflow", label=label, row=i)
        return i, (ROW_X[i], slot_of(self.rows[i]["n"])[0])

    def slot_height(self, sx, sy, k=None):
        """Height of what lies in the slot (long along x) above the basket floor, from a photo
        at the carry height over it; None when the slot is not in view."""
        rgb, xyz = world_cloud(self.app, settle=0.5)
        if k is not None:
            Image.fromarray(rgb).save(LOG / f"placed_{k:02d}.jpg")
        X, Y, Z = xyz[..., 0], xyz[..., 1], xyz[..., 2]
        ok = ~np.isnan(Z)
        foot = ok & (np.abs(X - sx) < 0.05) & (np.abs(Y - sy) < 0.012)
        ring = (
            ok
            & (np.abs(X - sx) < 0.09)
            & (np.abs(Y - sy) < 0.09)
            & ~((np.abs(X - sx) < 0.08) & (np.abs(Y - sy) < 0.03))
        )
        if foot.sum() < 30 or ring.sum() < 30:
            self.log(step="slot_height", ok=None, why="slot not in view", n_foot=int(foot.sum()))
            return None
        return float(np.percentile(Z[foot], 50)) - float(np.percentile(Z[ring], 10))

    # ---- one pick and place ----
    def cycle(self, k):
        self.k = k
        t0 = time.time()
        rgb, xyz = self.look(f"look_{k:02d}")
        self.look_xyz = xyz  # the sort slots are in view too: their piles, for the release
        self.rec["look_s"] = round(time.time() - t0, 1)
        t1 = time.time()
        bar, why, reasons = self.choose(rgb, xyz, k)
        self.rec["choose_s"] = round(time.time() - t1, 1)
        if why:
            self.rec["why"] = why[:150]
            self.log(step="choose", ok=False, why=why, tried=reasons)
            return "empty" if why.startswith("picker: empty") else "skip"
        yaw = bar.get("gyaw", gripper_yaw(bar["yaw"]))
        self.log(
            step="choose",
            ok=True,
            cx=round(bar["cx"], 3),
            cy=round(bar["cy"], 3),
            top=round(bar["top"], 3),
            L=round(bar["L"], 3),
            W=round(bar["W"], 3),
            yaw_deg=round(math.degrees(yaw), 1),
            rgb=bar["rgb"],
            label=bar.get("label"),
            tip=round(bar["tip"], 3),
            side=round(bar["side_max"], 3),
            tilt_deg=round(math.degrees(bar.get("tilt", 0.0))),
            offset=round(bar.get("grasp_offset", 0.0), 3),
            passed=reasons,
        )
        self.rec.update(
            label=bar.get("label"),
            tilt=round(math.degrees(bar.get("tilt", 0.0))),
            offset=round(bar.get("grasp_offset", 0.0), 3),
            top=round(bar["top"], 3),
            slope=round(bar.get("slope", 0.0), 3),
        )
        slot = self.slot_for(bar)
        if slot is None:
            self.log(step="slot", ok=False, why="rows full")
            return "full"
        row, (sx, sy) = slot
        # the bar's centre sits off the TCP when grasped off-centre: carry that offset to the slot
        c_rel = R.from_euler("z", -yaw).apply([bar["cx"] - bar["gx"], bar["cy"] - bar["gy"], 0.0])
        # place yaw 0 or 180 deg (the fingers are symmetric): the one that keeps the TCP nearer
        # the basket's middle along x, away from the rims
        mid_x = (ROW_BIN[row][0] + ROW_BIN[row][1]) / 2 if ROW_BIN[row] is SORT_NEAR else ROW_X[row]
        opts = []
        rel = bar["yaw"] - yaw  # the bar's axis in the hand (0/180, or the grasp angle)
        for pyaw in (-rel, math.pi - rel):  # bar along x in its row
            off = R.from_euler("z", pyaw).apply(c_rel)
            opts.append((abs(ROW_X[row] - off[0] - mid_x), pyaw, -float(off[0]), -float(off[1])))
        _, pyaw, dx, dy = min(opts)
        # 12-01 20:00: over the top basket, at 22 cm the wrist (link5) meets the rod box above it
        tz = TRAVEL_Z if ROW_BIN[row] is SORT_NEAR else TRAVEL_Z_FAR
        self.rec["place_shift"] = [round(dx, 3), round(dy, 3), round(math.degrees(pyaw))]
        floor = bar["floor"]
        base_tip = max(floor + PLACE_CLEAR + BAR_T - (bar["top"] - bar["tip"]), PLACE_TIP_MIN)
        lift = PLACE_CLEAR + BAR_T - (bar["top"] - bar["tip"])  # fingertip over the rest surface

        def release(sx, sy, n):
            """12-03: just over the pile in the slot, measured on this cycle's look (the
            fixed 2.2 cm a layer let go ~7 cm over piles that spread out); else the estimate."""
            top = None if self.dry else pile_top(self.look_xyz, sx, sy)
            if top is None:
                return base_tip + layer_lift(n)
            self.rec["pile_top"] = round(top, 3)
            return float(np.clip(top + lift + PILE_MARGIN, base_tip, PLACE_TIP_MAX))

        place_tip = release(sx, sy, self.rows[row]["n"])
        n_start = self.rows[row]["n"]
        # the target bar and the finger strips leave the planner's map while we grasp it
        self.run_refused = []  # a grasp moves the pile: earlier refusals may no longer hold
        if not bar.pop("cut_live", False):
            self.cut(bar)
        try:
            self.grip(bar["open"], wait=0.3)  # it opens on the way down to the pregrasp pose
            self.pose(
                (bar["gx"], bar["gy"], bar["tip"] + PRE_DZ),
                yaw,
                "pregrasp",
                bar.get("tilt", 0.0),
                NEAR,
            )
            self.descend(bar, yaw)
            self.grip(0.0, wait=1.8, settle=True)
            gap = 0.0 if self.dry else self.opening()
            held = self.dry or gap > EMPTY_GRIP
            pinch = (
                not self.dry and (gap > WIDE_GRIP or gap > bar["open"] - 0.004)
            )  # 12-01: barely closed = on a rail or a top, not round the bar   # stopped on the bar's top or a neighbour, not round it
            self.rec["grip"] = round(gap, 4)
            self.log(
                step="grasp",
                ok=held and not pinch,
                opening=round(gap, 4),
                bar_W=round(bar["W"], 3),
                pinch=pinch,
            )
            if pinch:
                if not self.dry:
                    self.snap(f"pinch_{k:02d}")  # where the fingers stopped
                self.grip(FINGER_OPEN, wait=0.8)
                held = False
            self.holding = held and not self.dry
            if held:
                self.hold(bar)
            # 12-02 speed: held, straight up to the carry height in one go (was 10 cm, a stop,
            # then a planned move up)
            # 12-03: to the top basket the held bar's carry at 16 cm failed every plan: lift to 22
            lz = TRAVEL_Z if ROW_BIN[row] is SORT_NEAR else LIFT_Z_FAR
            self.lift_traced(lz - bar["tip"] if held and not self.dry else PRE_DZ, k, held)
            self.lift_open = 0.0 if self.dry else self.opening()
            if held and not self.dry and self.lift_open < EMPTY_GRIP:
                self.log(
                    step="lift",
                    ok=False,
                    why="slipped out on the lift",
                    opening=round(self.opening(), 4),
                )
                self.rec["why"] = "slipped on lift"
                held = False
                self.holding = False
        except BaseException:
            self.box_filter.clear_box("target")
            self.clear_ghosts()
            raise
        if not held:
            self.unhold()
            self.box_filter.clear_box("target")
            self.clear_ghosts()
            self.rec.setdefault(
                "why", "fingers stopped on top, not round it" if pinch else "no grip"
            )
            self.missed.append(
                (
                    bar["ends_px"],
                    "the gripper missed it last time ("
                    + (
                        "fingers stopped on top, not round it"
                        if pinch
                        else "slipped out on the lift"
                    )
                    + ")",
                )
            )
            MISSED_FILE.write_text(json.dumps(self.missed[-4:]))
            self.grip(
                bar["open"], wait=0.5
            )  # never wider than the planning model's gripper (6.6 cm)
            # 12-02: a bar pinned under a neighbour slid out and was tried again at once: skip it
            # until two more bars are placed or two cycles pass, and tell the picker
            self.failed.append((bar["cx"], bar["cy"], 0.03, k, self.n_placed))
            self.run_refused.append(
                (bar["ends_px"], "the gripper missed it just now; " + self.rec["why"])
            )
            return "miss"
        # 12-02: the cuts stay until the bar is up (the held bar rides out of the map from
        # the grasp on). Straight up is open air: if the checked lift fails, lift unchecked.
        try:
            if self.dry:
                self.pose((bar["gx"], bar["gy"], TRAVEL_Z), yaw, "lift", bar.get("tilt", 0.0))
        finally:
            self.box_filter.clear_box("target")
            self.clear_ghosts()
        while True:
            e = None
            # 12-01 20:00: at some slots only one yaw has IK; 12-02: one that failed there
            # this run goes last (each failed plan cost a few seconds)
            bad = getattr(self, "bad_yaw", set())
            self.bad_yaw = bad

            def key(o, sx=sx, sy=sy, bad=bad):
                return ((round(sx, 2), round(sy, 2), round(math.degrees(o[1])) % 360) in bad, o[0])

            for _, pyaw, dx, dy in sorted(opts, key=key):
                try:
                    self.pose((sx + dx, sy + dy, tz), pyaw, "carry")
                    # 12-02: straight down from the carry height, no stop 10 cm over the slot
                    self.unhold(planner_only=True)
                    self.linear(place_tip - tz)
                    e = None
                    break
                except MotionError as err:
                    e = err
                    bad.add((round(sx, 2), round(sy, 2), round(math.degrees(pyaw)) % 360))
                    self.log(
                        step="place_yaw_blocked", yaw=round(math.degrees(pyaw)), err=str(err)[:120]
                    )
            if e is None:
                break
            if True:
                self.log(step="place_blocked", row=row, slot=self.rows[row]["n"], err=str(e)[:160])
                self.rows[row]["n"] += 1  # leave that slot empty, take the next one
                if self.rows[row]["n"] - n_start >= len(SLOT_Y):
                    # never let go above the basket: that is a drop. Stop holding it.
                    raise MotionError("no slot in this row is reachable", e)
                sy = slot_of(self.rows[row]["n"])[0]
                sx, place_tip = ROW_X[row], release(ROW_X[row], sy, self.rows[row]["n"])
        grip_at_place = 0.0 if self.dry else self.opening()
        in_hand = self.dry or grip_at_place > EMPTY_GRIP
        # 12-02 speed: a few mm open frees the bar; no need to wait for the full opening
        self.grip(min(FINGER_OPEN, bar["W"] + 0.015), wait=0.3, settle=True)  # 12-03: was 0.5
        self.linear(tz - place_tip)  # straight back up to the carry height
        self.unhold()
        self.holding = False
        h_after = None  # 12-02 speed: no photo of the slot (~1 s); the next look shows it
        if not in_hand and self.lift_open > EMPTY_GRIP:
            # 12-02: a bar hanging by its end reads as an empty grip at the place but still
            # lands in the slot: only then look at the slot to tell
            h_after = self.slot_height(sx, sy, k)
            in_hand = h_after is not None and h_after > 0.01
        # in the fingers at the release, over the slot: it is in the sort basket. The height
        # says whether it lies neatly on its layer (logged, not a failure)
        layer = slot_of(self.rows[row]["n"])[1]
        neat = None if h_after is None else h_after > 0.025 * (layer + 1) - 0.012
        seen = self.dry or in_hand
        self.rec["neat"] = neat
        if seen:
            self.rows[row]["n"] += 1
            self.save_rows()
        self.rec.update(row=row, slot=self.rows[row]["n"] - 1, place_seen=seen)
        self.log(
            step="place",
            ok=seen,
            row=row,
            slot=self.rows[row]["n"] - 1,
            x=sx,
            y=sy,
            place_tip=round(place_tip, 3),
            grip_at_place=round(grip_at_place, 4),
            in_hand=in_hand,
            h_after=None if h_after is None else round(h_after, 4),
        )
        if not in_hand:
            return "lost"  # it left the fingers on the way: the next look shows where
        self.failed = [
            f for f in self.failed if math.hypot(bar["cx"] - f[0], bar["cy"] - f[1]) > FAILED_FREE
        ]  # its neighbour is gone: try it again
        return "placed" if seen else "unseen"


if __name__ == "__main__":
    # the run loop lives in run.py (policy.py hit the repo's file size limit); imported
    # here, not at the top: run.py imports this module
    from dimos.robot.manipulators.xarm.bar_sort.run import main

    main()
