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

"""Tunables and pure helpers of the bar-sort policy (split from policy.py: the repo's
file size limit). policy.py imports everything here; autoresearch edits the numbers here."""

import math
import os
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation as R

from dimos.manipulation.sdk import MotionError
from dimos.robot.manipulators.xarm.bar_sort.scene import (
    CLUTTER,
    CLUTTER_WALLS,
    SORT_FAR,
    SORT_NEAR,
)

# Run data (rows, logs, results, the picker's API key) lives outside the repo.
# Run data (rows, logs, results, the picker's API key) lives outside the repo.
DATA = Path(os.environ.get("BAR_SORT_DATA", Path.home() / "barsort_xarm6"))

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
