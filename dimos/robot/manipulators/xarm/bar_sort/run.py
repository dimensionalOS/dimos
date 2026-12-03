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

"""The bar-sort run loop: cycles until the area is empty, stuck or the baskets are full.

python -m dimos.robot.manipulators.xarm.bar_sort.run [--dry] [--max N]
"""

import argparse
import time

from dimos.manipulation.sdk import MotionError
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.manipulators.xarm.bar_sort.policy import (
    CAP,
    LOG,
    MAX_NUDGES,
    OBS_POSE,
    RESULTS,
    ROW_X,
    ArmStoppedError,
    Policy,
)
from dimos.robot.manipulators.xarm.bar_sort.scene import SORT_FAR, SORT_NEAR, add_scene, wire_cuts

COLS = (
    "run",
    "k",
    "result",
    "secs",
    "label",
    "row",
    "slot",
    "picks",
    "api_s",
    "tilt",
    "offset",
    "top",
    "slope",
    "grip",
    "place_seen",
    "neat",
    "why",
    "look_s",
    "choose_s",
    "plan_s",
    "plan_calls",
)


def write_result(run, k, res, secs, rec):
    new = not RESULTS.exists()
    with open(RESULTS, "a") as f:
        if new:
            f.write("\t".join(COLS) + "\n")
        row = dict(rec, run=run, k=k, result=res, secs=round(secs))
        f.write(
            "\t".join(str(row.get(c, "")).replace("\t", " ").replace("\n", " ") for c in COLS)
            + "\n"
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--max", type=int, default=1)
    ap.add_argument("--picker", choices=("api", "file"), default="api")
    a = ap.parse_args()
    p = Policy(a.dry, a.picker)
    add_scene(p.mm)
    # Above the baskets nothing real stands higher than the rims (the bars lie flat);
    # what the map holds there is what rode past on the arm. The rod and the wall keep
    # their own fixed boxes.
    for n in ["target"] + [f"ghost_{i}" for i in range(120)]:  # left by a run that was stopped
        try:
            p.box_filter.clear_box(n)
        except Exception:
            pass
    # 12-02: the arm's own ghost, 58 cm up by the base (the planner called the arm's real pose a
    # collision with it); it refused every grasp near the base, where the elbow goes up there
    p.box_filter.set_box(
        "self_ghost", Pose(position=Vector3(0.025, 0.14, 0.58)), Vector3(0.12, 0.12, 0.12), "world"
    )
    p.box_filter.set_box(
        "above_baskets",
        Pose(position=Vector3(0.45, -0.09, 0.30)),
        Vector3(0.62, 0.64, 0.42),
        "world",
    )  # 12-01 20:00: both baskets
    for name, c, size in wire_cuts():
        p.box_filter.set_box(name, Pose(position=Vector3(*c)), Vector3(*size), "world")
    # Inside the sort basket, below the rim, the only things are bars this policy laid
    # there (2 cm high, under the 3 cm release) and ghosts of bars since taken out: the
    # camera never looks back there, so the map would keep them. rows.json knows the slots.
    for tag, (sx0, sx1, sy0, sy1) in (("sort_inside", SORT_NEAR), ("sort_inside_far", SORT_FAR)):
        # up to 9.5 cm: it overlaps the above_baskets cut (from 9 cm), no gap for ghosts to sit in
        p.box_filter.set_box(
            tag,
            Pose(position=Vector3((sx0 + sx1) / 2, (sy0 + sy1) / 2, 0.0475)),
            Vector3(sx1 - sx0 - 0.02, sy1 - sy0 - 0.02, 0.095),
            "world",
        )
    p.log(step="start", dry=a.dry, max=a.max, log=str(LOG))
    stats = {"placed": 0, "miss": 0, "dropped": 0, "skip": 0, "empty": 0}
    empties = 0
    skips = 0
    nudges = 0
    fresh_try = False
    for k in range(a.max):
        p.rec = {}
        t_cyc = time.time()
        p.nudgeable = None
        try:
            res = p.cycle(k)
        except ArmStoppedError as e:
            p.log(step="arm_stopped", err=str(e)[:300])
            write_result(
                LOG.name, k, "arm_stopped", time.time() - t_cyc, dict(p.rec, why=str(e)[:150])
            )
            break
        except MotionError as e:
            p.log(step="motion_error", err=str(e)[:300])
            res = "motion_error"
            p.rec["why"] = str(e)[:150]
            try:
                if not a.dry:
                    p.box_filter.clear_box("target")
                    if p.holding:
                        p.log(
                            step="holding_after_error",
                            note="stopping with the bar in hand; not carrying it back",
                        )
                        break
                    p.pose(OBS_POSE, 0.0)
            except Exception as e2:
                p.log(step="recover_failed", err=str(e2)[:200])
                break
        stats[res] = stats.get(res, 0) + 1
        if not a.dry:
            write_result(LOG.name, k, res, time.time() - t_cyc, p.rec)
        empties = empties + 1 if res == "empty" else 0
        # 12-02: a bar at the far tape edge was mostly out of view and the picker called the
        # area empty: before stopping, look once from farther out
        skips = skips + 1 if res == "skip" else 0
        # after a cycle with no pick, look once from the other side; 12-02: after a second, from
        # farther out (two bars at the far tape edge, half out of view, ended a run as stuck)
        p.look_far = (res == "empty" and empties == 1) or (res == "skip" and skips % 3 == 2)
        p.look_alt = res == "skip" and skips % 3 == 1
        # 12-02: two bars flush side by side: neither has room for a finger. Slide one over
        # (user OK), at most MAX_NUDGES a run, then look again with the refusals forgotten.
        if res == "skip" and p.nudgeable is not None and nudges < MAX_NUDGES:
            try:
                p.nudge(p.nudgeable)
                nudges += 1
                skips = 0
                p.run_refused = []
            except MotionError as e:
                p.log(step="nudge_failed", err=str(e)[:200])
        if skips >= 3 and not fresh_try:
            # 12-01: by now the picker is told every bar was refused and gives up; one fresh
            # look with the refusals forgotten (other ends, other bars) before stopping
            p.log(step="fresh_try", note="three empty cycles: forgetting refusals once")
            p.run_refused = []
            p.failed = []
            fresh_try = True
            skips = 0
        elif skips >= 3:
            p.log(step="stuck", note="three cycles in a row found nothing pickable")
            break
        if res == "placed":
            fresh_try = False
            p.n_placed += 1
        if all(r["n"] >= CAP for r in p.rows.values()) and len(p.rows) == len(ROW_X):
            p.log(step="sort_basket_full")
            break
        if res == "full" or empties >= 2:
            break
        if a.dry:
            break
    mins = (time.time() - p.t0) / 60
    p.log(
        step="end",
        stats=stats,
        minutes=round(mins, 2),
        placed_per_min=round(stats["placed"] / max(mins, 1e-6), 2),
    )
