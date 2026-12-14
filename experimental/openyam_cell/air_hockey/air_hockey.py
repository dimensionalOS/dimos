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

"""Hit the air hockey puck: pick up the mallet by its knob and strike the puck with it.

A scripted baseline for the agent's task (``TASK.md``), through the robot API of a running
``openyam-harness``. By default it moves nothing: it finds the puck and the mallet, lays
out the strike and checks every pose with the planner (``--go`` runs it).

    python experimental/openyam_cell/air_hockey/air_hockey.py            # plan and check
    python experimental/openyam_cell/air_hockey/air_hockey.py --go       # do it

The strike runs from behind the puck, straight away from the arm's base, so the puck
leaves toward the far end of the table. The arm holds the mallet top-down by its knob,
which keeps it upright but limits the reach: everything must be within about 0.47 m of
the base at table height (the puck within about 0.40 m).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import time
from typing import Any

import numpy as np

from dimos.agents.robot_use.client import RobotProxy, RobotUseClient, find_robot_use
from dimos.porcelain.dimos import Dimos

ARM = "arm"
#: SAM 3 prompts that find them on this table (longer ones such as "air hockey puck" don't).
PUCK_TEXT = "blue disc"
MALLET_TEXT = "red object"
#: Their sizes (m): the puck's and mallet's radii, and the knob: how far below the mallet's
#: top the grasp point (the middle of the finger pads, 2 cm in from the tips) holds it.
PUCK_RADIUS = 0.032
MALLET_RADIUS = 0.047
GRIP_BELOW_TOP = 0.012
#: How far the mallet starts from the puck before the strike, and how far past the puck's
#: centre the strike carries it (m).
RUN_UP = 0.03
FOLLOW_THROUGH = 0.07
#: How high the mallet rides while striking: just off the table (m), and how high it
#: travels between places. The grasp point's height above the mallet's bottom comes from
#: where the grip actually closed (``robot.grasp``), so this is all the gap there is.
SLIDE_CLEARANCE = 0.001
CARRY_HEIGHT = 0.05
#: The top-down grasp reaches about this far from the base at table height (m).
REACH_M = 0.47
#: A move that ends farther than this from its target stops the script (mm).
MAX_MISS_MM = 15.0
SETTLE_S = 1.0


@dataclass
class Plan:
    grasp: list[float]
    above_mallet: list[float]
    strike_start: list[float]
    strike_end: list[float]
    put_back: list[float]
    direction_deg: float


def plan(puck: Any, mallet: Any, mallet_height: float | None = None) -> Plan:
    """The strike's poses from the located puck and mallet (``Thing``); only their places
    on the table are used, and the mallet's height (its knob's top above the table), measured
    or as given."""
    p = np.asarray(puck.center[:2])
    m = np.asarray(mallet.center[:2])
    top = float(mallet.top_z) if mallet_height is None else mallet_height
    grip_z = top - GRIP_BELOW_TOP
    direction = p / np.linalg.norm(p)  # straight away from the base
    start = p - direction * (PUCK_RADIUS + MALLET_RADIUS + RUN_UP)
    end = p + direction * FOLLOW_THROUGH
    slide_z = grip_z + SLIDE_CLEARANCE
    return Plan(
        grasp=[*m.tolist(), grip_z],
        above_mallet=[*m.tolist(), grip_z + CARRY_HEIGHT],
        strike_start=[*start.tolist(), slide_z],
        strike_end=[*end.tolist(), slide_z],
        put_back=[*m.tolist(), grip_z + SLIDE_CLEARANCE],
        direction_deg=math.degrees(math.atan2(direction[1], direction[0])),
    )


def located(robot: RobotProxy, text: str) -> Any:
    things = retry(robot.locate, text)
    best = things[0]
    if best.single_view:
        print(f"  {text}: seen by one camera only; its height is a guess ({best.warnings})")
    return best


def retry(call: Any, *args: Any, **kwargs: Any) -> Any:
    """A robot API call, retried while the arm's tf lags the planner ("in tf")."""
    for _ in range(4):
        try:
            return call(*args, **kwargs)
        except Exception as error:
            if "in tf" not in str(error):
                raise
            time.sleep(0.5)
    return call(*args, **kwargs)


def move(robot: RobotProxy, xyz: list[float], *, contact: bool = False, **kwargs: Any) -> Any:
    """``goto``, stopping the script on any move that ends away from its target: a halted
    connection reports moves as completed without moving."""
    result = retry(robot.goto, ARM, xyz, contact=contact, **kwargs)
    miss = result.error_mm
    if miss > MAX_MISS_MM and not contact:
        time.sleep(SETTLE_S)  # the error at the end of a move includes the arm still settling
        miss = 1000 * float(np.linalg.norm(np.subtract(robot.state().arm.tip, xyz)))
    print(f"  goto {np.round(xyz, 3).tolist()}: {result.stop}, {miss:.0f} mm off")
    if not result.ok or (not contact and miss > MAX_MISS_MM):
        raise SystemExit(f"Stopped: the arm did not get there ({result})")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--go", action="store_true", help="move the arm; default: check only")
    parser.add_argument(
        "--mallet-height",
        type=float,
        help="the knob's top above the table (m); needed when only one camera sees the mallet",
    )
    args = parser.parse_args()
    app = Dimos.connect()
    robot = RobotProxy(RobotUseClient(lambda: find_robot_use(app)))
    puck, mallet = located(robot, PUCK_TEXT), located(robot, MALLET_TEXT)
    print(f"Puck at {puck.center}, mallet at {mallet.center} (top {mallet.top_z} m)")
    poses = plan(puck, mallet, args.mallet_height)
    top = {"pitch": 90.0, "jaw": poses.direction_deg + 90.0}
    print(f"Strike toward {poses.direction_deg:.0f} deg:")
    ok = True
    for name in ("above_mallet", "grasp", "strike_start", "strike_end"):
        xyz = getattr(poses, name)
        reach = math.hypot(xyz[0], xyz[1])
        result = retry(robot.check, ARM, xyz, **top)
        status = "ok" if result.reachable else f"NOT reachable: {result.reason[:100]}"
        note = f" (beyond {REACH_M} m)" if reach > REACH_M else ""
        print(f"  {name:13s} {np.round(xyz, 3).tolist()} {reach:.2f} m out{note}: {status}")
        ok &= bool(result.reachable)
    if not ok:
        print(
            "Not everything is reachable: move the puck to within about 0.40 m of the base "
            "and the mallet to within about 0.45 m (gripper straight down)"
        )
        return
    if mallet.single_view and args.mallet_height is None:
        print("The mallet's height is a guess: measure it and pass --mallet-height before --go")
        return
    if not args.go:
        print("All reachable. Run with --go to do it.")
        return
    grasp = retry(
        robot.grasp,
        ARM,
        MALLET_TEXT,
        near=mallet.center[:2],
        z=poses.grasp[2],
        height=args.mallet_height,
        hover=poses.above_mallet[2] - poses.grasp[2],
        **top,
    )
    print(f"  grasp: {grasp}")
    if not grasp.holding:
        raise SystemExit("Missed the knob; check GRIP_BELOW_TOP against the mallet")
    # Slide with the mallet's bottom just off the table, from where the grip really closed.
    slide_z = grasp.thing.bottom_z + grasp.above_bottom_m + SLIDE_CLEARANCE
    poses.strike_start[2] = poses.strike_end[2] = slide_z
    poses.above_mallet[:2] = poses.put_back[:2] = grasp.tip[:2]
    poses.put_back[2] = slide_z
    print(f"  sliding with the grasp point at {slide_z:.3f} m")
    lift = [*poses.strike_start[:2], poses.strike_start[2] + CARRY_HEIGHT]
    move(robot, lift, **top)
    move(robot, poses.strike_start, path="line", gentle=True, **top)
    strike = move(robot, poses.strike_end, path="line", contact=True, **top)
    print(f"Strike: {strike}")
    end_up = [*poses.strike_end[:2], poses.strike_end[2] + CARRY_HEIGHT]
    move(robot, end_up, **top)
    move(robot, poses.above_mallet, **top)
    move(robot, poses.put_back, path="line", gentle=True, **top)
    robot.gripper(ARM, 1.0)
    move(robot, poses.above_mallet, path="line", **top)
    robot.home()
    print("Done; the mallet is back where it was")


if __name__ == "__main__":
    main()
