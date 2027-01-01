# Copyright 2026-2027 Dimensional Inc.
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

"""Drives the simulated Go2 of go2-sim-nav through the MLS planner RPCs.

    dimos bundle-exec python3 mls_goto.py goto X Y [TIMEOUT_S]
    dimos bundle-exec python3 mls_goto.py stop X Y [TIMEOUT_S]

"goto" sends the goal and waits for the planner's verdict on it. It ends with
"RESULT arrived ..." (exit 0) or "RESULT not arrived ..." (exit 1).

"stop" sends the goal, waits until the robot has walked 0.3 m, cancels the goal and
checks that the robot stands still short of it. It ends with "RESULT stopped ..."
(exit 0) or "RESULT not stopped ..." (exit 1).

The position is the base pose that the simulation publishes on ground_truth.
"""

import sys
import time
from typing import Any

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.porcelain.dimos import Dimos

ARRIVAL_TOLERANCE_M = 0.5
MOVING_M = 0.3
SHORT_OF_GOAL_M = 1.0
STANDING_M = 0.1
POLL_S = 0.5
SETTLE_S = 3.0
NO_REPORT = (-1, "no report")


def position(app: Dimos) -> Vector3:
    """Where the robot stands on the floor plane."""
    planar: Vector3 = app.peek_stream("ground_truth", timeout=10.0).position.to_2d()
    return planar


def report(app: Dimos, stamp: tuple[int, int]) -> tuple[int, str] | None:
    """The planner's latest status and text, if it is about the goal with this stamp."""
    status = app.peek_stream("nav_status", timeout=3.0)
    if status is None or (status.goal_id.stamp.sec, status.goal_id.stamp.nsec) != stamp:
        return None
    return status.status, status.text


def send(app: Dimos, goal: Vector3) -> tuple[int, int]:
    planner: Any = app.MLSPlannerNative  # RPCs are looked up at run time
    stamp = planner.go_to(PoseStamped(position=goal, frame_id="odom"))
    return stamp.sec, stamp.nsec


def goto(app: Dimos, goal: Vector3, timeout: float) -> int:
    stamp = send(app, goal)
    deadline = time.monotonic() + timeout
    code, text = NO_REPORT
    while time.monotonic() < deadline and code in (-1, GoalStatus.PENDING, GoalStatus.ACTIVE):
        time.sleep(POLL_S)
        here = position(app)
        code, text = report(app, stamp) or (code, text)
        print(f"at {here.x:.2f} {here.y:.2f} status={code} {text!r}", flush=True)
    # The planner reports the goal as reached while the robot walks its last steps.
    time.sleep(SETTLE_S)
    distance = position(app).distance(goal)
    arrived = code == GoalStatus.SUCCEEDED and distance < ARRIVAL_TOLERANCE_M
    print(
        f"RESULT {'arrived' if arrived else 'not arrived'} "
        f"distance={distance:.2f} status={code} text={text!r}"
    )
    return 0 if arrived else 1


def stop(app: Dimos, goal: Vector3, timeout: float) -> int:
    start = position(app)
    stamp = send(app, goal)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and position(app).distance(start) < MOVING_M:
        time.sleep(0.1)
    walked = position(app).distance(start)
    planner: Any = app.MLSPlannerNative  # RPCs are looked up at run time
    planner.stop_navigation()
    code, text = NO_REPORT
    while time.monotonic() < deadline and code != GoalStatus.PREEMPTED:
        time.sleep(POLL_S)
        code, text = report(app, stamp) or (code, text)
    time.sleep(SETTLE_S)
    first = position(app)
    time.sleep(SETTLE_S)
    second = position(app)
    drift = second.distance(first)
    distance = second.distance(goal)
    stopped = (
        walked >= MOVING_M
        and code == GoalStatus.PREEMPTED
        and drift < STANDING_M
        and distance > SHORT_OF_GOAL_M
    )
    print(
        f"RESULT {'stopped' if stopped else 'not stopped'} walked={walked:.2f} "
        f"drift={drift:.2f} distance={distance:.2f} status={code} text={text!r}"
    )
    return 0 if stopped else 1


def main() -> int:
    action = sys.argv[1]
    goal = Vector3(float(sys.argv[2]), float(sys.argv[3]), 0.0)
    timeout = float(sys.argv[4]) if len(sys.argv) > 4 else 120.0
    app = Dimos.connect()
    start = position(app)
    print(f"start {start.x:.2f} {start.y:.2f}", flush=True)
    return {"goto": goto, "stop": stop}[action](app, goal, timeout)


if __name__ == "__main__":
    sys.exit(main())
