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

"""Sends a goal to the Go2 planner of the running blueprint and waits for the robot.

    dimos bundle-exec python3 go2_goto.py X Y [TIMEOUT_S]

Waits for the first costmap, because the planner refuses a goal without one. Prints
one line per poll and ends with "RESULT arrived ..." (exit 0) or "RESULT not arrived
..." (exit 1). The planner gives up on a goal when the simulation is slow, so a goal
that ended without an arrival is sent again, three times at most.
"""

import math
import sys
import time
from typing import Any

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.navigation.base import NavigationState
from dimos.porcelain.dimos import Dimos

ATTEMPTS = 3
TOLERANCE_M = 0.5
POLL_S = 3.0


def wait_for(app: Dimos, stream: str, deadline: float) -> Any:
    """The next message of a stream. A slow simulation can take longer than one peek."""
    while time.monotonic() < deadline:
        try:
            message = app.peek_stream(stream, timeout=3.0)
        except LookupError:
            message = None
        if message is not None:
            return message
    sys.exit(f"RESULT not arrived: no {stream} message before the timeout")


def main() -> int:
    x, y = float(sys.argv[1]), float(sys.argv[2])
    deadline = time.monotonic() + (float(sys.argv[3]) if len(sys.argv) > 3 else 240.0)
    app = Dimos.connect()
    planner: Any = app.ReplanningAStarPlanner  # RPCs are looked up at run time
    wait_for(app, "global_costmap", deadline)
    distance = math.inf
    for attempt in range(1, ATTEMPTS + 1):
        if time.monotonic() >= deadline:
            break
        planner.set_goal(PoseStamped(position=(x, y, 0.0), frame_id="world"))
        while time.monotonic() < deadline:
            time.sleep(POLL_S)
            position = wait_for(app, "odom", deadline).position
            distance = math.hypot(position.x - x, position.y - y)
            reached = planner.is_goal_reached()
            state = planner.get_state()
            print(
                f"attempt {attempt} at {position.x:.2f} {position.y:.2f} "
                f"distance {distance:.2f} reached={reached} state={state.value}",
                flush=True,
            )
            if reached and distance < TOLERANCE_M:
                print(f"RESULT arrived distance={distance:.2f} attempts={attempt}")
                return 0
            if state == NavigationState.IDLE:
                # The planner is idle for a moment while it replans.
                time.sleep(2.0)
                if planner.get_state() == NavigationState.IDLE and not planner.is_goal_reached():
                    print(f"goal ended: {planner.get_goal_cancel_reason()}", flush=True)
                    break
    print(f"RESULT not arrived distance={distance:.2f}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
