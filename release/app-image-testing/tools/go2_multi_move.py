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

"""Drives each Go2 of unitree-go2-multi-teleop in turn and checks that only it moves.

    dimos bundle-exec python3 go2_multi_move.py

Sends 0.5 m/s forward for 10 s to robot0, then to robot1, by the `move` RPC of each
robot's connection, and measures both robots by their own odometry. Ends with
"RESULT ok" (exit 0) or "RESULT failed ..." (exit 1).
"""

import math
import sys
import time
from typing import Any

from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.porcelain.dimos import Dimos

ROBOTS = 2
MOVE_S = 10.0
# Two simulations on the CPU run far below real time: 0.23 m in 10 s was measured.
MIN_MOVED_M = 0.10
MAX_OTHER_M = 0.05


def main() -> int:
    app = Dimos.connect()
    # A module handle has the RPCs of its module only at run time.
    robots: list[Any] = [app.get_module(f"robot{index}/go2connection") for index in range(ROBOTS)]

    def positions() -> list[tuple[float, float]]:
        found = [robot.peek_stream("odom", 15.0).position for robot in robots]
        return [(position.x, position.y) for position in found]

    failures = []
    for mover in range(ROBOTS):
        before = positions()
        forward = Twist(linear=Vector3(0.5, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.0))
        robots[mover].move(forward, MOVE_S)
        time.sleep(MOVE_S + 3.0)
        moved = [math.dist(a, b) for a, b in zip(before, positions(), strict=True)]
        print(
            f"command=robot{mover} "
            + " ".join(f"robot{index}_moved_m={value:.2f}" for index, value in enumerate(moved)),
            flush=True,
        )
        for index, value in enumerate(moved):
            if index == mover and value < MIN_MOVED_M:
                failures.append(f"robot{index} did not move on its own command")
            if index != mover and value > MAX_OTHER_M:
                failures.append(f"robot{index} moved on the command of robot{mover}")

    if failures:
        print("RESULT failed: " + "; ".join(failures))
        return 1
    print("RESULT ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
