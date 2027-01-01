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

"""Walks the simulated G1 forward on a velocity command and measures it by odometry.

    dimos bundle-exec python3 g1_walk.py

Stands for 3 s, commands 0.3 m/s forward for 5 s through the coordinator's GR00T
whole-body task, waits 4 s for the robot to stop, then rests for 3 s. Ends with
"RESULT ok" (exit 0) or "RESULT failed ..." (exit 1).
"""

import math
import sys
import time
from typing import Any

from dimos.porcelain.dimos import Dimos

SPEED_M_S = 0.3
MIN_WALK_M = 0.5
MAX_DRIFT_M = 0.1
# The pelvis of a standing G1 is at 0.75 m.
MIN_HEIGHT_M = 0.6


def position(app: Dimos) -> tuple[float, float, float]:
    found = app.peek_stream("odom", timeout=15.0).position
    return found.x, found.y, found.z


def main() -> int:
    app = Dimos.connect()
    # A module handle has the RPCs of its module only at run time.
    coordinator: Any = app.ControlCoordinator
    failures = []

    start = position(app)
    time.sleep(3.0)
    idle = position(app)
    drift = math.dist(start[:2], idle[:2])
    print(f"idle drift_m={drift:.2f} z={idle[2]:.2f}", flush=True)
    if drift > MAX_DRIFT_M or idle[2] < MIN_HEIGHT_M:
        failures.append("does not stand still")

    # The task drops a command after 1 s without a new one.
    end = time.monotonic() + 5.0
    while time.monotonic() < end:
        command = {"vx": SPEED_M_S, "vy": 0.0, "yaw_rate": 0.0, "t_now": None}
        coordinator.task_invoke("groot_wbc", "set_velocity_command", command)
        time.sleep(0.2)
    time.sleep(4.0)
    walked = position(app)
    moved = math.dist(idle[:2], walked[:2])
    print(f"walk moved_m={moved:.2f} z={walked[2]:.2f}", flush=True)
    if moved < MIN_WALK_M or walked[2] < MIN_HEIGHT_M:
        failures.append("did not walk")

    time.sleep(3.0)
    rest = position(app)
    drift = math.dist(walked[:2], rest[:2])
    print(f"rest drift_m={drift:.2f} z={rest[2]:.2f}", flush=True)
    if drift > MAX_DRIFT_M or rest[2] < MIN_HEIGHT_M:
        failures.append("did not stop")

    if failures:
        print("RESULT failed: " + "; ".join(failures))
        return 1
    print("RESULT ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
