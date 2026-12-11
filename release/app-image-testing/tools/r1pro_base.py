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

"""Plans and executes moves of the R1 Pro's planar base in the r1pro blueprint's planar-preview mode.

    dimos bundle-exec python3 r1pro_base.py

Four targets of the planning group "moving_base", as (x, y, yaw):

    fast   (3, 0, 0)    full speed: planned, previewed and executed
    drive  (6, 0, 0)    half speed: planned and executed
    turn   (6, 0, 3)    half speed: planned and executed
    back   (6, 0, -3)   planned only: the path must turn the short way, through pi

Ends with "RESULT ok", "RESULT known ..." when only the full-speed drive was aborted
(exit 0 both), or "RESULT failed ..." (exit 1).
"""

import math
import sys

from dimos.manipulation.manipulation_spec import (
    CommandStatus,
    ExecutionStatus,
    ManipulationSpec,
    PlanResult,
)
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.porcelain.dimos import Dimos

GROUP = "moving_base"
JOINTS = ["r1pro/base_x", "r1pro/base_y", "r1pro/base_yaw"]
POSITION_TOLERANCE_M = 0.05
YAW_TOLERANCE_RAD = 0.05
Pose2D = tuple[float, float, float]


def plan(
    rpc: ManipulationSpec, name: str, target: Pose2D, speed_scale: float | None = None
) -> PlanResult:
    goal = JointState(name=JOINTS, position=list(target))
    result = rpc.plan_to_joints({GROUP: goal}, speed_scale=speed_scale)
    end = result.plan.path[-1].position if result.plan else []
    end_text = " ".join(f"{value:.3f}" for value in end)
    print(f"plan {name} status={result.status.name} end={end_text}", flush=True)
    return result


def execute(rpc: ManipulationSpec, name: str, result: PlanResult, target: Pose2D) -> str:
    """Runs the plan and returns what went wrong, or an empty string."""
    assert result.plan is not None
    execution = rpc.execute(blocking=True, plan_id=result.plan.plan_id)
    joints = rpc.get_state().groups[GROUP].joints
    assert joints is not None
    x, y, yaw = joints.position
    print(
        f"execute {name} status={execution.status.name} message={execution.message!r} "
        f"base={x:.3f} {y:.3f} {yaw:.3f}",
        flush=True,
    )
    if execution.status is not ExecutionStatus.COMPLETED:
        return f"{name} {execution.status.name}: {execution.message}"
    if (
        math.hypot(x - target[0], y - target[1]) > POSITION_TOLERANCE_M
        or abs(yaw - target[2]) > YAW_TOLERANCE_RAD
    ):
        return f"{name} ended at {x:.3f} {y:.3f} {yaw:.3f}"
    return ""


def main() -> int:
    rpc = Dimos.connect().find_module_by_spec(ManipulationSpec)
    failures = []
    known = ""

    fast = plan(rpc, "fast", (3.0, 0.0, 0.0))
    if fast.plan is None:
        failures.append("fast not planned")
    else:
        preview = rpc.preview_plan()
        print(f"preview fast status={preview.status.name}", flush=True)
        if preview.status is not CommandStatus.SUCCEEDED:
            failures.append(f"preview {preview.status.name}")
        problem = execute(rpc, "fast", fast, (3.0, 0.0, 0.0))
        if problem.startswith("fast ABORTED: base is 0.5"):
            known = problem
        elif problem:
            failures.append(problem)

    for name, target in (("drive", (6.0, 0.0, 0.0)), ("turn", (6.0, 0.0, 3.0))):
        slow = plan(rpc, name, target, speed_scale=0.5)
        if slow.plan is None:
            failures.append(f"{name} not planned")
            continue
        problem = execute(rpc, name, slow, target)
        if problem:
            failures.append(problem)

    back = plan(rpc, "back", (6.0, 0.0, -3.0))
    if back.plan is None:
        failures.append("back not planned")
    else:
        # The short way from 3 rad to -3 rad ends at 2 pi - 3 rad.
        end_yaw = back.plan.path[-1].position[2]
        if abs(end_yaw - (2 * math.pi - 3.0)) > YAW_TOLERANCE_RAD:
            failures.append(f"back ends at yaw {end_yaw:.3f}, not through pi")

    if failures:
        print("RESULT failed: " + "; ".join(failures))
        return 1
    print(f"RESULT known: {known}" if known else "RESULT ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
