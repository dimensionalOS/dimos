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

"""Reads the arms of the running blueprint, and moves them on request.

    dimos bundle-exec python3 arm_check.py            state only
    dimos bundle-exec python3 arm_check.py joints     plus a joint-space move of each arm
    dimos bundle-exec python3 arm_check.py cartesian  plus a straight line and a pose move

State: the Viser page, the coordinator's joint state and one "arm" line per planning
group that has an end effector. The moves turn the first joint by 0.3 rad through the
SDK, then plan, preview and execute half the way back by RPC. "cartesian" adds 5 cm up
in a straight line and 5 cm sideways to a pose.

Ends with "RESULT ok" (exit 0) or "RESULT failed ..." (exit 1).
"""

import sys

import requests

from dimos.manipulation.manipulation_spec import (
    CommandStatus,
    ExecutionStatus,
    ManipulationSpec,
)
from dimos.manipulation.sdk import Arm, MotionError
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.porcelain.dimos import Dimos

JOINT_TOLERANCE_RAD = 0.02
POSITION_TOLERANCE_M = 0.01
STEP_M = 0.05


def move(arm: Arm, cartesian: bool) -> list[str]:
    """Moves one arm and returns what went wrong."""
    failures = []
    group = arm.info.id

    target = arm.joints()
    target[0] += 0.3
    arm.move_joints(target, speed_scale=0.5)
    error = float(abs(arm.joints() - target).max())
    print(f"move_joints group={group} status=COMPLETED error_rad={error:.4f}", flush=True)
    if error > JOINT_TOLERANCE_RAD:
        failures.append(f"{group} move_joints error {error:.4f} rad")

    target[0] -= 0.15
    goal = JointState(name=list(arm.info.joint_names), position=target.tolist())
    plan = arm.rpc.plan_to_joints({group: goal})
    print(f"plan_to_joints group={group} status={plan.status.name} {plan.message}", flush=True)
    if not plan.succeeded or plan.plan is None:
        return [*failures, f"{group} plan_to_joints {plan.status.name}"]
    preview = arm.rpc.preview_plan()
    print(f"preview_plan group={group} status={preview.status.name}", flush=True)
    if preview.status is not CommandStatus.SUCCEEDED:
        failures.append(f"{group} preview_plan {preview.status.name}")
    execution = arm.rpc.execute(blocking=True, plan_id=plan.plan.plan_id)
    error = float(abs(arm.joints() - target).max())
    print(f"execute group={group} status={execution.status.name} error_rad={error:.4f}", flush=True)
    if execution.status is not ExecutionStatus.COMPLETED or error > JOINT_TOLERANCE_RAD:
        failures.append(f"{group} execute {execution.status.name} error {error:.4f} rad")

    if cartesian:
        before = arm.pose().position
        arm.move_linear(dz=STEP_M)
        after = arm.pose().position
        print(f"move_linear group={group} status=COMPLETED dz={after.z - before.z:.4f}", flush=True)
        if abs(after.z - before.z - STEP_M) > POSITION_TOLERANCE_M:
            failures.append(f"{group} move_linear dz {after.z - before.z:.4f} m")
        arm.move_pose([after.x, after.y + STEP_M, after.z])
        end = arm.pose().position
        print(f"move_pose group={group} status=COMPLETED dy={end.y - after.y:.4f}", flush=True)
        if abs(end.y - after.y - STEP_M) > POSITION_TOLERANCE_M:
            failures.append(f"{group} move_pose dy {end.y - after.y:.4f} m")
    return failures


def main() -> int:
    mode = sys.argv[1] if len(sys.argv) > 1 else "state"
    if mode not in ("state", "joints", "cartesian"):
        print("usage: arm_check.py [state|joints|cartesian]")
        return 2
    failures = []
    app = Dimos.connect()
    rpc = app.find_module_by_spec(ManipulationSpec)

    url = rpc.get_visualization_url()
    status = requests.get(url, timeout=10).status_code if url else None
    print(f"viser url={url} status={status}")
    if status != 200:
        failures.append(f"viser status {status}")

    joint_state = app.peek_stream("coordinator_joint_state", timeout=10.0)
    if joint_state is None:
        print("joint_state none")
        failures.append("no coordinator_joint_state in 10 s")
    else:
        print(f"joint_state joints={len(joint_state.name)} names={','.join(joint_state.name)}")

    arms = [Arm(rpc, info) for info in rpc.list_planning_groups() if info.tip_frame is not None]
    if not arms:
        failures.append("no planning group with an end effector")
    for arm in arms:
        position = arm.pose().position
        opening = arm.state().gripper_position
        # Adding 0.0 turns the -0.0 of a closed gripper into 0.0.
        gripper = "none" if opening is None else f"{opening + 0.0:.2f}"
        print(
            f"arm group={arm.info.id} joints={len(arm.info.joint_names)} gripper={gripper} "
            f"x={position.x:.4f} y={position.y:.4f} z={position.z:.4f}",
            flush=True,
        )
        if mode in ("joints", "cartesian"):
            try:
                failures.extend(move(arm, mode == "cartesian"))
            except MotionError as error:
                print(f"motion error: {error}")
                failures.append(f"{arm.info.id} {error.operation}")

    if failures:
        print("RESULT failed: " + "; ".join(failures))
        return 1
    print("RESULT ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
