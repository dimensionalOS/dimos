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

"""Whole moves on the two-arm X5 model: dry runs, the table, held objects."""

from collections.abc import Iterator
from typing import Any, cast
from unittest.mock import MagicMock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("roboplan.cartesian_planning")

from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.gripper_task.settle import SettleState
from dimos.control.tasks.trajectory_task.trajectory_task import (
    GuardStop,
    StopReason,
    TrajectoryGuards,
)
from dimos.manipulation.manipulation_module import HELD, ManipulationModule
from dimos.manipulation.manipulation_spec import CommandStatus, ObjectBox, PlanStatus
from dimos.manipulation.planning.kinematics.config import MultiStartKinematicsConfig
from dimos.manipulation.planning.spec.models import GeneratedPlan
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.arx_x5.config import X5_TRAVEL_WEIGHTS, x5_description_missing
from dimos.simulation.robodojo.rig import (
    ROBODOJO_RIG,
    robodojo_dual_x5_model_config,
    robodojo_table_obstacles,
)

_X5_MISSING = x5_description_missing()
pytestmark = pytest.mark.skipif(_X5_MISSING is not None, reason=str(_X5_MISSING))

TABLE_Z = ROBODOJO_RIG.table_z
FINGER = "x5/right_joint7"
#: The right finger's travel, closed to open (m).
TRAVEL = (-0.01, 0.044)


@pytest.fixture
def module() -> Iterator[ManipulationModule]:
    coordinator = MagicMock(spec=ControlCoordinator)
    gripper = {"position": 1.0}

    def invoke(task: str, method: str, args: dict[str, Any] | None = None) -> Any:
        if method == "set_normalized":
            gripper["position"] = max(0.3, args["values"][0]) if args else 1.0  # an object
            return True
        if method == "settled":
            return SettleState(settled=True, moved=True)
        if method == "get_normalized":
            return [gripper["position"]]
        if method == "get_travel":
            return {FINGER: TRAVEL}
        return None

    coordinator.task_invoke.side_effect = invoke
    module = ManipulationModule(
        model=robodojo_dual_x5_model_config(robot="x5"),
        kinematics=MultiStartKinematicsConfig(travel_weights=list(X5_TRAVEL_WEIGHTS)),
        static_obstacles=robodojo_table_obstacles(),
        gripper_tasks={"right_arm": "right_gripper"},
        state_max_age=float("inf"),
    )
    module._control_coordinator = coordinator
    for port in ("coordinator_joint_state", "voxel_map", "objects"):
        setattr(cast("Any", module), port, None)
    try:
        module.start()
        names = list(module.config.model.joint_names)
        module._on_joint_state(JointState(ts=1.0, name=names, position=[0.0] * len(names)))
        yield module
    finally:
        module.stop()


def _down(x: float, y: float, z: float, pitch_deg: float = 55.0) -> PoseStamped:
    """A grasp pose at (x, y, z) approaching forward (+y) and down by ``pitch_deg``."""
    approach = np.array([0.0, np.cos(np.radians(pitch_deg)), -np.sin(np.radians(pitch_deg))])
    jaw = np.array([1.0, 0.0, 0.0])
    rotation = np.column_stack([approach, jaw, np.cross(approach, jaw)])
    qx, qy, qz, qw = Rotation.from_matrix(rotation).as_quat()
    return PoseStamped(
        frame_id="world", position=Vector3(x, y, z), orientation=Quaternion(qx, qy, qz, qw)
    )


def test_a_dry_run_prices_the_move_and_the_way_home(module: ManipulationModule) -> None:
    result = module.move_to_pose(_down(0.2, 0.1, 0.9), "right_arm", execute=False)
    assert result.plan.succeeded and result.execution is None and result.plan.plan is not None
    assert result.path in ("line", "free")
    assert 0.0 < result.duration == pytest.approx(result.plan.plan.trajectory.duration)
    assert result.home_duration is not None and result.home_duration > 0.0
    # The plan waits for execute(plan_id=...).
    assert module.get_state().has_pending_plan


def test_a_dry_run_runs_by_its_plan_id(module: ManipulationModule) -> None:
    dry = module.move_to_pose(_down(0.2, 0.1, 0.9), "right_arm", execute=False)
    assert dry.plan.plan is not None
    invoke = cast("MagicMock", module._control_coordinator.task_invoke)
    invoke.assert_not_called()

    stale = module.execute_move("another-plan")
    assert stale.execution is None and not stale.plan.succeeded
    assert module.get_state().has_pending_plan

    ran = module.execute_move(dry.plan.plan.plan_id)
    # Dispatched to the trajectory task (which the fake coordinator does not have).
    assert ran.execution is not None
    assert any(call.args[1] == "execute" for call in invoke.call_args_list)
    assert (ran.plan, ran.path, ran.duration) == (dry.plan, dry.path, dry.duration)


def test_of_several_equivalent_poses_the_reachable_one_is_planned(
    module: ManipulationModule,
) -> None:
    near = _down(0.2, 0.1, 0.9)
    far = _down(2.0, 0.1, 0.9)  # out of reach

    alone = module.move_to_pose(near, "right_arm", execute=False)
    either = module.move_to_pose([far, near], "right_arm", execute=False)

    assert either.plan.succeeded and either.delta == pytest.approx(alone.delta)
    assert not module.move_to_pose(far, "right_arm", execute=False).plan.succeeded


def test_plan_to_poses_takes_a_straight_line_on_request(module: ManipulationModule) -> None:
    target = _down(0.2, 0.1, 0.9)

    line = module.move_to_pose(target, "right_arm", path="line", execute=False)
    planned = module.plan_to_poses({"right_arm": target}, path="line")

    assert line.plan.succeeded and line.path == "line"
    assert planned.succeeded and planned.plan is not None
    assert planned.plan.trajectory.duration == pytest.approx(line.duration, rel=0.05)
    assert module.plan_to_poses({"right_arm": target}, path="curvy").status is (  # type: ignore[arg-type]
        PlanStatus.INVALID_TARGET
    )


@pytest.mark.parametrize(
    ("height_mm", "reachable"),
    [(-30, False), (13, False), (20, True)],
)
def test_the_fingertips_keep_clear_of_the_table(
    module: ManipulationModule, height_mm: int, reachable: bool
) -> None:
    """Straight down, the fingertips reach 13 mm past the grasp point: a grasp 13 mm above
    the table would put them 1.5 mm or less from it."""
    pose = _down(0.2, -0.05, TABLE_Z + height_mm / 1000, pitch_deg=90.0)
    result = module.move_to_pose(pose, "right_arm", path="free", execute=False)
    assert result.plan.succeeded is reachable


def test_the_arm_links_keep_15_mm_clear_of_the_table(module: ManipulationModule) -> None:
    """Link 5 hangs within 15 mm of the table here (its frame is 30 mm above it), clear of
    the table itself: only the margin refuses it."""
    assert module._backend is not None
    names = list(module.config.model.joint_names)
    q = [0.0] * 6 + [0.556, 1.614, 0.279, -1.042, -1.489, -1.893]
    state = JointState(name=names, position=q)
    assert not module._backend.is_collision_free(state)
    module._backend.remove_obstacle("table_margin")
    assert module._backend.is_collision_free(state)


def test_a_settled_close_on_an_object_holds_it_and_guards_watch_it(
    module: ManipulationModule,
) -> None:
    grip = module.set_gripper_position(0.0, "right_arm", settle=True)
    assert grip.status is CommandStatus.SUCCEEDED
    assert grip.settle is not None and grip.settle.position == pytest.approx(0.3)
    assert grip.holding
    assert module.get_state().groups["right_arm"].gripper_holding

    plan = MagicMock(spec=GeneratedPlan)
    plan.group_ids = ("right_arm",)
    guards = module._with_drop_watch(plan, TrajectoryGuards())
    assert guards is not None
    low, high = guards.watch[FINGER]
    # Below 40% of the held width (0.12 of the travel) the object slipped out.
    assert low == pytest.approx(TRAVEL[0] + 0.12 * (TRAVEL[1] - TRAVEL[0]))
    assert high > TRAVEL[1]
    # Unguarded motion stays unguarded.
    assert module._with_drop_watch(plan, None) is None

    # A guarded run of the plan watches the finger. Another watched joint tripping is no
    # drop: the group still holds.
    module._with_drop_watch(plan, TrajectoryGuards())
    arm_stop = GuardStop(StopReason.WATCH, False, {}, ("x5/right_joint1",))
    assert module._stop_reason(arm_stop) is StopReason.WATCH
    assert module.get_state().groups["right_arm"].gripper_holding
    # The planner carries the held object on the tip.
    tip = module.get_ee_pose("right_arm")
    assert tip is not None
    box = ObjectBox((tip.position.x, tip.position.y, tip.position.z), (0.03, 0.03, 0.03))
    assert module.hold_object(box, "right_arm").startswith("holding the object")
    assert HELD in module.get_obstacles()
    # The finger closing past the floor: the object slipped out, and its box is gone.
    finger_stop = GuardStop(StopReason.WATCH, False, {}, (FINGER,))
    assert module._stop_reason(finger_stop) is StopReason.DROPPED
    assert not module.get_state().groups["right_arm"].gripper_holding
    assert HELD not in module.get_obstacles()

    # Opening lets go: nothing is held any more.
    module.set_gripper_position(0.0, "right_arm", settle=True)
    module.set_gripper_position(1.0, "right_arm", settle=True)
    assert not module.get_state().groups["right_arm"].gripper_holding
