# Copyright 2025-2026 Dimensional Inc.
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

from collections.abc import Callable, Iterator
import json
from types import SimpleNamespace
from typing import Any
from unittest.mock import MagicMock

import numpy as np
import pytest

from dimos.manipulation.grasp_verification import (
    GraspVerificationConfig,
    GripperSettle,
    grasp_failure,
    open_failure,
    stopped_on_object,
)
from dimos.manipulation.manipulation_skills import ManipulationSkills
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    MoveResult,
    PlanResult,
    PlanStatus,
)
from dimos.manipulation.pick_and_place_module import TARGET_BOX, PickAndPlaceModule
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from dimos.utils.transform_utils import pose_to_matrix

PLANNED = PlanResult(PlanStatus.SUCCEEDED)
NO_PATH = PlanResult(PlanStatus.FAILED, "unreachable")
COMPLETED = ExecutionResult(ExecutionStatus.COMPLETED)


def _linear_move(execution: ExecutionResult = COMPLETED) -> MoveResult:
    return MoveResult(PLANNED, execution, (0.0, 0.0, 0.0), False)


def _move(plan: PlanResult = PLANNED, execution: ExecutionResult | None = COMPLETED) -> MoveResult:
    """A collision-checked ``move_to_pose``: planned and run, or what stopped it."""
    return MoveResult(plan, execution if plan.succeeded else None, (0.0, 0.0, 0.0), True)


@pytest.fixture
def module() -> Iterator[PickAndPlaceModule]:
    instance = PickAndPlaceModule(planning_frame="world")
    instance._scene = MagicMock()
    instance._grasp_generator = MagicMock()
    instance._manipulation = MagicMock()
    instance._box_filter = MagicMock()
    instance._manipulation.list_planning_groups.return_value = [
        SimpleNamespace(id="arm/tool", has_gripper=True, tip_frame="tool")
    ]
    instance._manipulation.get_state.return_value = SimpleNamespace(
        groups={
            "arm/tool": SimpleNamespace(
                gripper_position=0.5,
                gripper_holding=False,
                end_effector_pose=PoseStamped(
                    frame_id="world", orientation=Quaternion.from_euler(Vector3(0, 0, 0.7))
                ),
            )
        }
    )
    instance._manipulation.move_to_pose.return_value = _move()
    instance._manipulation.move_linear.return_value = _linear_move()
    _settles_at(instance, _half_closed)
    instance._scene.get_id.side_effect = _resolved
    # The cup's points: a 4 cm cube centred on the grasp at (0.1, 0.0, 0.2).
    instance._scene.get_pointcloud.side_effect = _localized(
        "cup-1",
        PointCloud2.from_numpy(
            np.asarray([[0.08, -0.02, 0.18], [0.12, 0.02, 0.22]], dtype=np.float32),
            frame_id="world",
            timestamp=1.0,
        ),
    )
    instance._grasp_generator.propose_grasps.return_value = GraspCandidateArray(
        Header(1.0, "world"), [_candidate(0.1)]
    )
    yield instance
    instance.stop()


def _half_closed(read: Any, target: float, config: Any, **_: Any) -> GripperSettle:
    """Jaws that close on the cup halfway and open fully."""
    position = 0.5 if target == config.closed_position else target
    return GripperSettle(True, position, True, 0.1)


def _settles_at(module: PickAndPlaceModule, outcome: Callable[..., GripperSettle]) -> None:
    """``module``'s gripper commands settle as ``outcome(None, target, config)`` says, and
    ManipulationModule's default grasp verification judges them."""
    config = GraspVerificationConfig()

    def command(position: float, planning_group: Any = None, settle: bool = False) -> CommandResult:
        settled = outcome(None, position, config)
        holding = (
            settled.position is not None
            and settled.settled
            and stopped_on_object(position, settled.position, config)
        )
        problem = _problem(position, settled, config)
        if problem is None or position < config.open_position:
            _hold(module, holding)
        return CommandResult(
            CommandStatus.SUCCEEDED, settle=settled, holding=holding, problem=problem
        )

    manipulation: Any = module._manipulation
    manipulation.set_gripper_position.side_effect = command


def _hold(module: PickAndPlaceModule, holding: bool = True) -> None:
    """ManipulationModule's held record: whether the arm's gripper holds an object."""
    manipulation: Any = module._manipulation
    manipulation.get_state.return_value.groups["arm/tool"].gripper_holding = holding


def _held(module: PickAndPlaceModule) -> bool:
    manipulation: Any = module._manipulation
    return bool(manipulation.get_state.return_value.groups["arm/tool"].gripper_holding)


def _problem(target: float, settle: GripperSettle, config: GraspVerificationConfig) -> str | None:
    """What ManipulationModule says of a settled gripper command (``CommandResult.problem``)."""
    if target <= config.closed_position:
        return grasp_failure(settle, config)
    return open_failure(settle, config) if target >= config.open_position else None


def _resolved(asked: str) -> str:
    """A localize get_id that knows one object: the cup cup-1."""
    if asked not in ("cup", "cup-1"):
        raise LookupError(f"No {asked!r} among the localized objects. They are: cup cup-1.")
    return "cup-1"


def _localized(instance_id: str, cloud: PointCloud2) -> Any:
    """A localize get_pointcloud that gives this cloud for one id and no other."""

    def get_pointcloud(asked: str) -> PointCloud2:
        assert asked == instance_id
        return cloud

    return get_pointcloud


def _candidate(x: float, score: float = 1.0) -> GraspCandidate:
    return GraspCandidate(
        Pose(Vector3(x, 0.0, 0.2), Quaternion.from_euler(Vector3(-3.141592653589793, 0.0, 0.0))),
        score,
    )


def test_pick_object_uses_first_provider_candidate(
    module: PickAndPlaceModule,
) -> None:
    grasp_generator: Any = module._grasp_generator
    first, second = _candidate(0.1, 0.1), _candidate(0.2, 0.9)
    grasp_generator.propose_grasps.return_value = GraspCandidateArray(
        Header(1.0, "world"), [first, second]
    )

    result = module.pick_object("cup")

    assert result.message == "Pick complete"
    assert result.metadata["object_id"] == "cup-1"
    # Localize no longer has the cup where it was.
    scene: Any = module._scene
    scene.forget.assert_called_once_with("cup-1")
    assert module.get_grasp_candidates().candidates == [first, second]
    assert module._selected_grasp is not None
    assert module._selected_grasp.position.x == pytest.approx(0.1)
    assert result.metadata["rank"] == 0


def test_pick_object_rejects_non_planning_frame(module: PickAndPlaceModule) -> None:
    grasp_generator: Any = module._grasp_generator
    grasp_generator.propose_grasps.return_value = GraspCandidateArray(
        Header(1.0, "camera"), [_candidate(0.1)]
    )

    with pytest.raises(RuntimeError, match="frame 'camera'.*planning frame is 'world'"):
        module.pick_object("cup-1")


def test_pick_falls_through_to_the_next_reachable_candidate(
    module: PickAndPlaceModule,
) -> None:
    """A learned provider's best-scoring pose is not always kinematically reachable."""
    manipulation: Any = module._manipulation
    module._grasp_generator.propose_grasps.return_value = GraspCandidateArray(
        Header(1.0, "world"), [_candidate(0.1, score=0.9), _candidate(0.3, score=0.4)]
    )
    manipulation.move_to_pose.side_effect = [_move(NO_PATH), _move(), _move(), _move()]

    result = module.pick_object("cup-1")

    assert result.message == "Pick complete"
    assert result.metadata["rank"] == 1
    assert result.metadata["score"] == 0.4


def test_pick_stops_walking_candidates_on_a_drive_fault(module: PickAndPlaceModule) -> None:
    """An execution fault would repeat for every candidate, so it is not a demotion."""
    manipulation: Any = module._manipulation
    module._grasp_generator.propose_grasps.return_value = GraspCandidateArray(
        Header(1.0, "world"), [_candidate(0.1), _candidate(0.3)]
    )
    manipulation.move_to_pose.return_value = _move(
        execution=ExecutionResult(ExecutionStatus.FAULT, "drive fault")
    )

    result = module.pick_object("cup-1")

    assert result.message == (
        "Move to grasp candidate 0 for object cup-1 did not complete; "
        "execution returned FAULT: drive fault"
    )
    assert manipulation.move_to_pose.call_count == 1
    assert not _held(module)


def test_pick_reports_no_reachable_candidate_when_every_attempt_fails(
    module: PickAndPlaceModule,
) -> None:
    manipulation: Any = module._manipulation
    module._grasp_generator.propose_grasps.return_value = GraspCandidateArray(
        Header(1.0, "world"), [_candidate(0.1), _candidate(0.3)]
    )
    manipulation.move_to_pose.return_value = _move(NO_PATH)

    result = module.pick_object("cup-1")

    assert result.message == (
        "The planner found no path to any of the 2 grasp candidate(s) tried for object cup-1; "
        "last planner result FAILED: unreachable."
    )
    assert not _held(module)


def test_proposals_reach_the_viewer_as_they_are_generated(module: PickAndPlaceModule) -> None:
    """get_grasp_candidates only answers after the fact, which is no help live."""
    manipulation: Any = module._manipulation
    shown: list[GraspCandidateArray] = []
    manipulation.show_grasp_proposals.side_effect = lambda array: shown.append(array)

    assert module.pick_object("cup-1").message == "Pick complete"

    # The stale overlay is cleared first, then the fresh proposals go out.
    assert [[c.score for c in array.candidates] for array in shown] == [[], [1.0]]


def test_pick_object_rejects_empty_candidates(module: PickAndPlaceModule) -> None:
    module._grasp_generator.propose_grasps.return_value = GraspCandidateArray(
        Header(1.0, "world"), []
    )

    result = module.pick_object("cup-1")

    assert result.message == "Generated 0 grasp candidates for object cup-1."
    module._manipulation.set_gripper_position.assert_not_called()


def test_place_uses_local_axis_and_clears_held_state(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation
    module._selected_grasp = PoseStamped(
        frame_id="world",
        orientation=Quaternion.from_euler(Vector3(-3.141592653589793, 0.0, 0.0)),
    )
    _hold(module)

    result = module.place_at(0.4, 0.0, 0.2)

    assert result.message == "Place complete"
    preplace = manipulation.move_to_pose.call_args_list[0].args[0]
    assert preplace.position.z == pytest.approx(0.3)
    assert not _held(module)
    assert module._selected_grasp is None


def test_place_with_given_orientation_approaches_along_its_axis(
    module: PickAndPlaceModule,
) -> None:
    manipulation: Any = module._manipulation
    module._selected_grasp = PoseStamped(
        frame_id="world",
        orientation=Quaternion.from_euler(Vector3(-3.141592653589793, 0.0, 0.0)),
    )
    _hold(module)
    # The tool's z axis along world +x; given twice as long, so it must be normalized.
    sideways = Quaternion.from_euler(Vector3(0.0, 3.141592653589793 / 2, 0.0))

    result = module.place_at(
        0.4, 0.0, 0.2, orientation=[2 * sideways.x, 2 * sideways.y, 2 * sideways.z, 2 * sideways.w]
    )

    assert result.message == "Place complete"
    preplace = manipulation.move_to_pose.call_args_list[0].args[0]
    assert preplace.position.x == pytest.approx(0.3)
    assert preplace.position.z == pytest.approx(0.2)
    assert preplace.orientation.w == pytest.approx(sideways.w)
    assert preplace.orientation.y == pytest.approx(sideways.y)
    assert not _held(module)


def test_place_refuses_an_orientation_that_is_not_a_rotation(module: PickAndPlaceModule) -> None:
    module._selected_grasp = PoseStamped(frame_id="world")
    _hold(module)

    result = module.place_at(0.4, 0.0, 0.2, orientation=[0.0, 0.0, 0.0, 0.0])

    assert "is not a rotation" in result.message
    module._manipulation.move_to_pose.assert_not_called()
    assert _held(module)


def test_pick_rejects_when_already_holding(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation
    _hold(module)
    module._selected_object_id = "cup-0"
    module._selected_grasp = PoseStamped(frame_id="world")

    pick = module.pick_object("cup-1")

    assert pick.message == (
        "Still holding object cup-0; did not start a pick of object cup-1. "
        "Use place_at to put it down first."
    )
    manipulation.set_gripper_position.assert_not_called()


def test_failed_pick_clears_previous_selection(module: PickAndPlaceModule) -> None:
    module._selected_grasp = PoseStamped(frame_id="world")

    result = module.pick_object("missing")

    assert result.message == (
        "No 'missing' among the localized objects. They are: cup cup-1. Did not start the pick."
    )
    assert module._selected_grasp is None
    scene: Any = module._scene
    scene.forget.assert_not_called()


def test_pick_retains_held_state_when_retract_fails(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation
    # Approach in, then the retract out; both legs are linear servos now.
    manipulation.move_linear.side_effect = [
        _linear_move(),
        _linear_move(ExecutionResult(ExecutionStatus.FAULT, "retract failed")),
    ]

    result = module.pick_object("cup-1")

    assert result.message == (
        "Retract after grasping object cup-1 did not complete; "
        "execution returned FAULT: retract failed"
    )
    assert _held(module)


def test_final_grasp_leg_skips_collision_checking(module: PickAndPlaceModule) -> None:
    """The target is mapped geometry, so a checked plan into it always collides."""
    manipulation: Any = module._manipulation

    assert module.pick_object("cup-1").message == "Pick complete"
    assert manipulation.move_linear.call_args_list
    for call in manipulation.move_linear.call_args_list:
        assert call.kwargs["check_collision"] is False


def test_empty_grasp_reopens_before_failing(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation

    def settle(read: Any, target: float, config: Any, **_: Any) -> GripperSettle:
        position = 0.0 if target == config.closed_position else target
        return GripperSettle(True, position, True, 0.1)

    _settles_at(module, settle)

    result = module.pick_object("cup-1")

    assert result.message == (
        "Closed the gripper on object cup-1. Final gripper position 0.00. Reopened the gripper."
    )
    assert not _held(module)
    assert manipulation.set_gripper_position.call_args_list[-1].args[0] == 1.0


def test_pick_rejects_jaws_that_never_closed(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation

    def settle(read: Any, target: float, config: Any, **_: Any) -> GripperSettle:
        position = config.open_position if target == config.closed_position else target
        return GripperSettle(True, position, True, 0.1)

    _settles_at(module, settle)

    result = module.pick_object("cup-1")

    assert result.message == "Closed the gripper on object cup-1. Final gripper position 1.00."
    assert not _held(module)
    # Jaws that never closed are not reopened; the last command was the close.
    assert manipulation.set_gripper_position.call_args_list[-1].args[0] == 0.0


def test_empty_grasp_raises_when_the_recovery_open_is_rejected(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation
    opened = GripperSettle(True, 1.0, True, 0.1)
    empty = GripperSettle(True, 0.0, True, 0.1)
    manipulation.set_gripper_position.side_effect = [
        CommandResult(CommandStatus.SUCCEEDED, settle=opened),
        CommandResult(
            CommandStatus.SUCCEEDED,
            settle=empty,
            problem=grasp_failure(empty, GraspVerificationConfig()),
        ),
        CommandResult(CommandStatus.FAILED, "recovery open failed"),
    ]

    with pytest.raises(RuntimeError, match="recovery open failed"):
        module.pick_object("cup-1")


def test_pick_raises_when_gripper_command_is_rejected(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation
    manipulation.set_gripper_position.side_effect = None
    manipulation.set_gripper_position.return_value = CommandResult(
        CommandStatus.FAILED, "controller unavailable"
    )

    with pytest.raises(RuntimeError, match="controller unavailable"):
        module.pick_object("cup-1")


def test_pick_raises_when_gripper_feedback_is_unavailable(module: PickAndPlaceModule) -> None:
    def settle(read: Any, target: float, config: Any, **_: Any) -> GripperSettle:
        if target == config.closed_position:
            return GripperSettle(False, None, False, config.timeout)
        return GripperSettle(True, target, True, 0.1)

    _settles_at(module, settle)

    with pytest.raises(RuntimeError, match="No gripper position readback"):
        module.pick_object("cup-1")

    assert not _held(module)


def test_place_retains_held_state_when_release_fails(module: PickAndPlaceModule) -> None:
    module._selected_grasp = PoseStamped(frame_id="world")
    _hold(module)

    def settle(read: Any, target: float, config: Any, **_: Any) -> GripperSettle:
        return GripperSettle(True, 0.5, True, 0.1)

    _settles_at(module, settle)

    result = module.place_at(0.4, 0.0, 0.2)

    assert result.message == (
        "Commanded the gripper open to release the object. Final gripper position 0.50. "
        "The arm stayed at the place pose."
    )
    assert _held(module)
    assert module._selected_grasp is not None


def test_motion_skills_declare_movement_capability() -> None:
    skills = [
        PickAndPlaceModule.pick_object,
        PickAndPlaceModule.place_at,
        ManipulationSkills.move_to_pose,
        ManipulationSkills.move_to_joints,
        ManipulationSkills.go_home,
        ManipulationSkills.go_init,
        ManipulationSkills.set_gripper,
        ManipulationSkills.open_gripper,
        ManipulationSkills.close_gripper,
    ]

    assert all(skill.__skill_uses__ == ["movement"] for skill in skills)


def _boxes(box_filter: Any) -> list[tuple[Any, ...]]:
    """Every set_box call as (pose, size, frame_id)."""
    calls = box_filter.set_box.call_args_list
    assert all(c.args[0] == TARGET_BOX for c in calls)
    return [c.args[1:] for c in calls]


def _close_on_nothing(module: PickAndPlaceModule) -> None:
    def settle(read: Any, target: float, config: Any, **_: Any) -> GripperSettle:
        position = 0.0 if target == config.closed_position else target
        return GripperSettle(True, position, True, 0.1)

    _settles_at(module, settle)


def test_pick_leaves_the_target_out_of_the_map_then_carries_it(
    module: PickAndPlaceModule,
) -> None:
    """The target is mapped geometry; the approach goes into it and the lift takes it along."""
    box_filter: Any = module._box_filter
    grasp_generator: Any = module._grasp_generator
    # Off the cup's centre and tilted, so a box rotated the wrong way lands elsewhere.
    grasp = Pose(Vector3(0.1, 0.02, 0.21), Quaternion.from_euler(Vector3(-2.6, 0.0, 0.6)))
    grasp_generator.propose_grasps.return_value = GraspCandidateArray(
        Header(1.0, "world"), [GraspCandidate(grasp, 1.0)]
    )

    assert module.pick_object("cup-1").message == "Pick complete"

    fixed, carried = _boxes(box_filter)
    # The cup's bounds plus the 3 cm clearance each way, fixed where it stood.
    assert fixed[0].position.to_tuple() == pytest.approx((0.1, 0.0, 0.2))
    assert fixed[0].orientation.angle_to(Quaternion()) == pytest.approx(0.0)
    assert fixed[1].to_tuple() == pytest.approx((0.1, 0.1, 0.1))
    assert fixed[2] == "world"
    # Then the same box rides on the tool tip: placed from the tip at the grasp
    # pose, it lands back on the cup's centre, still level.
    assert carried[2] == "tool"
    placed = pose_to_matrix(grasp) @ pose_to_matrix(carried[0])
    np.testing.assert_allclose(placed[:3, 3], [0.1, 0.0, 0.2], atol=1e-6)
    np.testing.assert_allclose(placed[:3, :3], np.eye(3), atol=1e-6)
    assert carried[1].to_tuple() == pytest.approx((0.1, 0.1, 0.1))
    box_filter.clear_box.assert_not_called()


def test_a_failed_pick_makes_the_target_an_obstacle_again(module: PickAndPlaceModule) -> None:
    box_filter: Any = module._box_filter
    module._manipulation.move_to_pose.return_value = _move(NO_PATH)

    result = module.pick_object("cup-1")

    assert result.message.startswith("The planner found no path")
    assert len(_boxes(box_filter)) == 1
    box_filter.clear_box.assert_called_once_with(TARGET_BOX)


def test_a_pick_that_raises_makes_the_target_an_obstacle_again(
    module: PickAndPlaceModule,
) -> None:
    box_filter: Any = module._box_filter
    module._manipulation.set_gripper_position.side_effect = None
    module._manipulation.set_gripper_position.return_value = CommandResult(
        CommandStatus.FAILED, "controller unavailable"
    )

    with pytest.raises(RuntimeError, match="controller unavailable"):
        module.pick_object("cup-1")

    box_filter.clear_box.assert_called_once_with(TARGET_BOX)


def test_release_makes_the_placed_object_an_obstacle_again(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation
    box_filter: Any = module._box_filter
    module._selected_grasp = PoseStamped(frame_id="world")
    _hold(module)
    order: list[str] = []

    def servo(*args: Any, **kwargs: Any) -> MoveResult:
        order.append("servo")
        return _linear_move()

    manipulation.move_linear.side_effect = servo
    box_filter.clear_box.side_effect = lambda name: order.append("clear")

    assert module.place_at(0.4, 0.0, 0.2).message == "Place complete"

    # Down, release and take the box off the tool, then back up.
    assert order == ["servo", "clear", "servo"]


def test_a_release_whose_retract_stops_still_clears_the_box(module: PickAndPlaceModule) -> None:
    manipulation: Any = module._manipulation
    box_filter: Any = module._box_filter
    module._selected_grasp = PoseStamped(frame_id="world")
    _hold(module)
    manipulation.move_linear.side_effect = [
        _linear_move(),
        _linear_move(ExecutionResult(ExecutionStatus.FAULT, "retract failed")),
    ]

    result = module.place_at(0.4, 0.0, 0.2)

    assert result.message.startswith("Retract from (0.40, 0.00, 0.20) after releasing")
    box_filter.clear_box.assert_called_once_with(TARGET_BOX)


def test_an_empty_target_cloud_sets_no_box(module: PickAndPlaceModule) -> None:
    box_filter: Any = module._box_filter
    scene: Any = module._scene
    scene.get_pointcloud.side_effect = _localized(
        "cup-1",
        PointCloud2.from_numpy(np.zeros((0, 3), dtype=np.float32), frame_id="world", timestamp=1.0),
    )

    assert module.pick_object("cup-1").message == "Pick complete"

    box_filter.set_box.assert_not_called()


def test_an_empty_close_backs_out_before_the_target_is_an_obstacle_again(
    module: PickAndPlaceModule,
) -> None:
    manipulation: Any = module._manipulation
    box_filter: Any = module._box_filter
    _close_on_nothing(module)
    order: list[str] = []

    def servo(*args: Any, **kwargs: Any) -> MoveResult:
        order.append("servo")
        return _linear_move()

    manipulation.move_linear.side_effect = servo
    box_filter.clear_box.side_effect = lambda name: order.append("clear")

    result = module.pick_object("cup-1")

    assert result.message == (
        "Closed the gripper on object cup-1. Final gripper position 0.00. Reopened the gripper."
    )
    # Down to the grasp, back up to the pregrasp, and only then the box goes.
    assert order == ["servo", "servo", "clear"]
    dz = [c.args[2] for c in manipulation.move_linear.call_args_list]
    assert dz[0] == pytest.approx(-dz[1])


def test_an_empty_close_reports_a_back_out_that_did_not_complete(
    module: PickAndPlaceModule,
) -> None:
    manipulation: Any = module._manipulation
    box_filter: Any = module._box_filter
    _close_on_nothing(module)
    manipulation.move_linear.side_effect = [
        _linear_move(),
        _linear_move(ExecutionResult(ExecutionStatus.FAULT, "retract failed")),
    ]

    result = module.pick_object("cup-1")

    assert result.message == (
        "Closed the gripper on object cup-1. Final gripper position 0.00. Reopened the gripper. "
        "Retract to the pre-grasp pose did not complete; execution returned FAULT: retract failed"
    )
    assert not _held(module)
    box_filter.clear_box.assert_called_once_with(TARGET_BOX)


def test_pick_and_place_work_without_a_box_filter(module: PickAndPlaceModule) -> None:
    """A stack without a voxel map composes no box filter."""
    module._box_filter = None

    assert module.pick_object("cup-1").message == "Pick complete"
    assert module.place_at(0.4, 0.0, 0.2).message == "Place complete"


def _given(x: float, **extra: Any) -> dict[str, Any]:
    """A grasp handed to pick_object, as propose_grasps_for gives it: a top-down grasp at ``x``."""
    pose = _candidate(x).pose
    return {
        "position": list(pose.position.to_tuple()),
        "orientation": list(pose.orientation.to_tuple()),
        **extra,
    }


def test_a_reachable_given_grasp_is_picked_without_generating_any(
    module: PickAndPlaceModule,
) -> None:
    grasp_generator: Any = module._grasp_generator

    result = module.pick_object("cup-1", grasp=_given(0.12, rank=2, score=0.4))

    assert result.message == "Pick complete"
    assert (result.metadata["source"], result.metadata["rank"]) == ("operator", 2)
    assert result.metadata["score"] == 0.4
    assert module._selected_grasp is not None
    assert module._selected_grasp.position.to_tuple() == pytest.approx((0.12, 0.0, 0.2))
    grasp_generator.propose_grasps.assert_not_called()


def test_a_given_grasp_rotation_is_made_unit_length(module: PickAndPlaceModule) -> None:
    given = _given(0.12)
    given["orientation"] = [2.0 * q for q in given["orientation"]]

    result = module.pick_object("cup-1", grasp=given)

    assert result.message == "Pick complete"
    manipulation: Any = module._manipulation
    pregrasp = manipulation.move_to_pose.call_args_list[0].args[0]
    # The configured 10 cm above the top-down grasp at z = 0.2.
    assert pregrasp.position.to_tuple() == pytest.approx((0.12, 0.0, 0.3))


def test_the_source_names_the_generator_the_given_grasp_came_from(
    module: PickAndPlaceModule,
) -> None:
    result = module.pick_object("cup-1", grasp=_given(0.12, generator="GraspGenXModule"))

    assert result.metadata["source"] == "GraspGenXModule"


def test_a_given_grasp_with_no_path_is_reported_and_no_other_is_tried(
    module: PickAndPlaceModule,
) -> None:
    manipulation: Any = module._manipulation
    grasp_generator: Any = module._grasp_generator
    manipulation.move_to_pose.return_value = _move(NO_PATH)

    result = module.pick_object("cup-1", grasp=_given(0.5, generator="HeuristicGraspModule"))

    assert result.message.startswith("The planner found no path to any of the 1 grasp")
    assert result.metadata["no_path"] is True
    assert result.metadata["source"] == "HeuristicGraspModule"
    assert manipulation.move_to_pose.call_count == 1
    grasp_generator.propose_grasps.assert_not_called()
    assert not _held(module)


def test_a_given_grasp_that_does_not_hold_says_where_it_came_from(
    module: PickAndPlaceModule,
) -> None:
    def settle(read: Any, target: float, config: Any, **_: Any) -> GripperSettle:
        position = 0.0 if target == config.closed_position else target
        return GripperSettle(True, position, True, 0.1)

    _settles_at(module, settle)

    result = module.pick_object("cup-1", grasp=_given(0.12, generator="GraspGenXModule", rank=1))

    assert result.message.startswith("Closed the gripper on object cup-1.")
    assert (result.metadata["source"], result.metadata["rank"]) == ("GraspGenXModule", 1)


def _generator_client(name: str) -> MagicMock:
    """A running grasp generator as on_system_modules hands it over."""
    client = MagicMock(
        instance_name=name,
        remote_name=f"runs/test/modules/{name}",
        rpcs=frozenset({"propose_grasps_for"}),
    )
    client.propose_grasps_for.return_value = {"generator": name, "grasps": []}
    return client


@pytest.mark.parametrize(
    "names",
    [[], ["HeuristicGraspModule"], ["HeuristicGraspModule", "GraspGenXModule"], ["custom"]],
)
def test_grasp_generator_discovery_lists_only_running_generators(
    module: PickAndPlaceModule, names: list[str]
) -> None:
    generators = [_generator_client(name) for name in names]
    planner = MagicMock(instance_name="planner", rpcs=frozenset({"plan_to_pose"}))
    module.on_system_modules([*generators, planner])

    assert module.list_grasp_generators() == sorted(names)

    for name in module.list_grasp_generators():
        assert module.propose_grasps("cup", name) == {
            "object_id": "cup-1",
            "generator": name,
            "grasps": [],
        }


def test_propose_grasps_schema_directs_agent_to_generator_discovery(
    module: PickAndPlaceModule,
) -> None:
    schemas = {skill.func_name: json.loads(skill.args_schema) for skill in module.get_skills()}

    assert "list_grasp_generators" in schemas
    description = schemas["propose_grasps"]["description"]
    assert "First call list_grasp_generators" in description
    assert "generator: A name returned by list_grasp_generators." in description


def test_propose_grasps_asks_the_generator_the_agent_names(module: PickAndPlaceModule) -> None:
    graspgenx = _generator_client("GraspGenXModule")
    heuristic = _generator_client("HeuristicGraspModule")
    planner = MagicMock(remote_name="ManipulationModule", rpcs=frozenset({"plan_to_pose"}))
    module.on_system_modules([graspgenx, heuristic, planner])

    answer = module.propose_grasps("cup", "HeuristicGraspModule", approach=[0.0, 0.0, -1.0])

    assert answer == {"object_id": "cup-1", "generator": "HeuristicGraspModule", "grasps": []}
    heuristic.propose_grasps_for.assert_called_once_with(
        cloud=module._scene.get_pointcloud("cup-1"),
        approach=[0.0, 0.0, -1.0],
        max_angle_deg=30.0,
        limit=3,
    )
    graspgenx.propose_grasps_for.assert_not_called()
