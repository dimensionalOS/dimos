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
import asyncio

import pytest

from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.msgs.raw.vision_msgs.BoundingBox3D import BoundingBox3D
from dimos.msgs.raw.vision_msgs.Detection3D import Detection3D
from dimos.msgs.raw.vision_msgs.ObjectHypothesis import ObjectHypothesis
from dimos.msgs.raw.vision_msgs.ObjectHypothesisWithPose import ObjectHypothesisWithPose
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.spec import NavigationInterfaceSpec
from dimos.perception.object_map.modules.object_finder import ObjectFinder


def placed(object_id, label, x, y):
    return Detection3D(
        id=str(object_id),
        results_length=1,
        results=[ObjectHypothesisWithPose(hypothesis=ObjectHypothesis(class_id=label, score=0.9))],
        bbox=BoundingBox3D(center=Pose(x, y, 0.5)),
    )


@pytest.fixture
def navigation(mocker):
    planner = mocker.create_autospec(NavigationInterfaceSpec, instance=True)
    planner.get_state.return_value = NavigationState.IDLE
    return planner


@pytest.fixture
def finder(mocker, navigation):
    module = ObjectFinder()
    module._navigation = navigation
    for name in ("start_tool", "stop_tool", "tool_update"):
        mocker.patch.object(module, name)
    yield module
    module.stop()


@pytest.fixture
def ready(finder):
    """Two chairs and a plant, with the robot at x = 1."""
    objects = [
        placed(3, "chair", 9.0, 0.0),
        placed(12, "chair", 1.0, 2.0),
        placed(7, "potted plant", 0, 0),
    ]
    seen = Detection3DArray(detections_length=len(objects), detections=objects)
    robot = PoseStamped(position=Vector3(1.0, 0.0, 0.3), frame_id="world")
    asyncio.run(finder.handle_placed_objects(seen))
    asyncio.run(finder.handle_odom(robot))
    return finder


def test_lists_matches_closest_first(ready):
    answer = ready.find_object("Chair")

    assert answer.splitlines() == [
        "Found 2, closest first:",
        "chair 12: 2.0 m away, x=1.0, y=2.0",
        "chair 3: 8.0 m away, x=9.0, y=0.0",
    ]


def test_lists_known_objects_when_there_is_no_match(ready):
    answer = ready.find_object("sofa")

    assert answer == "No sofa on the map. Known objects: chair, potted plant."


def test_walks_to_the_closest_match_and_faces_it(ready, navigation):
    ready.go_to_object("chair")

    goal = navigation.set_goal.call_args.args[0]
    assert (goal.x, goal.y) == (1.0, 2.0)
    assert goal.yaw == pytest.approx(1.5708, abs=1e-3)
    ready.stop_tool.assert_not_called()


# Labels can change, ids do not.
@pytest.mark.parametrize("name", ["chair 3", "3", "couch 3"])
def test_walks_to_the_chosen_object(ready, navigation, name):
    ready.go_to_object(name)

    goal = navigation.set_goal.call_args.args[0]
    assert (goal.x, goal.y) == (9.0, 0.0)


def test_unknown_object_moves_nothing(ready, navigation):
    ready.go_to_object("sofa")

    navigation.set_goal.assert_not_called()
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_unknown_object_keeps_the_current_walk(ready, navigation):
    ready.go_to_object("chair")

    answer = ready.go_to_object("sofa")

    assert answer.endswith("Still walking to chair 12.")
    ready.stop_tool.assert_not_called()


def test_failed_goal_ends_the_walk(ready, navigation):
    navigation.set_goal.side_effect = TimeoutError

    with pytest.raises(TimeoutError):
        ready.go_to_object("chair")

    navigation.cancel_goal.assert_called_once()
    ready.stop_tool.assert_called_once_with("go_to_object")
    assert ready._going_to is None


def test_reports_an_object_it_cannot_reach(ready):
    ready.go_to_object("chair")

    asyncio.run(ready.handle_goal_reached(Bool(data=False)))
    ready.tool_update.assert_not_called()
    asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    ready.tool_update.assert_called_once_with("go_to_object", "Could not reach chair 12.")
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_turns_to_the_object_then_reports_the_distance(ready, navigation):
    ready.go_to_object("chair")
    stopped = PoseStamped(position=Vector3(1.0, 5.0, 0.3), frame_id="world")
    asyncio.run(ready.handle_odom(stopped))

    asyncio.run(ready.handle_goal_reached(Bool(data=True)))

    turn = navigation.set_goal.call_args.args[0]
    assert (turn.x, turn.y) == (1.0, 5.0)
    assert turn.yaw == pytest.approx(-1.5708, abs=1e-3)
    ready.stop_tool.assert_not_called()

    asyncio.run(ready.handle_goal_reached(Bool(data=True)))

    ready.tool_update.assert_called_once_with("go_to_object", "Stopped 3.0 m from chair 12.")
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_stop_cancels_the_walk(ready, navigation):
    ready.go_to_object("chair")

    ready.stop_going()

    navigation.cancel_goal.assert_called_once()
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_stop_leaves_other_walks_alone(ready, navigation):
    ready.stop_going()

    navigation.cancel_goal.assert_not_called()


def test_tries_a_spot_in_front_when_the_middle_fails(ready, navigation):
    ready.go_to_object("chair")

    asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    goal = navigation.set_goal.call_args.args[0]
    assert (goal.x, goal.y) == pytest.approx((1.0, 1.2))
    assert goal.yaw == pytest.approx(1.5708, abs=1e-3)


def test_says_when_it_could_not_turn(ready):
    ready.go_to_object("chair")
    asyncio.run(ready.handle_goal_reached(Bool(data=True)))

    asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    ready.tool_update.assert_called_once_with(
        "go_to_object", "Stopped 2.0 m from chair 12. Could not turn to face it."
    )


def test_click_ends_the_walk(ready, navigation):
    ready.go_to_object("chair")

    asyncio.run(ready.handle_clicked_point(PointStamped()))
    asyncio.run(ready.handle_goal_reached(Bool(data=True)))

    navigation.set_goal.assert_called_once()
    navigation.cancel_goal.assert_not_called()
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_taking_over_cancels_the_walk(ready, navigation):
    ready.go_to_object("chair")
    asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    asyncio.run(ready.handle_stop_movement(Bool(data=True)))

    navigation.cancel_goal.assert_called_once()
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_failed_stop_can_be_tried_again(ready, navigation):
    ready.go_to_object("chair")
    navigation.cancel_goal.side_effect = [TimeoutError, True]

    with pytest.raises(TimeoutError):
        ready.stop_going()
    ready.stop_tool.assert_not_called()

    assert ready.stop_going() == "Stopped."
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_follows_an_object_that_moves_on_the_map(ready, navigation):
    ready.go_to_object("chair")
    moved = Detection3DArray(detections_length=1, detections=[placed(12, "chair", 1.0, 4.0)])
    asyncio.run(ready.handle_placed_objects(moved))

    asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    goal = navigation.set_goal.call_args.args[0]
    assert (goal.x, goal.y) == pytest.approx((1.0, 3.2))


def test_says_when_the_object_left_the_map(ready, navigation):
    ready.go_to_object("chair 12")
    asyncio.run(ready.handle_placed_objects(Detection3DArray(detections_length=0, detections=[])))

    asyncio.run(ready.handle_goal_reached(Bool(data=True)))
    asyncio.run(ready.handle_goal_reached(Bool(data=True)))

    ready.tool_update.assert_called_once_with(
        "go_to_object",
        "Stopped 2.0 m from chair 12. It is no longer on the map, so look for it again.",
    )
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_failed_retry_is_reported(ready, navigation):
    ready.go_to_object("chair")
    navigation.set_goal.side_effect = TimeoutError

    with pytest.raises(TimeoutError):
        asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    ready.tool_update.assert_called_once()
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_failed_cancel_after_a_takeover_sends_no_new_goal(ready, navigation):
    ready.go_to_object("chair")
    navigation.cancel_goal.side_effect = TimeoutError

    with pytest.raises(TimeoutError):
        asyncio.run(ready.handle_stop_movement(Bool(data=True)))
    asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    navigation.set_goal.assert_called_once()


def test_released_stop_button_changes_nothing(ready, navigation):
    ready.go_to_object("chair")

    asyncio.run(ready.handle_stop_movement(Bool(data=False)))

    navigation.cancel_goal.assert_not_called()
    ready.stop_tool.assert_not_called()


def test_new_walk_starts_with_the_middle_again(ready, navigation):
    ready.go_to_object("chair")
    asyncio.run(ready.handle_goal_reached(Bool(data=False)))
    asyncio.run(ready.handle_goal_reached(Bool(data=True)))

    ready.go_to_object("chair 3")
    asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    goal = navigation.set_goal.call_args.args[0]
    assert (goal.x, goal.y) == pytest.approx((8.2, 0.0))


def test_lists_only_the_closest_few(ready):
    chairs = [placed(number, "chair", number, 0.0) for number in range(7)]
    asyncio.run(
        ready.handle_placed_objects(Detection3DArray(detections_length=7, detections=chairs))
    )

    answer = ready.find_object("chair")

    assert len(answer.splitlines()) == 6


@pytest.mark.parametrize("reached", [True, False])
def test_result_of_an_older_goal_is_ignored(ready, navigation, reached):
    ready.go_to_object("chair")
    navigation.get_state.return_value = NavigationState.FOLLOWING_PATH

    asyncio.run(ready.handle_goal_reached(Bool(data=reached)))

    navigation.set_goal.assert_called_once()
    ready.stop_tool.assert_not_called()


def test_goal_from_another_program_ends_the_walk(ready, navigation):
    ready.go_to_object("chair")

    asyncio.run(ready.handle_goal_request(PoseStamped()))

    navigation.cancel_goal.assert_not_called()
    ready.tool_update.assert_called_once_with(
        "go_to_object", "Someone sent the robot away from chair 12."
    )


def test_no_follow_up_goals_when_the_planner_is_unreachable(ready, navigation):
    navigation.set_goal.side_effect = TimeoutError
    navigation.cancel_goal.side_effect = TimeoutError
    with pytest.raises(TimeoutError):
        ready.go_to_object("chair")

    asyncio.run(ready.handle_goal_reached(Bool(data=True)))

    navigation.set_goal.assert_called_once()
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_no_follow_up_goals_after_a_failed_stop(ready, navigation):
    ready.go_to_object("chair")
    navigation.cancel_goal.side_effect = TimeoutError
    with pytest.raises(TimeoutError):
        ready.stop_going()

    asyncio.run(ready.handle_goal_reached(Bool(data=False)))

    navigation.set_goal.assert_called_once()
    ready.stop_tool.assert_called_once_with("go_to_object")


def test_walk_ends_when_the_planner_state_is_unknown(ready, navigation):
    ready.go_to_object("chair")
    navigation.get_state.side_effect = TimeoutError

    with pytest.raises(TimeoutError):
        asyncio.run(ready.handle_goal_reached(Bool(data=True)))

    navigation.cancel_goal.assert_called_once()
    ready.stop_tool.assert_called_once_with("go_to_object")
