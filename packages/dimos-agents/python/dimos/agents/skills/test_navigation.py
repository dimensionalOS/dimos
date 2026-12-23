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

from concurrent.futures import ThreadPoolExecutor
import math
from threading import Event
from typing import Any

from langchain_core.messages import HumanMessage
import pytest
from reactivex import Subject

pytest.importorskip("dimos.registry.models", reason="dimos-models is not installed")

from dimos.agents.skills import navigation
from dimos.agents.skills.navigation import NavigationSkillContainer
from dimos.core.coordination.blueprints import DisabledModuleProxy
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.packages import MissingPackageError
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3, make_vector3
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.msgs.sensor_msgs.Image import Image
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.spec import NavigationInterfaceSpec
from dimos.perception.experimental.object_tracking_spec import ObjectTrackingSpec
from dimos.perception.experimental.spatial_memory_spec import SpatialMemorySpec
from dimos.porcelain.dimos import Dimos
from dimos.types.robot_location import RobotLocation


class FakeCamera(Module):
    color_image: Out[Image]


class FakeOdom(Module):
    odom: Out[PoseStamped]


class StubSpatialMemory(Module):
    @rpc
    def tag_location(self, robot_location: RobotLocation) -> bool:
        return True

    @rpc
    def query_tagged_location(self, query: str) -> RobotLocation | None:
        return None

    @rpc
    def query_by_text(self, text: str, limit: int = 5) -> list[dict[str, Any]]:
        return []


class StubNavigation(Module):
    @rpc
    def set_goal(self, goal: PoseStamped, goal_id: str | None = None) -> bool:
        return True

    @rpc
    def replace_goal(self, goal: PoseStamped, goal_id: str, old_goal_id: str) -> GoalStatus:
        return GoalStatus(status=GoalStatus.LOST)

    @rpc
    def get_goal_status(self, goal_id: str) -> GoalStatus:
        return GoalStatus(status=GoalStatus.LOST)

    @rpc
    def get_state(self) -> NavigationState:
        return NavigationState.IDLE

    @rpc
    def is_goal_reached(self) -> bool:
        return False

    @rpc
    def get_goal_cancel_reason(self) -> str | None:
        return None

    @rpc
    def is_goal_cancelled(self) -> bool:
        return False

    @rpc
    def cancel_goal(
        self, reason: str = "cancel_goal RPC: cancellation requested", goal_id: str | None = None
    ) -> bool:
        return True


class StubObjectTracking(Module):
    @rpc
    def track(self, bbox: list[float]) -> dict[str, Any]:
        return {}

    @rpc
    def stop_track(self) -> bool:
        return True

    @rpc
    def is_tracking(self) -> bool:
        return False


_STUB_BLUEPRINTS = [
    StubSpatialMemory.blueprint(),
    StubNavigation.blueprint(),
    StubObjectTracking.blueprint(),
]


class MockedStopNavSkill(NavigationSkillContainer):
    _skill_started = True

    def _cancel_goal_and_stop(self):
        pass


class MockedExploreNavSkill(NavigationSkillContainer):
    _skill_started = True

    def _start_exploration(self, timeout):
        return "Exploration completed successfuly"

    def _cancel_goal_and_stop(self):
        pass


class MockedSemanticNavSkill(NavigationSkillContainer):
    _skill_started = True

    def _navigate_by_tagged_location(self, query):
        return None

    def _navigate_to_object(self, query):
        return None

    def _navigate_using_semantic_map(self, query):
        return f"Successfuly arrived at '{query}'"


def test_stop_movement(agent_setup) -> None:
    history = agent_setup(
        blueprints=[
            FakeCamera.blueprint(),
            FakeOdom.blueprint(),
            MockedStopNavSkill.blueprint(),
            *_STUB_BLUEPRINTS,
        ],
        messages=[HumanMessage("Stop moving. Use the stop_movement tool.")],
    )

    assert "stopped" in history[-1].content.lower()


def test_start_exploration(agent_setup) -> None:
    history = agent_setup(
        blueprints=[
            FakeCamera.blueprint(),
            FakeOdom.blueprint(),
            MockedExploreNavSkill.blueprint(),
            *_STUB_BLUEPRINTS,
        ],
        messages=[
            HumanMessage("Take a look around for 10 seconds. Use the start_exploration tool.")
        ],
    )

    assert "explor" in history[-1].content.lower()


def test_go_to_semantic_location(agent_setup) -> None:
    history = agent_setup(
        blueprints=[
            FakeCamera.blueprint(),
            FakeOdom.blueprint(),
            MockedSemanticNavSkill.blueprint(),
            *_STUB_BLUEPRINTS,
        ],
        messages=[HumanMessage("Go to the bookshelf. Use the navigate_with_text tool.")],
    )

    assert "success" in history[-1].content.lower()


@pytest.fixture
def goal_timer(mocker: Any) -> Any:
    return mocker.patch.object(navigation, "interval", return_value=Subject[int]())


@pytest.fixture
def container(mocker, goal_timer):
    """A started container on a mocked planner, spatial memory and tool-stream
    helpers, with a tagged location 'bed' 1 m from the robot."""
    module = NavigationSkillContainer()
    try:
        module._skill_started = True
        planner = mocker.patch.object(
            module, "_navigation", mocker.Mock(spec=NavigationInterfaceSpec), create=True
        )
        planner.get_goal_status.return_value = GoalStatus(status=GoalStatus.SUCCEEDED)
        planner.get_goal_status.call_with_timeout = lambda _, goal_id: planner.get_goal_status(
            goal_id
        )
        mocker.patch.object(
            module, "_spatial_memory", mocker.Mock(spec=SpatialMemorySpec), create=True
        )
        module._spatial_memory.query_tagged_location.return_value = RobotLocation(
            name="bed", position=(1.0, 2.0, 0.0), rotation=(0.0, 0.0, 0.0)
        )
        module._latest_odom = PoseStamped(position=make_vector3(0.0, 2.0, 0.0))
        for name in ("start_tool", "redirect_tool", "tool_update", "stop_tool"):
            mocker.patch.object(module, name)
        yield module
    finally:
        module.stop()


def test_navigate_with_text_keeps_the_tool_open_while_the_goal_is_under_way(container) -> None:
    message = container.navigate_with_text("bed")

    assert "A tool update reports how this goal ends" in message
    goal = container._navigation.set_goal.call_args.args[0]
    assert (goal.position.x, goal.position.y) == (1.0, 2.0)
    container.start_tool.assert_called_once_with("navigate_with_text")
    container.stop_tool.assert_not_called()


@pytest.mark.parametrize("yaw_deg", [180.0, 90.0, -90.0, 0.0])
def test_tag_location_round_trips_heading(container: Any, yaw_deg: float) -> None:
    orientation = Quaternion.from_euler(Vector3(0.1, -0.05, math.radians(yaw_deg)))
    container._latest_odom = PoseStamped(
        position=make_vector3(1.5, -0.5, 0.3), orientation=orientation, frame_id="world"
    )
    saved: dict[str, RobotLocation] = {}
    container._spatial_memory.tag_location.side_effect = (
        lambda loc: saved.setdefault(
            loc.name, RobotLocation.from_vector_metadata(loc.to_vector_metadata())
        )
        is not None
    )
    container._spatial_memory.query_tagged_location.side_effect = saved.get

    assert container.tag_location("dock") == "Tagged 'dock': (1.5,-0.5)."
    container.navigate_with_text("dock")

    goal = container._navigation.set_goal.call_args.args[0]
    assert goal.orientation.angle_to(orientation) == pytest.approx(0.0, abs=1e-6)


def test_a_failure_reports_its_reason_and_distance(container: Any) -> None:
    container._navigation.get_goal_status.return_value = GoalStatus(
        status=GoalStatus.ABORTED, text="no path"
    )
    container.navigate_with_text("bed")

    container._check_goal_outcome()

    container.tool_update.assert_called_once_with(
        "navigate_with_text",
        "Navigation to 'bed' ended (no path): robot at (0.00, 2.00), 1.00 m from it.",
    )
    container.stop_tool.assert_called_once_with("navigate_with_text")


def test_arrival_is_reported_after_shutdown(container: Any) -> None:
    def late_reply(goal_id: str) -> GoalStatus:
        container.stop()
        return GoalStatus(status=GoalStatus.SUCCEEDED)

    container._navigation.get_goal_status.side_effect = late_reply
    container.navigate_with_text("bed")
    # Odometry is at body height. The distance to the goal is measured in the plane.
    container._latest_odom = PoseStamped(position=make_vector3(1.0, 2.0, 0.3))

    container._check_goal_outcome()

    container.tool_update.assert_called_once_with(
        "navigate_with_text", "Arrived at 'bed': robot at (1.00, 2.00), 0.00 m from it."
    )
    container.stop_tool.assert_called_once_with("navigate_with_text")


@pytest.mark.parametrize(
    "status, reason",
    [
        (GoalStatus.PREEMPTED, "replaced by another goal"),
        (GoalStatus.LOST, "outcome unavailable"),
        (None, "outcome unavailable"),
    ],
)
def test_text_goal_closes_once(
    container: Any, goal_timer: Any, status: int | None, reason: str
) -> None:
    planner = container._navigation
    text = reason if status == GoalStatus.PREEMPTED else ""
    final = TimeoutError() if status is None else GoalStatus(status=status, text=text)
    planner.get_goal_status.side_effect = [GoalStatus(status=GoalStatus.ACTIVE), final]

    def accept(*args: Any, **kwargs: Any) -> bool:
        goal_timer.assert_not_called()
        return True

    planner.set_goal.side_effect = accept
    container.navigate_with_text("bed")
    goal_timer.return_value.on_next(0)
    planner.get_goal_status.assert_called_once_with(planner.set_goal.call_args.kwargs["goal_id"])
    container.stop_tool.assert_not_called()

    goal_timer.return_value.on_next(0)
    assert not goal_timer.return_value.observers
    container._check_goal_outcome()
    container.tool_update.assert_called_once()
    update = container.tool_update.call_args.args[1]
    assert reason in update and "stopped" not in update
    container.stop_tool.assert_called_once()


def test_goal_reached_does_not_wait_for_the_planner(container: Any) -> None:
    answer, closed = Event(), Event()
    limits: list[float | None] = []

    def slow_status(rpc_timeout: float | None, goal_id: str) -> GoalStatus:
        limits.append(rpc_timeout)
        assert answer.wait(5)
        return GoalStatus(status=GoalStatus.SUCCEEDED)

    container._navigation.get_goal_status.call_with_timeout = slow_status
    container.stop_tool.side_effect = lambda _: closed.set()
    container.navigate_with_text("bed")

    container._on_goal_reached(Bool(True))
    container.stop_tool.assert_not_called()
    answer.set()

    assert closed.wait(5)
    assert "Arrived at 'bed'" in container.tool_update.call_args.args[1]
    assert limits == [5.0]  # An unloaded planner never answers.


def test_one_lost_status_reply_does_not_end_the_goal(container: Any) -> None:
    get_goal_status = container._navigation.get_goal_status
    container.navigate_with_text("bed")

    def lost(rpc_timeout: float | None, goal_id: str) -> GoalStatus:
        get_goal_status.call_with_timeout = lambda *_: GoalStatus(status=GoalStatus.ACTIVE)
        container._check_goal_outcome()  # The next check gets its answer.
        raise TimeoutError

    get_goal_status.call_with_timeout = lost
    container._check_goal_outcome(5.0)

    container.stop_tool.assert_not_called()
    container._navigation.cancel_goal.assert_not_called()


def test_losing_contact_with_the_planner_cancels_the_goal(container: Any) -> None:
    planner = container._navigation
    planner.get_goal_status.side_effect = TimeoutError
    cancelled = Event()
    planner.cancel_goal.side_effect = lambda **_: cancelled.set()
    container.navigate_with_text("bed")

    container._check_goal_outcome()

    container.stop_tool.assert_called_once_with("navigate_with_text")
    assert cancelled.wait(5)
    goal_id = planner.set_goal.call_args.kwargs["goal_id"]
    assert planner.cancel_goal.call_args.kwargs["goal_id"] == goal_id


def test_disabled_planner_does_not_start_a_watch(container: Any, goal_timer: Any) -> None:
    container._navigation = DisabledModuleProxy("NavigationInterfaceSpec")
    assert container.navigate_with_text("bed") == "Navigation is unavailable."
    goal_timer.assert_not_called()
    container.stop_tool.assert_called_once_with("navigate_with_text")


def test_a_second_call_while_a_goal_is_under_way_is_refused(container) -> None:
    container.navigate_with_text("bed")

    message = container.navigate_with_text("kitchen")

    assert message == "Already navigating to 'bed'. Call stop_navigation first."
    container._navigation.set_goal.assert_called_once()
    # The open stream is re-stamped with the second call's movement hold.
    assert container.start_tool.call_count == 2
    container.stop_tool.assert_not_called()

    container._check_goal_outcome()

    assert "Arrived at 'bed'" in container.tool_update.call_args.args[1]
    container.stop_tool.assert_called_once_with("navigate_with_text")


def test_an_exception_during_the_lookup_closes_the_tool(container) -> None:
    container._spatial_memory.query_tagged_location.side_effect = RuntimeError("rpc failed")

    with pytest.raises(RuntimeError):
        container.navigate_with_text("bed")

    container.stop_tool.assert_called_once_with("navigate_with_text")
    # The next call is not refused.
    container._spatial_memory.query_tagged_location.side_effect = None
    assert "Started navigating" in container.navigate_with_text("bed")


def test_an_exception_from_set_goal_closes_the_tool(container: Any) -> None:
    planner = container._navigation
    planner.set_goal.side_effect = RuntimeError("planner down")
    answered, cancelled = Event(), Event()

    def cancel_after_answer(**kwargs: str) -> None:
        # The planner may be gone, so the call must not wait for this.
        assert answered.wait(5)
        cancelled.set()

    planner.cancel_goal.side_effect = cancel_after_answer

    with pytest.raises(RuntimeError):
        container.navigate_with_text("bed")
    answered.set()

    assert cancelled.wait(5)
    goal_id = planner.set_goal.call_args.kwargs["goal_id"]
    assert goal_id and planner.cancel_goal.call_args.kwargs["goal_id"] == goal_id
    container.stop_tool.assert_called_once_with("navigate_with_text")
    assert container._active is None
    container._check_goal_outcome()
    container.tool_update.assert_not_called()


def test_stop_navigation_during_a_lookup_leaves_the_stream_to_that_call(container) -> None:
    # stop_navigation and navigate_with_text sent in one agent turn run in parallel.
    # Here the stop lands while the lookup is under way.
    def stop_meanwhile(_query):
        container.stop_navigation()
        return RobotLocation(name="bed", position=(1.0, 2.0, 0.0), rotation=(0.0, 0.0, 0.0))

    container._spatial_memory.query_tagged_location.side_effect = stop_meanwhile

    message = container.navigate_with_text("bed")

    assert "Started navigating" in message
    container._navigation.cancel_goal.assert_called_once_with(
        reason="NavigationSkillContainer.stop_navigation: stop requested"
    )
    container._navigation.set_goal.assert_called_once()
    # The stop left the stream to the call, and the goal it sent keeps it open.
    container.stop_tool.assert_not_called()

    container._check_goal_outcome()

    container.stop_tool.assert_called_once_with("navigate_with_text")


@pytest.mark.parametrize(
    "order, replaced, winner, kitchen_says, update",
    [
        (["kitchen", "bed"], GoalStatus.PREEMPTED, "bed", "Started", "'kitchen' ended"),
        (["kitchen", "bed"], GoalStatus.SUCCEEDED, "bed", "Started", "Arrived at 'kitchen'"),
        (["bed", "kitchen"], None, "bed", "Already navigating to 'bed'", None),
        (["nowhere", "kitchen"], None, "kitchen", "Started", None),
        (["nowhere", "kitchen", "bed"], GoalStatus.PREEMPTED, "bed", "Started", "ended"),
    ],
    ids=["takes_over", "after_arrival", "gives_way", "finds_nothing", "next_newest"],
)
def test_the_newest_call_that_finds_its_target_gets_the_robot(
    container: Any,
    mocker: Any,
    order: list[str],
    replaced: int | None,
    winner: str,
    kitchen_says: str,
    update: str | None,
) -> None:
    place = container._spatial_memory.query_tagged_location.return_value
    container._spatial_memory.query_by_text.return_value = []
    planner = container._navigation
    planner.replace_goal.return_value = GoalStatus(status=replaced or GoalStatus.LOST)
    looking = {query: Event() for query in order}
    finish = {query: Event() for query in order}

    def lookup(query: str) -> RobotLocation | None:
        looking[query].set()
        assert finish[query].wait(5)
        return None if query == "nowhere" else place

    container._spatial_memory.query_tagged_location.side_effect = lookup
    log = mocker.Mock()
    log.attach_mock(container.tool_update, "update")
    log.attach_mock(container.redirect_tool, "redirect")
    calls = {}
    with ThreadPoolExecutor(max_workers=3) as pool:
        for query in ("kitchen", "bed", "nowhere"):  # From the oldest call to the newest.
            if query in order:
                calls[query] = pool.submit(container.navigate_with_text, query)
                assert looking[query].wait(5)
        for query in order:
            finish[query].set()
            calls[query].result(timeout=5)

    assert container._active[0] == winner
    assert kitchen_says in calls["kitchen"].result()
    # The kitchen's caller hears how its goal ended before updates go to the other one.
    stream = ["redirect", "update", "redirect"] if update else ["redirect"]
    assert [name for name, *_ in log.mock_calls] == stream
    if update:
        assert update in container.tool_update.call_args.args[1]
    container.stop_tool.assert_not_called()
    planner.set_goal.assert_called_once()
    assert planner.replace_goal.call_count == (replaced is not None)
    # A stop would have to wait for a second answer here.
    planner.get_goal_status.assert_not_called()


def test_no_match_releases_the_tool_at_once(container) -> None:
    container._spatial_memory.query_tagged_location.return_value = None
    container._spatial_memory.query_by_text.return_value = []

    message = container.navigate_with_text("sofa")

    assert "No matching location" in message
    container._navigation.set_goal.assert_not_called()
    container.stop_tool.assert_called_once_with("navigate_with_text")


@pytest.mark.parametrize("timeout", [False, True])
def test_stop_navigation_cancels_the_goal_and_closes_the_tool(
    container: Any, timeout: bool
) -> None:
    container.navigate_with_text("bed")

    if timeout:
        container._navigation.cancel_goal.side_effect = TimeoutError
        with pytest.raises(TimeoutError):
            container.stop_navigation()
    else:
        assert container.stop_navigation() == "Stopped"

    container._navigation.cancel_goal.assert_called_once_with(
        reason="NavigationSkillContainer.stop_navigation: stop requested"
    )
    container.stop_tool.assert_called_once_with("navigate_with_text")
    # The cancel is not also reported as an update.
    container._check_goal_outcome()
    container.tool_update.assert_not_called()


def test_a_stop_leaves_a_newer_goal_its_tool(container: Any) -> None:
    container.navigate_with_text("bed")
    # A new goal goes out while the stop still waits for the planner.
    planner = container._navigation
    planner.cancel_goal.side_effect = lambda **_: container.navigate_with_text("kitchen")

    def late_reply(goal_id: str) -> GoalStatus:
        container.stop_navigation()
        return GoalStatus(status=GoalStatus.SUCCEEDED)

    planner.get_goal_status.side_effect = late_reply
    container._check_goal_outcome()
    container.tool_update.assert_not_called()
    container.stop_tool.assert_not_called()
    planner.get_goal_status.side_effect = None
    container._check_goal_outcome()
    assert "Arrived at 'kitchen'" in container.tool_update.call_args.args[1]


def test_stop_navigation_with_nothing_under_way(container) -> None:
    assert container.stop_navigation() == "Stopped"

    container._navigation.cancel_goal.assert_called_once_with(
        reason="NavigationSkillContainer.stop_navigation: stop requested"
    )
    container.stop_tool.assert_called_once_with("navigate_with_text")


def test_object_navigation_does_not_use_tracking_retained_after_stop_timeout(
    container, mocker
) -> None:
    tracker = mocker.Mock(spec=ObjectTrackingSpec)
    tracker.track.return_value = {"status": "stop_timeout"}
    tracker.is_tracking.return_value = True
    mocker.patch.object(container, "_object_tracking", tracker)
    mocker.patch.object(container, "_get_bbox_for_current_frame", return_value=[16, 16, 48, 48])
    # A stale tracker must not make the caller start polling the old navigation.
    container._navigation.get_state.side_effect = AssertionError("Old tracking was used")

    assert container._navigate_to_object("chair") is None

    tracker.track.assert_called_once_with([16, 16, 48, 48])
    tracker.is_tracking.assert_not_called()


def test_object_tracking_timeout_reports_cancel_source(container, mocker):
    tracker = mocker.Mock(spec=ObjectTrackingSpec)
    tracker.track.return_value = {"status": "tracking_started"}
    mocker.patch.object(container, "_object_tracking", tracker)
    mocker.patch.object(container, "_get_bbox_for_current_frame", return_value=[16, 16, 48, 48])
    clock = mocker.patch.object(navigation, "time")
    clock.time.side_effect = [0.0, 31.0]

    assert container._navigate_to_object("chair") is None

    tracker.stop_track.assert_called_once_with()
    container._navigation.cancel_goal.assert_called_once_with(
        reason="NavigationSkillContainer: object tracking timed out"
    )


class Bystander(Module):
    @rpc
    def ping(self) -> str:
        return "pong"


def test_a_missing_model_does_not_stop_the_running_modules(uninstall) -> None:
    app = Dimos(viewer="none", n_workers=1)
    try:
        app.run(Bystander)
        uninstall("dimos-models", "dimos.models.vl.qwen")

        with pytest.raises(MissingPackageError) as error:
            app.run(NavigationSkillContainer)

        assert str(error.value) == (
            "NavigationSkillContainer needs dimos-models: pip install dimos-models==1.2.3"
        )
        assert app.Bystander.ping() == "pong"
    finally:
        app.stop()
