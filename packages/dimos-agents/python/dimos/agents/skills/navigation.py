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

import threading
import time
from typing import TYPE_CHECKING, Any
from uuid import uuid4

from reactivex import interval
from reactivex.disposable import Disposable, SerialDisposable
from reactivex.scheduler import NewThreadScheduler

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.skills.visual_servoing.query import get_object_bbox_from_image
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.packages import name_missing_package
from dimos.core.stream import In
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3, make_vector3
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.msgs.sensor_msgs.Image import Image
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.spec import NavigationInterfaceSpec
from dimos.perception.detection.type.detection2d.bbox import Bbox
from dimos.perception.experimental.object_tracking_spec import ObjectTrackingSpec
from dimos.perception.experimental.spatial_memory_spec import SpatialMemorySpec
from dimos.types.robot_location import RobotLocation
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.models.vl.qwen import QwenVlModel

logger = setup_logger()


def _qwen_model() -> type["QwenVlModel"]:
    # Here to prevent unwanted imports in the file.
    with name_missing_package("NavigationSkillContainer"):
        from dimos.models.vl.qwen import QwenVlModel

    return QwenVlModel


class NavigationSkillContainer(Module):
    _latest_image: Image | None = None
    _latest_odom: PoseStamped | None = None
    _skill_started: bool = False
    _similarity_threshold: float = 0.23
    # Query, target pose, caller-assigned ID and call number of the active text goal.
    _active: tuple[str, PoseStamped, str, int] | None = None
    # When the planner last said that a goal is still active.
    _last_active: float = 0.0
    # navigate_with_text calls that have opened the tool stream and not returned yet, as
    # thread and call number. A higher number is newer.
    _calls: dict[int, int]
    _last_call: int = 0
    _active_lock: threading.Lock

    _spatial_memory: SpatialMemorySpec
    _navigation: NavigationInterfaceSpec
    _object_tracking: ObjectTrackingSpec | None = None

    color_image: In[Image]
    odom: In[PoseStamped]
    goal_reached: In[Bool]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._skill_started = False
        self._calls = {}
        self._active_lock = threading.Lock()
        self._goal_watch = self.register_disposable(SerialDisposable())

        self._vl_model = _qwen_model()()

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        # A constructor that fails in a worker stops the whole coordinator.
        _qwen_model()

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color_image)))
        self.register_disposable(Disposable(self.odom.subscribe(self._on_odom)))
        self.register_disposable(Disposable(self.goal_reached.subscribe(self._on_goal_reached)))
        self._skill_started = True

    @rpc
    def stop(self) -> None:
        super().stop()

    def _on_color_image(self, image: Image) -> None:
        self._latest_image = image

    def _on_odom(self, odom: PoseStamped) -> None:
        self._latest_odom = odom

    @skill
    def tag_location(self, location_name: str) -> str:
        """Tag this location in the spatial memory with a name.

        This associates the current location with the given name in the spatial memory, allowing you to navigate back to it.

        Args:
            location_name (str): the name for the location

        Returns:
            str: the outcome
        """

        if not self._skill_started:
            raise ValueError(f"{self} has not been started.")

        if not self._latest_odom:
            return "No odometry data received yet, cannot tag location."

        position = self._latest_odom.position
        rotation = self._latest_odom.orientation.to_euler()

        location = RobotLocation(
            name=location_name,
            position=(position.x, position.y, position.z),
            rotation=(rotation.x, rotation.y, rotation.z),
        )

        if not self._spatial_memory.tag_location(location):
            return f"Error: Failed to store '{location_name}' in the spatial memory"

        logger.info(f"Tagged {location}")
        return f"Tagged '{location_name}': ({position.x},{position.y})."

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def navigate_with_text(self, query: str) -> str:
        """Navigate to a location by querying the existing semantic map using natural language.

        Looks for a tagged location with that name first, then for a matching object in
        the camera view, then for a match in the semantic map.
        Returns as soon as the robot sets off. A tool update then reports how the goal
        ended and how far from the target the robot is, which can be short of it. Calling
        this skill again after that plans a fresh route from where the robot stands. While
        the robot is on its way, call stop_navigation before sending another goal.
        CALL THIS SKILL FOR ONE SUBJECT AT A TIME. For example: "Go to the person wearing a blue shirt in the living room",
        you should call this skill twice, once for the person wearing a blue shirt and once for the living room.
        Args:
            query: Text query to search for in the semantic map
        """

        if not self._skill_started:
            raise ValueError(f"{self} has not been started.")

        # Opened before any return so the movement hold always has a stream to release
        # it. It stays open until the planner reports an outcome for this goal.
        with self._active_lock:
            self.start_tool("navigate_with_text")
            if self._active is not None:
                return f"Already navigating to '{self._active[0]}'. Call stop_navigation first."
            self._last_call += 1
            self._calls[threading.get_ident()] = self._last_call
        try:
            return self._navigate(query)
        finally:
            with self._active_lock:
                del self._calls[threading.get_ident()]
                if self._active is None and not self._calls:
                    self.stop_tool("navigate_with_text")

    def _navigate(self, query: str) -> str:
        success_msg = self._navigate_by_tagged_location(query)
        if success_msg:
            return success_msg

        logger.info(f"No tagged location found for {query}")

        success_msg = self._navigate_to_object(query)
        if success_msg:
            return success_msg

        logger.info(f"No object in view found for {query}")

        success_msg = self._navigate_using_semantic_map(query)
        if success_msg:
            return success_msg

        return f"No tagged location called '{query}'. No object in view matching '{query}'. No matching location found in semantic map for '{query}'."

    def _navigate_by_tagged_location(self, query: str) -> str | None:
        robot_location = self._spatial_memory.query_tagged_location(query)

        if not robot_location:
            return None

        logger.info("Found tagged location", location=robot_location)
        goal_pose = PoseStamped(
            position=make_vector3(*robot_location.position),
            orientation=Quaternion.from_euler(Vector3(*robot_location.rotation)),
            frame_id="map",
        )

        return self._navigate_to(query, goal_pose, f"Found a tagged location called '{query}'.")

    def _navigate_to(self, query: str, pose: PoseStamped, message: str) -> str:
        logger.info(
            f"Navigating to pose: ({pose.position.x:.2f}, {pose.position.y:.2f}, {pose.position.z:.2f})"
        )
        goal_id = uuid4().hex
        try:
            with self._active_lock:
                # Another call can find its target first. The newest of them gets the robot.
                call = self._calls[threading.get_ident()]
                other = self._active
                if other is not None and other[3] > call:
                    return f"Already navigating to '{other[0]}'. Call stop_navigation first."
                if other is not None:
                    # A single RPC, because stop_navigation has to wait for it.
                    self._report(other, self._navigation.replace_goal(pose, goal_id, other[2]))
                elif not self._navigation.set_goal(pose, goal_id=goal_id):
                    return "Navigation is unavailable."
                self.redirect_tool("navigate_with_text")
                # Start checking only once the planner knows this ID. goal_reached is
                # faster, but it isn't sent for a goal that another one replaced.
                ticks = interval(1.0, scheduler=NewThreadScheduler())
                self._goal_watch.disposable = ticks.subscribe(lambda _: self._check_goal_outcome())
                self._active = (query, pose, goal_id, call)
        except BaseException:
            self._cancel_unwatched(goal_id)
            raise

        return (
            f"{message} Started navigating to that position. A tool update reports how "
            "this goal ends. To cancel movement call the 'stop_navigation' tool."
        )

    def _clear_active(self) -> None:
        self._active = None
        self._goal_watch.disposable = Disposable()

    def _cancel_unwatched(self, goal_id: str) -> None:
        def cancel() -> None:
            try:
                self._navigation.cancel_goal(
                    reason="NavigationSkillContainer: navigation interrupted", goal_id=goal_id
                )
            except Exception:
                logger.exception("Could not cancel the interrupted navigation goal")

        # Not waited for. If the planner is gone, this takes the full RPC timeout.
        threading.Thread(target=cancel, daemon=True).start()

    def _on_goal_reached(self, _msg: Bool) -> None:
        # The frame can belong to another goal, so ask the planner. Not on this thread,
        # because shutdown waits for it. A planner that is being unloaded sends a last
        # frame and may be gone before it can answer, so don't wait long.
        threading.Thread(target=self._check_goal_outcome, args=(5.0,), daemon=True).start()

    def _check_goal_outcome(self, rpc_timeout: float | None = None) -> None:
        with self._active_lock:
            active = self._active
        if active is None:
            return
        asked = time.monotonic()
        # Don't block stop_navigation on a status RPC.
        try:
            get_status = self._navigation.get_goal_status
            report = get_status.call_with_timeout(rpc_timeout, active[2])  # type: ignore[attr-defined]
        except Exception:
            logger.warning("Could not read navigation outcome", exc_info=True)
            report = GoalStatus(status=GoalStatus.LOST)

        with self._active_lock:
            if self._active is not active:
                return
            if report.status == GoalStatus.ACTIVE:
                self._last_active = time.monotonic()
                return
            if report.status == GoalStatus.LOST:
                if self._last_active >= asked:
                    return  # Only this reply got lost. The planner has answered since.
                # The robot may still be on its way there.
                self._cancel_unwatched(active[2])
            self._clear_active()
            self._report(active, report)
            if not self._calls:
                self.stop_tool("navigate_with_text")

    def _report(self, active: tuple[str, PoseStamped, str, int], report: GoalStatus) -> None:
        query, goal, *_ = active
        odom = self._latest_odom
        if odom is None:
            where = "robot position unknown"
        else:
            # In the plane: a semantic map goal is at z=0, odometry is at body height.
            distance = goal.position.to_2d().distance(odom.position.to_2d())
            where = (
                f"robot at ({odom.position.x:.2f}, {odom.position.y:.2f}), {distance:.2f} m from it"
            )
        if report.status == GoalStatus.SUCCEEDED:
            outcome = f"Arrived at '{query}'"
        elif report.status == GoalStatus.LOST:
            outcome = f"Navigation outcome unavailable for '{query}'"
        else:
            outcome = f"Navigation to '{query}' ended ({report.text})"
        self.tool_update("navigate_with_text", f"{outcome}: {where}.")

    def _navigate_to_object(self, query: str) -> str | None:
        if self._object_tracking is None:
            return None

        try:
            bbox = self._get_bbox_for_current_frame(query)
        except Exception:
            logger.error(f"Failed to get bbox for {query}", exc_info=True)
            return None

        if bbox is None:
            return None

        logger.info(f"Found {query} at {bbox}")

        # Start tracking - BBoxNavigationModule automatically generates goals
        tracking_result = self._object_tracking.track(bbox)  # type: ignore[arg-type]
        if tracking_result.get("status") != "tracking_started":
            logger.warning("Could not start object tracking", result=tracking_result)
            return None

        start_time = time.time()
        timeout = 30.0
        goal_set = False

        while time.time() - start_time < timeout:
            # Check if navigator finished
            if self._navigation.get_state() == NavigationState.IDLE and goal_set:
                logger.info("Waiting for goal result")
                time.sleep(1.0)
                if not self._navigation.is_goal_reached():
                    logger.info(f"Goal cancelled, tracking '{query}' failed")
                    self._object_tracking.stop_track()
                    return None
                else:
                    logger.info(f"Reached '{query}'")
                    self._object_tracking.stop_track()
                    return f"Successfully arrived at '{query}'"

            # If goal set and tracking lost, just continue (tracker will resume or timeout)
            if goal_set and not self._object_tracking.is_tracking():
                continue

            # BBoxNavigationModule automatically sends goals when tracker publishes
            # Just check if we have any detections to mark goal_set
            if self._object_tracking.is_tracking():
                goal_set = True

            time.sleep(0.25)

        logger.warning(f"Navigation to '{query}' timed out after {timeout}s")
        self._object_tracking.stop_track()
        # The tracker's last goal stays with the planner and nothing records it in
        # _active, so cancel it before this call can return and release the hold.
        self._navigation.cancel_goal(reason="NavigationSkillContainer: object tracking timed out")
        return None

    def _get_bbox_for_current_frame(self, query: str) -> Bbox | None:
        if self._latest_image is None:
            return None

        return get_object_bbox_from_image(self._vl_model, self._latest_image, query)

    def _navigate_using_semantic_map(self, query: str) -> str:
        results = self._spatial_memory.query_by_text(query)

        if not results:
            return f"No matching location found in semantic map for '{query}'"

        best_match = results[0]

        goal_pose = self._get_goal_pose_from_result(best_match)

        logger.info("Goal pose for semantic nav", pose=goal_pose)
        if not goal_pose:
            return f"Found a result for '{query}' but it didn't have a valid position."

        message = f"Found a location in the semantic map matching '{query}'."
        return self._navigate_to(query, goal_pose, message)

    @skill
    def stop_navigation(self) -> str:
        """Immediately stop moving."""

        if not self._skill_started:
            raise ValueError(f"{self} has not been started.")

        # Cleared first so the cancel is not also reported as an update.
        with self._active_lock:
            self._clear_active()
        try:
            self._cancel_goal_and_stop()
        finally:
            # A pending call or a newer goal still owns the stream.
            with self._active_lock:
                if not self._calls and self._active is None:
                    self.stop_tool("navigate_with_text")

        return "Stopped"

    def _cancel_goal_and_stop(self) -> None:
        self._navigation.cancel_goal(
            reason="NavigationSkillContainer.stop_navigation: stop requested"
        )

    def _get_goal_pose_from_result(self, result: dict[str, Any]) -> PoseStamped | None:
        similarity = 1.0 - (result.get("distance") or 1)
        if similarity < self._similarity_threshold:
            logger.warning(
                f"Match found but similarity score ({similarity:.4f}) is below threshold ({self._similarity_threshold})"
            )
            return None

        metadata = result.get("metadata")
        if not metadata:
            return None
        first = metadata[0]
        pos_x = first.get("pos_x", 0)
        pos_y = first.get("pos_y", 0)
        theta = first.get("rot_z", 0)

        return PoseStamped(
            position=make_vector3(pos_x, pos_y, 0),
            orientation=Quaternion.from_euler(make_vector3(0, 0, theta)),
            frame_id="map",
        )
