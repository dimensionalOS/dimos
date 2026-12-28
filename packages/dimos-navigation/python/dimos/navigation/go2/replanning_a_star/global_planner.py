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

import math
from threading import Event, RLock, Thread, current_thread
import time
from typing import NamedTuple

import numpy as np
from reactivex import Observable, Subject
from reactivex.disposable import CompositeDisposable
from scipy import ndimage

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.resource import Resource
from dimos.mapping.occupancy.path_resampling import smooth_resample_path
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import CostValues, OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.goal_validator import find_safe_goal
from dimos.navigation.go2.replanning_a_star.local_planner import LocalPlanner, StopMessage
from dimos.navigation.go2.replanning_a_star.min_cost_astar import min_cost_astar
from dimos.navigation.go2.replanning_a_star.navigation_map import NavigationMap
from dimos.navigation.go2.replanning_a_star.position_tracker import PositionTracker
from dimos.navigation.go2.replanning_a_star.replan_limiter import ReplanLimiter
from dimos.utils.logging_config import setup_logger
from dimos.utils.trigonometry import angle_diff

logger = setup_logger()

# Unseen floor can be a drop, and the robot takes a moment to stop.
_UNSEEN_FLOOR_CLEARANCE = 0.4  # Meters.
_NEARBY = 2.0  # Meters.
_BLIND_SPOTS = (0.6, 1.0, math.inf)  # Meters around the robot.


class _GoalStatus(NamedTuple):
    """Replace the fields together so readers never wait for a velocity send."""

    reached: bool = False
    cancelled: bool = False
    reason: str | None = None
    stopping: bool = False


class GlobalPlanner(Resource):
    path: Subject[Path]
    goal_reached: Subject[Bool]

    _current_odom: PoseStamped | None = None
    _current_goal: PoseStamped | None = None
    _plan_id: int = 0
    _goal_status = _GoalStatus()
    _thread: Thread | None = None

    _navigation_map: NavigationMap
    _navigation_map_near: NavigationMap
    _local_planner: LocalPlanner
    _position_tracker: PositionTracker
    _replan_limiter: ReplanLimiter
    _disposables: CompositeDisposable
    _stop_planner: Event
    _replan_event: Event
    _replan_reason: tuple[int, StopMessage] | None
    _lock: RLock
    _safe_goal_clearance: float

    _safe_goal_tolerance: float = 4.0
    _goal_tolerance: float = 0.2
    _rotation_tolerance: float = math.radians(15)
    # A half-turn at the controller's minimum 0.2 rad/s takes about 16 seconds.
    _rotation_timeout: float = 30.0
    _replan_goal_tolerance: float = 0.5
    _stuck_time_window: float = 8.0
    _stuck_threshold: float = 0.4
    _max_path_deviation: float = 0.9
    _replanning_enabled: bool = True

    def __init__(
        self,
        *,
        robot_width: float,
        robot_rotation_diameter: float,
        nerf_speed: float = 1.0,
        simulation: bool = False,
    ) -> None:
        self.path = Subject()
        self.goal_reached = Subject()

        self._robot_rotation_diameter = robot_rotation_diameter
        self._navigation_map = NavigationMap(robot_width, "voronoi")
        self._navigation_map_near = NavigationMap(robot_width, "gradient")
        # Serialize motion with cancellation, including cancellation from a subscriber.
        self._lock = RLock()
        self._local_planner = LocalPlanner(
            self._navigation_map,
            self._goal_tolerance,
            goal_lock=self._lock,
            robot_width=robot_width,
            nerf_speed=nerf_speed,
            simulation=simulation,
        )

        stuck_threshold = self._stuck_threshold
        if simulation:
            stuck_threshold = 1.0

        self._position_tracker = PositionTracker(self._stuck_time_window, stuck_threshold)
        self._replan_limiter = ReplanLimiter()
        self._disposables = CompositeDisposable()
        self._stop_planner = Event()
        self._replan_event = Event()
        self._replan_reason = None
        self._reset_safe_goal_clearance()

    def start(self) -> None:
        self._local_planner.start()
        self._disposables.add(
            self._local_planner.stopped_navigating.subscribe(self._on_stopped_navigating)
        )
        self._stop_planner.clear()
        self._thread = Thread(target=self._thread_entrypoint, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self.cancel_goal(reason="GlobalPlanner.stop: planner shutting down")
        self._local_planner.stop()
        self._disposables.dispose()
        self._stop_planner.set()
        self._replan_event.set()

        if self._thread is not None and self._thread is not current_thread():
            self._thread.join(DEFAULT_THREAD_JOIN_TIMEOUT)
            if self._thread.is_alive():
                logger.error("GlobalPlanner thread did not stop in time.")
            self._thread = None

    def handle_odom(self, msg: PoseStamped) -> None:
        # A velocity send may be holding the lock when this sample arrives.
        received_at = time.monotonic()
        with self._lock:
            if self._local_planner.handle_odom(msg, received_at):
                self._current_odom = msg
                self._position_tracker.add_position(msg)

    def handle_global_costmap(self, msg: OccupancyGrid) -> None:
        self._navigation_map.update(msg)
        self._navigation_map_near.update(msg)

    def handle_goal_request(self, goal: PoseStamped) -> None:
        # dimos.navigation.spec.cancel_goal encodes cancellation as a NaN position.
        if all(math.isnan(value) for value in (goal.x, goal.y, goal.z)):
            self.cancel_goal()
            return
        logger.info("Got new goal", goal=str(goal))
        with self._lock:
            self._current_goal = goal
            self._goal_status = _GoalStatus()
            self._replan_limiter.reset()
            current_odom = self._current_odom
            plan_id = self._begin_plan()
        self._plan_path(plan_id, goal, current_odom)

    def set_safe_goal_clearance(self, clearance: float) -> None:
        with self._lock:
            self._safe_goal_clearance = clearance

    def reset_safe_goal_clearance(self) -> None:
        self._reset_safe_goal_clearance()

    def cancel_goal(
        self,
        *,
        but_will_try_again: bool = False,
        arrived: bool = False,
        reason: str = "GlobalPlanner.cancel_goal: cancellation requested",
        failed: bool = False,
    ) -> None:
        """Stop motion, retaining whether the goal failed or was externally cancelled."""
        with self._lock:
            # Claim the terminal outcome once, even while the local controller
            # is still stopping. Later stop requests must preserve its reason.
            if self._current_goal is None:
                if self._local_planner.get_state() != NavigationState.IDLE:
                    self._local_planner.stop_planning()
                return

            if not but_will_try_again or self._local_planner.get_state() != NavigationState.IDLE:
                logger.info(
                    "Cancelling goal.",
                    but_will_try_again=but_will_try_again,
                    arrived=arrived,
                    reason=reason,
                    failed=failed,
                )

            self._position_tracker.reset_data()

            plan_id = self._plan_id
            if not but_will_try_again:
                self._goal_status = _GoalStatus(stopping=True)
                self._current_goal = None
                self._replan_limiter.reset()

            self._local_planner.stop_planning()
            # A velocity subscriber can submit a new goal during the stop.
            if plan_id != self._plan_id:
                return
            if not but_will_try_again:
                self._goal_status = _GoalStatus(
                    reached=arrived,
                    cancelled=not arrived and not failed,
                    reason=None if arrived else reason,
                )
            self.path.on_next(Path())

            if not but_will_try_again:
                self.goal_reached.on_next(Bool(arrived))

    def set_replanning_enabled(self, enabled: bool) -> None:
        with self._lock:
            self._replanning_enabled = enabled

    def get_state(self) -> NavigationState:
        # Stopping the old path and calculating a replacement are both part
        # of the active goal, even when the local controller is momentarily idle.
        if self._current_goal is not None or self._goal_status.stopping:
            return NavigationState.FOLLOWING_PATH
        return self._local_planner.get_state()

    def is_goal_reached(self) -> bool:
        return self._goal_status.reached

    def is_goal_cancelled(self) -> bool:
        return self._goal_status.cancelled

    def get_goal_cancel_reason(self) -> str | None:
        return self._goal_status.reason

    def is_current_command(self, command: Twist) -> bool:
        return self._local_planner.is_current_command(command)

    @property
    def cmd_vel(self) -> Observable[Twist]:
        return self._local_planner.cmd_vel

    @property
    def navigation_costmap(self) -> Subject[OccupancyGrid]:
        return self._local_planner.navigation_costmap

    def _thread_entrypoint(self) -> None:
        """Monitor if the robot is stuck, veers off track, or stopped navigating."""

        last_id = -1
        last_stuck_check = time.perf_counter()

        while not self._stop_planner.is_set():
            # Wait for either timeout or replan signal from local planner.
            replanning_wanted = self._replan_event.wait(timeout=0.1)

            if self._stop_planner.is_set():
                break

            # Handle stop message from local planner (priority)
            if replanning_wanted:
                self._replan_event.clear()
                with self._lock:
                    reason = self._replan_reason
                    self._replan_reason = None

                if reason is not None:
                    self._handle_stop_message(*reason)
                    last_stuck_check = time.perf_counter()
                    continue

            with self._lock:
                # The controller may be blocked delivering its previous command.
                if self._local_planner.monitor_odometry():
                    self.cancel_goal(reason="GlobalPlanner: odometry stopped arriving", failed=True)
                    continue
                current_goal = self._current_goal
                current_odom = self._current_odom

            if not current_goal or not current_odom:
                continue

            if (
                _planar_distance(current_goal.position, current_odom.position)
                < self._goal_tolerance
                and abs(
                    angle_diff(current_goal.orientation.euler[2], current_odom.orientation.euler[2])
                )
                < self._rotation_tolerance
            ):
                with self._lock:
                    if (
                        self._current_goal is current_goal
                        and self._local_planner.get_unique_state()[0] != "odometry_lost"
                    ):
                        logger.info("Close enough to goal. Accepting as arrived.")
                        self.cancel_goal(arrived=True, reason="GlobalPlanner: goal reached")
                continue

            # Check if robot has veered too far off the path
            deviation = self._local_planner.get_distance_to_path()
            if deviation is not None and deviation > self._max_path_deviation:
                logger.info(
                    "Robot veered off track. Replanning.",
                    deviation=round(deviation, 2),
                    threshold=self._max_path_deviation,
                )
                self._replan_path("Robot veered off track")
                last_stuck_check = time.perf_counter()
                continue

            state, new_id = self._local_planner.get_unique_state()

            if new_id != last_id:
                last_id = new_id
                last_stuck_check = time.perf_counter()
                continue

            elapsed = time.perf_counter() - last_stuck_check
            if state in ("initial_rotation", "final_rotation") and elapsed > self._rotation_timeout:
                with self._lock:
                    if (
                        self._current_goal is current_goal
                        and self._local_planner.get_unique_state() == (state, new_id)
                    ):
                        phase = state.replace("_", " ")
                        self.cancel_goal(reason=f"GlobalPlanner: {phase} timed out", failed=True)
                continue

            if (
                # Rotation intentionally makes no progress in x/y.
                state == "path_following"
                and elapsed > self._stuck_time_window
                and self._position_tracker.is_stuck()
            ):
                logger.info("Robot is stuck. Replanning.")
                self._replan_path("Robot is stuck")
                last_stuck_check = time.perf_counter()

    def _on_stopped_navigating(self, stop: tuple[int, StopMessage]) -> None:
        with self._lock:
            # A late notification must not replace the current plan's pending stop.
            if stop[0] != self._plan_id:
                return
            self._replan_reason = stop
        # Signal the monitoring thread to do the replanning. This is so we don't have two
        # threads which could be replanning at the same time.
        self._replan_event.set()

    def _handle_stop_message(self, plan_id: int, stop_message: StopMessage) -> None:
        # A new goal can arrive while the stop waits for the monitoring thread.
        if stop_message == "obstacle_found":
            self._replan_path("Obstacle found", stopped_plan=plan_id)
        elif stop_message == "error":
            self._replan_path("Local planner error", stopped_plan=plan_id)
        else:
            with self._lock:
                if plan_id != self._plan_id:
                    return
                if stop_message == "arrived":
                    self.cancel_goal(arrived=True, reason="GlobalPlanner: goal reached")
                elif stop_message == "odometry_lost":
                    # A new path would start from the same old pose.
                    self.cancel_goal(reason="GlobalPlanner: odometry stopped arriving", failed=True)

    def _replan_path(
        self, reason: str = "Replanning requested", *, stopped_plan: int | None = None
    ) -> None:
        with self._lock:
            # A monitor tick can overlap the controller's stop and its notification.
            if self._local_planner.get_unique_state()[0] == "odometry_lost":
                return
            if stopped_plan is not None and stopped_plan != self._plan_id:
                return
            current_odom = self._current_odom
            current_goal = self._current_goal
            if current_goal is None or current_odom is None:
                return

            logger.info("Replanning.", attempt=self._replan_limiter.get_attempt())
            if (
                _planar_distance(current_goal.position, current_odom.position)
                < self._replan_goal_tolerance
                and abs(
                    angle_diff(current_goal.orientation.euler[2], current_odom.orientation.euler[2])
                )
                < self._rotation_tolerance
            ):
                self.cancel_goal(arrived=True, reason="GlobalPlanner: goal reached")
                return

            if not self._replanning_enabled:
                self.cancel_goal(reason=f"{reason}: replanning is disabled", failed=True)
                return

            if not self._replan_limiter.can_retry(current_odom.position):
                self.cancel_goal(reason=f"{reason}: replan attempts exhausted", failed=True)
                return

            self._replan_limiter.will_retry()
            plan_id = self._begin_plan()

        self._plan_path(plan_id, current_goal, current_odom)

    def _begin_plan(self) -> int:
        """Supersede earlier calculations while the caller holds the goal lock."""
        self._plan_id += 1
        plan_id = self._plan_id
        self.cancel_goal(but_will_try_again=True, reason="GlobalPlanner: planning a new path")
        return plan_id

    def _plan_path(self, plan_id: int, goal: PoseStamped, current_odom: PoseStamped | None) -> None:
        # Route calculation can be slow. Stops and newer plans can supersede it.
        try:
            result = self._calculate_path(goal, current_odom)
        except Exception:
            logger.exception("Route calculation failed")
            result = "GlobalPlanner: route calculation failed"
        with self._lock:
            if self._current_goal is None or self._plan_id != plan_id:
                return
            if isinstance(result, str):
                self.cancel_goal(reason=result, failed=True)
                return
            self._local_planner.start_planning(result, plan_id)
            self.path.on_next(result)

    def _calculate_path(
        self, current_goal: PoseStamped, current_odom: PoseStamped | None
    ) -> Path | str:
        if current_odom is None:
            logger.warning("Cannot handle goal request: missing odometry.")
            return "GlobalPlanner: missing odometry"

        # The first map update fills these separately; both must be available
        # before goal validation and near/far path planning can use them.
        if not (self._navigation_map.has_costmap and self._navigation_map_near.has_costmap):
            reason = (
                "Missing global costmap: check that lidar data is arriving and mapping is running"
            )
            logger.warning("Cannot handle goal request.", reason=reason)
            return reason

        safe_goal = self._find_safe_goal(current_goal.position)

        if not safe_goal:
            logger.warning(
                "No safe goal found.", x=round(current_goal.x, 3), y=round(current_goal.y, 3)
            )
            return "GlobalPlanner: no safe goal found"

        path = self._find_wide_path(safe_goal, current_odom.position)

        if not path:
            logger.warning(
                "No path found to the goal.", x=round(safe_goal.x, 3), y=round(safe_goal.y, 3)
            )
            return "GlobalPlanner: no path found to the goal"

        return smooth_resample_path(path, current_goal, 0.1)

    def _find_wide_path(self, goal: Vector3, robot_pos: Vector3) -> Path | None:
        #        sizes_to_try: list[float] = [2.2, 1.7, 1.3, 1]
        sizes_to_try: list[float] = [1.1]

        for size in sizes_to_try:
            distance = _planar_distance(robot_pos, goal)
            navigation_map = self._navigation_map if distance > 1.5 else self._navigation_map_near
            costmap = navigation_map.make_gradient_costmap(size)
            self._clear_robot_footprint(costmap, navigation_map.binary_costmap, robot_pos)
            path = min_cost_astar(costmap, goal, robot_pos)
            if path and path.poses:
                logger.info(f"Found path {size}x robot width.")
                return self._keep_off_unseen_floor(
                    path, costmap, navigation_map.binary_costmap, goal, robot_pos
                )

        return None

    def _keep_off_unseen_floor(
        self,
        usual: Path,
        costmap: OccupancyGrid,
        binary: OccupancyGrid,
        goal: Vector3,
        robot_pos: Vector3,
    ) -> Path:
        """Find another way if the usual one goes near unseen floor, because it can be a drop.

        The cost only falls with the distance to obstacles. So the usual way past a
        cabinet can be right along an open edge.
        """
        # Ignore small gaps between the lidar's points.
        unseen = ndimage.binary_opening(
            costmap.grid == CostValues.UNKNOWN, structure=np.ones((3, 3))
        )
        if not unseen.any():
            return usual
        to_unseen = ndimage.distance_transform_edt(~unseen) * costmap.resolution
        on_it = np.zeros_like(unseen)
        for pose in usual.poses:
            cell = costmap.world_to_grid(pose.position)
            on_it[round(cell.y), round(cell.x)] = True
        if to_unseen[on_it].min() >= _UNSEEN_FLOOR_CLEARANCE:
            return usual
        far = ndimage.distance_transform_edt(~on_it) * costmap.resolution > _NEARBY
        # Smoothing cuts corners, so first look for a way with one more cell to every obstacle.
        tight = ndimage.binary_dilation(
            costmap.grid >= CostValues.OCCUPIED, structure=np.ones((3, 3))
        )
        robot = costmap.world_to_grid(robot_pos)
        rows, columns = np.ogrid[: costmap.height, : costmap.width]
        from_robot = np.hypot(rows - robot.y, columns - robot.x) * costmap.resolution

        # First look near the usual way, or else it could be a detour through the whole
        # building. Then rather take that detour than go closer. The robot can start on unseen
        # floor, in the lidar's blind spot. Only cross any farther away if there's no other way.
        for clearance, blocked in (
            (_UNSEEN_FLOOR_CLEARANCE, far | tight),
            (_UNSEEN_FLOOR_CLEARANCE, far),
            (_UNSEEN_FLOOR_CLEARANCE, False),
            (costmap.resolution, False),
            *((0.0, unseen & (from_robot > radius)) for radius in _BLIND_SPOTS),
        ):
            grid = costmap.grid.copy()
            if clearance < _UNSEEN_FLOOR_CLEARANCE:
                # Almost any detour is better than a way across, or right along the edge.
                seen = (grid >= CostValues.FREE) & (grid < CostValues.OCCUPIED - 1)
                close = seen & (to_unseen < _UNSEEN_FLOOR_CLEARANCE)
                grid[seen] = grid[seen] // 20 + 1  # Not 0, or a detour would be free.
                grid[close] = 10 + 50 * (1 - to_unseen[close] / _UNSEEN_FLOOR_CLEARANCE) ** 2
                grid[unseen] = CostValues.OCCUPIED - 1
            grid[(to_unseen < clearance) | blocked] = CostValues.OCCUPIED
            careful = OccupancyGrid(
                grid=grid,
                resolution=costmap.resolution,
                origin=costmap.origin,
                frame_id=costmap.frame_id,
                ts=costmap.ts,
            )
            self._clear_robot_footprint(careful, binary, robot_pos)
            path = min_cost_astar(careful, goal, robot_pos)
            if path and path.poses:
                return path
        return usual

    def _clear_robot_footprint(
        self, costmap: OccupancyGrid, binary: OccupancyGrid, robot_pos: Vector3
    ) -> None:
        """Make the cells under the robot passable for planning.

        A new obstacle can be observed for the first time when the robot is
        already inside its inflation envelope (it drove there before the
        costmap caught up). Inflation then covers the robot's cell, A* has no
        passable start neighbors, and every replan fails no matter where the
        goal is. The space the robot stands on is traversable by definition,
        so drop inflated costs there to high-but-passable. Cells occupied in
        the raw binary costmap (actually observed obstacle points) stay
        blocked.
        """
        if binary.grid.shape != costmap.grid.shape or binary.origin != costmap.origin:
            # A newer map update raced in between building the two grids;
            # skip clearing rather than misalign cells.
            return

        center = costmap.world_to_grid(robot_pos)
        center_x, center_y = int(center.x), int(center.y)
        cells = int(self._robot_rotation_diameter / 2 / costmap.resolution) + 1

        height, width = costmap.grid.shape
        y0, y1 = max(0, center_y - cells), min(height, center_y + cells + 1)
        x0, x1 = max(0, center_x - cells), min(width, center_x + cells + 1)
        if y0 >= y1 or x0 >= x1:
            return

        region = costmap.grid[y0:y1, x0:x1]
        binary_region = binary.grid[y0:y1, x0:x1]
        rows, columns = np.ogrid[y0:y1, x0:x1]
        disc = (rows - center_y) ** 2 + (columns - center_x) ** 2 <= cells**2
        clearable = disc & (region >= CostValues.OCCUPIED) & (binary_region < CostValues.OCCUPIED)
        region[clearable] = CostValues.OCCUPIED - 1

    def _find_safe_goal(self, goal: Vector3) -> Vector3 | None:
        costmap = self._navigation_map.binary_costmap

        if costmap.cell_value(goal) == CostValues.UNKNOWN:
            return goal

        safe_goal = find_safe_goal(
            costmap,
            goal,
            algorithm="bfs_contiguous",
            cost_threshold=CostValues.OCCUPIED,
            min_clearance=self._safe_goal_clearance,
            max_search_distance=self._safe_goal_tolerance,
        )

        if safe_goal is None:
            logger.warning("No safe goal found near requested target.")
            return None

        goals_distance = _planar_distance(safe_goal, goal)
        if goals_distance > 0.2:
            logger.warning(f"Travelling to goal {goals_distance:.2f}m away from requested goal.")

        logger.info("Found safe goal.", x=round(safe_goal.x, 2), y=round(safe_goal.y, 2))

        return safe_goal

    def _reset_safe_goal_clearance(self) -> None:
        with self._lock:
            self._safe_goal_clearance = self._robot_rotation_diameter / 2


def _planar_distance(a: Vector3, b: Vector3) -> float:
    """Distance in the costmap plane.

    Odometry carries the height of the robot's body and a goal carries whatever z
    its sender gave it, while costmap cells are at z=0. None of that is distance
    left to travel.
    """
    return a.to_2d().distance(b.to_2d())
