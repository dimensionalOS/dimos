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

import os
from threading import Event, RLock, Thread
import time
import traceback
from typing import Literal, TypeAlias

import numpy as np
from reactivex import Observable, Subject, operators as ops

from dimos.core.clock import Clock
from dimos.core.resource import Resource
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.controllers import Controller, PController
from dimos.navigation.go2.replanning_a_star.navigation_map import NavigationMap
from dimos.navigation.go2.replanning_a_star.path_clearance import PathClearance
from dimos.navigation.go2.replanning_a_star.path_distancer import PathDistancer
from dimos.utils.logging_config import setup_logger
from dimos.utils.trigonometry import angle_diff

PlannerState: TypeAlias = Literal[
    "idle", "initial_rotation", "path_following", "final_rotation", "arrived", "odometry_lost"
]
StopMessage: TypeAlias = Literal["arrived", "obstacle_found", "odometry_lost", "error"]

logger = setup_logger()


class LocalPlanner(Resource):
    cmd_vel: Observable[Twist]
    stopped_navigating: Subject[tuple[int, StopMessage]]
    navigation_costmap: Subject[OccupancyGrid]

    _thread: Thread | None = None
    _path: Path | None = None
    _path_clearance: PathClearance | None = None
    _path_distancer: PathDistancer | None = None
    _current_odom: PoseStamped | None = None
    _odom_received: float | None = None  # last odometry receipt on the selected clock

    _pose_index: int
    _lock: RLock
    _stop_planning_event: Event
    _state: PlannerState
    _state_unique_id: int
    _navigation_map: NavigationMap
    _goal_tolerance: float
    _controller: Controller

    _speed: float = 0.55
    _control_frequency: float = 10
    _orientation_tolerance: float = 0.35
    # Following the path from an older pose sends twists toward a pose the robot never reaches.
    _max_odom_age: float = 1.0
    _navigation_costmap_interval: float = 1.0
    _navigation_costmap_last: float = 0.0

    def __init__(
        self,
        navigation_map: NavigationMap,
        goal_tolerance: float,
        *,
        goal_lock: RLock,
        robot_width: float,
        nerf_speed: float = 1.0,
        simulation: bool = False,
        clock: Clock | None = None,
    ) -> None:
        self._clock = clock
        # Check cancellation for each subscriber. A previous one may have
        # blocked while another thread stopped or replaced this path.
        self._commands: Subject[Twist] = Subject()
        self._current_command: Twist | None = None
        self._drive_since = 0.0
        self.cmd_vel = self._commands.pipe(ops.filter(self.is_current_command))
        self.stopped_navigating = Subject()
        self.navigation_costmap = Subject()

        self._pose_index = 0
        self._lock = goal_lock
        self._stop_planning_event = Event()
        self._state = "idle"
        self._state_unique_id = 0
        self._robot_width = robot_width
        self._navigation_map = navigation_map
        self._goal_tolerance = goal_tolerance

        speed = self._speed
        if nerf_speed < 1.0:
            speed *= nerf_speed

        self._controller = PController(
            simulation,
            speed,
            self._control_frequency,
        )

    def _now(self) -> float:
        return time.monotonic() if self._clock is None else self._clock.now()

    def is_current_command(self, command: Twist) -> bool:
        # A newer pose cannot refresh a command still being encoded from an old one.
        return not self._drive_expired() and command is self._current_command

    def monitor_odometry(self) -> bool:
        """Stop an expired drive, reporting failure only if odometry itself is stale."""
        with self._lock:
            if self._path is None or self._state in ("idle", "arrived", "odometry_lost"):
                return False
            if self._odometry_lost():
                return True
            # A stalled controller can leave its last drive active even between sends.
            if self._drive_expired():
                self._publish_stop()
            return False

    def _drive_expired(self) -> bool:
        command = self._current_command
        return (
            command is not None
            and not command.is_zero()
            and self._now() - self._drive_since > self._max_odom_age
        )

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self.stop_planning()

    def clear_odometry(self) -> None:
        with self._lock:
            self._current_odom = None
            self._odom_received = None

    def handle_odom(self, msg: PoseStamped, received_at: float) -> bool:
        with self._lock:
            # The odom and odometry callbacks can acquire the lock in reverse order.
            if self._odom_received is not None and received_at < self._odom_received:
                return False
            self._current_odom = msg
            self._odom_received = received_at
            return True

    def start_planning(self, path: Path, plan_id: int) -> None:
        # GlobalPlanner already stopped the old path before route calculation.
        # Another synchronous stop here could let a subscriber replace this plan.
        with self._lock:
            self._stop_planning_event = Event()
            self._path = path
            self._path_clearance = PathClearance(self._robot_width, self._path)
            self._path_distancer = PathDistancer(self._path)
            self._pose_index = 0
            self._thread = Thread(
                target=self._thread_entrypoint,
                args=(plan_id, self._stop_planning_event),
                daemon=True,
            )
            self._thread.start()

    def stop_planning(self) -> None:
        with self._lock:
            self._stop_planning_event.set()
            if self._clock is not None:
                self._clock.wake()
            self._thread = None
            # Only the global planner retires a path, after recording its outcome.
            self._change_state("idle")
            self._reset_and_stop()

    def get_state(self) -> NavigationState:
        # Status RPCs only need this one value, even during a blocking send.
        if self._state == "idle":
            return NavigationState.IDLE
        return NavigationState.FOLLOWING_PATH

    def get_unique_state(self) -> tuple[PlannerState, int]:
        with self._lock:
            return (self._state, self._state_unique_id)

    def _thread_entrypoint(self, plan_id: int, stop_event: Event) -> None:
        try:
            reason = self._loop(stop_event)
        except Exception as e:
            traceback.print_exc()
            logger.exception("Error in local planning", exc_info=e)
            reason = "error"
        finally:
            with self._lock:
                # stop_planning already stopped this path. Its replacement may be driving.
                if not stop_event.is_set():
                    self._reset_and_stop()
        if reason is not None:
            self.stopped_navigating.on_next((plan_id, reason))

    def _change_state(self, new_state: PlannerState) -> None:
        if new_state == self._state:
            return
        self._state = new_state
        self._state_unique_id += 1
        logger.info("changed state", state=new_state)

    def _loop(self, stop_event: Event) -> StopMessage | None:
        with self._lock:
            if stop_event.is_set():
                return None
            path = self._path
            path_clearance = self._path_clearance
            if path is None or path_clearance is None:
                raise RuntimeError("No path set for local planner.")
            self._change_state(self._initial_state(path))

        while not stop_event.is_set():
            start_time = time.perf_counter() if self._clock is None else self._clock.now()

            with self._lock:
                if stop_event.is_set():
                    return None
                if self._odometry_lost():
                    self._change_state("odometry_lost")
                    return "odometry_lost"
                path_clearance.update_costmap(self._navigation_map.binary_costmap)
                path_clearance.update_pose_index(self._pose_index)

            self._send_navigation_costmap(path, path_clearance)
            obstacle_ahead = path_clearance.is_obstacle_ahead()

            with self._lock:
                if stop_event.is_set():
                    return None
                # The pose can expire or be replaced while checking the path.
                if self._odometry_lost():
                    self._change_state("odometry_lost")
                    return "odometry_lost"
                if obstacle_ahead:
                    logger.info("Obstacle detected ahead, stopping local planner.")
                    return "obstacle_found"
                state = self._state
                if state == "initial_rotation":
                    command = self._compute_initial_rotation()
                elif state == "path_following":
                    command = self._compute_path_following()
                elif state == "final_rotation":
                    command = self._compute_final_rotation()
                else:
                    return None
                arrived = self._state == "arrived"
                assert self._odom_received is not None
                # During delivery the command expires with its source pose.
                issued_at = self._now()
                self._drive_since = self._odom_received
                self._current_command = command

            self._commands.on_next(command)
            with self._lock:
                if self._current_command is command:
                    if self._drive_expired():
                        self._publish_stop()
                    else:
                        # Between sends, watch for a stall in the controller itself.
                        self._drive_since = issued_at
            if arrived and not stop_event.is_set():
                return "arrived"

            deadline = start_time + 1.0 / self._control_frequency
            if self._clock is None:
                stop_event.wait(max(0.0, deadline - time.perf_counter()))
            else:
                self._clock.wait_until(deadline, stop_event)

        return None

    def _odometry_lost(self) -> bool:
        if self._odom_received is None or self._now() - self._odom_received > self._max_odom_age:
            logger.warning(
                "Odometry stopped arriving, stopping local planner.",
                limit=self._max_odom_age,
            )
            return True
        return False

    def _initial_state(self, path: Path) -> PlannerState:
        current_odom = self._current_odom
        if current_odom is None or not path.poses:
            return "initial_rotation"
        first_pose = path.poses[0]
        yaw_error = angle_diff(first_pose.orientation.euler[2], current_odom.orientation.euler[2])
        self._controller.reset_yaw_error(yaw_error)
        if abs(yaw_error) >= self._orientation_tolerance:
            return "initial_rotation"
        if first_pose.position.distance(current_odom.position) < 0.01:
            return "final_rotation"
        return "path_following"

    def _compute_initial_rotation(self) -> Twist:
        with self._lock:
            path = self._path
            current_odom = self._current_odom

        assert path is not None
        assert current_odom is not None

        first_pose = path.poses[0]
        first_yaw = first_pose.orientation.euler[2]
        robot_yaw = current_odom.orientation.euler[2]
        yaw_error = angle_diff(first_yaw, robot_yaw)

        if abs(yaw_error) < self._orientation_tolerance:
            with self._lock:
                self._change_state("path_following")
            return self._compute_path_following()

        return self._controller.rotate(yaw_error)

    def get_distance_to_path(self) -> float | None:
        with self._lock:
            path_distancer = self._path_distancer
            current_odom = self._current_odom

        if path_distancer is None or current_odom is None:
            return None

        current_pos = np.array([current_odom.position.x, current_odom.position.y])

        return path_distancer.get_distance_to_path(current_pos)

    def _compute_path_following(self) -> Twist:
        with self._lock:
            path_distancer = self._path_distancer
            current_odom = self._current_odom

        assert path_distancer is not None
        assert current_odom is not None

        current_pos = np.array([current_odom.position.x, current_odom.position.y])

        if path_distancer.distance_to_goal(current_pos) < self._goal_tolerance:
            logger.info("Reached goal position, starting final rotation")
            with self._lock:
                self._change_state("final_rotation")
            return self._compute_final_rotation()

        closest_index = path_distancer.find_closest_point_index(current_pos)

        with self._lock:
            self._pose_index = closest_index

        lookahead_point = path_distancer.find_lookahead_point(closest_index)

        return self._controller.advance(lookahead_point, current_odom)

    def _compute_final_rotation(self) -> Twist:
        with self._lock:
            path = self._path
            current_odom = self._current_odom

        assert path is not None
        assert current_odom is not None

        goal_yaw = path.poses[-1].orientation.euler[2]
        robot_yaw = current_odom.orientation.euler[2]
        yaw_error = angle_diff(goal_yaw, robot_yaw)

        if abs(yaw_error) < self._orientation_tolerance:
            logger.info("Final rotation complete, goal reached")
            with self._lock:
                self._change_state("arrived")
            return Twist()

        return self._controller.rotate(yaw_error)

    def _reset_and_stop(self) -> None:
        """Stop the current path while the caller holds the planner lock."""
        self._path = None
        self._path_clearance = None
        self._path_distancer = None
        self._pose_index = 0
        self._controller.reset_errors()
        self._publish_stop()

    def _publish_stop(self) -> None:
        previous = self._current_command
        stop = self._current_command = Twist()
        # A nonblocking publisher can silently drop a zero. A subscriber may
        # also install a replacement plan during the first delivery.
        attempts = 2 if previous is not None and not previous.is_zero() else 1
        for _ in range(attempts):
            if self._current_command is not stop:
                break
            try:
                self._commands.on_next(stop)
            except Exception:
                # The global planner must still receive the outcome.
                logger.exception("Failed to publish the local planner's stop command")

    def _send_navigation_costmap(self, path: Path, path_clearance: PathClearance) -> None:
        if "DEBUG_NAVIGATION" not in os.environ:
            return

        now = self._now()
        if now - self._navigation_costmap_last < self._navigation_costmap_interval:
            return

        self._navigation_costmap_last = now

        self.navigation_costmap.on_next(self._navigation_map.gradient_costmap)
