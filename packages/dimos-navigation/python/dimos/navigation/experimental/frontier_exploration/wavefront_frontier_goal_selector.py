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

"""
Simple wavefront frontier exploration algorithm implementation using dimos types.

This module provides frontier detection and exploration goal selection
for autonomous navigation using the dimos Costmap and Vector types.
"""

from collections.abc import Callable
import math
import threading
from typing import Any

import numpy as np
from numpy.typing import NDArray
from reactivex.disposable import Disposable
from scipy import ndimage

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.mapping.occupancy.inflation import simple_inflate
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import CostValues, OccupancyGrid
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.navigation.spec import cancel_goal
from dimos.utils.logging_config import setup_logger
from dimos.utils.transform_utils import get_distance

logger = setup_logger()


_FRONTIER_CLEARANCE = 0.25
_SAME_PLACE = 0.5  # Goals this close together count as the same place.
# In MuJoCo, the Go2 fell off an edge when its goal was 0.3 m away, but never at 0.4 m.
_EDGE_DISTANCE = 0.6  # Meters, wherever there's room.
_MIN_EDGE_DISTANCE = 0.375  # Meters, in narrow passages. The next cell is 0.4 m away.
_WORTH_A_DRIVE = 2.0  # Square meters of unseen floor.
_NEW_FLOOR = 1.0  # Square meters.
_GETS_SOMEWHERE = 1.0  # Meters per `goal_timeout`.
_MAX_WAITS = 8
_RETRY_DELAY = 2.0  # Seconds between searches that find nothing.


class _ExplorationRun:
    """One exploration worker with its own stop flag."""

    def __init__(self, target: Callable[["_ExplorationRun"], None]) -> None:
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=target, args=(self,), daemon=True)


class WavefrontConfig(ModuleConfig):
    min_frontier_perimeter: float = 0.5
    occupancy_threshold: int = 50
    safe_distance: float = 3.0
    lookahead_distance: float = 5.0
    max_explored_distance: float = 10.0
    info_gain_threshold: float = 0.03
    num_no_gain_attempts: int = 15
    goal_timeout: float = 15.0


class WavefrontFrontierExplorer(Module):
    """
    Wavefront frontier exploration algorithm implementation.

    This class encapsulates the frontier detection and exploration goal selection
    functionality using a wavefront over traversable cells.

    Inputs:
        - costmap: Current costmap for frontier detection
        - odometry: Current robot pose

    Outputs:
        - goal_request: Exploration goals sent to the navigator
    """

    config: WavefrontConfig

    # LCM inputs
    global_costmap: In[OccupancyGrid]
    odom: In[PoseStamped]
    goal_reached: In[Bool]
    explore_cmd: In[Bool]
    stop_explore_cmd: In[Bool]
    stop_movement: In[Bool]

    # LCM outputs
    goal_request: Out[PoseStamped]

    def __init__(self, **kwargs: Any) -> None:
        """
        Initialize the frontier explorer.

        Args:
            min_frontier_perimeter: Minimum perimeter in meters to consider a valid frontier
            occupancy_threshold: Cells from this cost on are obstacles, as for the planner
            safe_distance: Safe distance from obstacles for scoring (meters)
            info_gain_threshold: Unseen floor that makes a place worth a drive, as a share of the known floor, at most 2 m2
            num_no_gain_attempts: Drives in a row without new floor before exploration ends
            goal_timeout: Seconds without getting anywhere before a drive has failed
        """
        super().__init__(**kwargs)
        self.explored_goals: list[Vector3] = []  # goals the robot has reached
        self.failed_goals: list[Vector3] = []  # goals it hasn't, once per failed drive
        self._most_floor = [0.0]  # so far, after each drive, in square meters
        self.exploration_direction = Vector3(0.0, 0.0, 0.0)  # current exploration direction

        # Latest data
        self.latest_costmap: OccupancyGrid | None = None
        self.latest_odometry: PoseStamped | None = None

        # Goal reached event
        self.goal_reached_event = threading.Event()

        # Exploration state
        self._run: _ExplorationRun | None = None
        self._run_lock = threading.RLock()

    @rpc
    def start(self) -> None:
        super().start()

        unsub = self.global_costmap.subscribe(self._on_costmap)
        self.register_disposable(Disposable(unsub))

        unsub = self.odom.subscribe(self._on_odometry)
        self.register_disposable(Disposable(unsub))

        if self.goal_reached.transport is not None:
            unsub = self.goal_reached.subscribe(self._on_goal_reached)
            self.register_disposable(Disposable(unsub))

        if self.explore_cmd.transport is not None:
            unsub = self.explore_cmd.subscribe(self._on_explore_cmd)
            self.register_disposable(Disposable(unsub))

        if self.stop_explore_cmd.transport is not None:
            unsub = self.stop_explore_cmd.subscribe(self._on_stop_explore_cmd)
            self.register_disposable(Disposable(unsub))

        if self.stop_movement.transport is not None:
            unsub = self.stop_movement.subscribe(self._on_stop_movement)
            self.register_disposable(Disposable(unsub))

    @rpc
    def stop(self) -> None:
        self.stop_exploration()
        super().stop()

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        """Handle incoming costmap messages."""
        self.latest_costmap = msg

    def _on_odometry(self, msg: PoseStamped) -> None:
        """Handle incoming odometry messages."""
        self.latest_odometry = msg

    def _on_goal_reached(self, msg: Bool) -> None:
        """Handle goal reached messages."""
        if msg.data:
            self.goal_reached_event.set()

    def _on_explore_cmd(self, msg: Bool) -> None:
        """Handle exploration command messages."""
        if msg.data:
            logger.info("Received exploration start command via LCM")
            self.explore()

    def _on_stop_explore_cmd(self, msg: Bool) -> None:
        """Handle stop exploration command messages."""
        if msg.data:
            logger.info("Received exploration stop command via LCM")
            self.stop_exploration()

    def _on_stop_movement(self, msg: Bool) -> None:
        """Handle stop movement from teleop — cancel active exploration."""
        if msg.data and self._run is not None:
            logger.info("WavefrontFrontierExplorer: stop_movement received, stopping exploration")
            self.stop_exploration()

    def _count_costmap_information(self, costmap: OccupancyGrid) -> int:
        """
        Count the amount of information in a costmap (free space + obstacles).

        Args:
            costmap: Costmap to analyze

        Returns:
            Number of cells that are free space or obstacles (not unknown)
        """
        free_count = np.sum(costmap.grid == CostValues.FREE)
        obstacle_count = np.sum(costmap.grid >= self.config.occupancy_threshold)
        return int(free_count + obstacle_count)

    def detect_frontiers(self, robot_pose: Vector3, costmap: OccupancyGrid) -> list[Vector3]:
        """Rank the best place to look from at each frontier, among those the robot can reach."""
        robot = costmap.world_to_grid(robot_pose)
        resolution = costmap.resolution
        free = costmap.grid == CostValues.FREE
        unknown = costmap.grid == CostValues.UNKNOWN

        # Measure the boundary before inflation. A doorway can have a long
        # enough frontier but just a single safe cell left down the middle.
        boundary = free & ndimage.binary_dilation(unknown)
        diagonal = np.ones((3, 3), dtype=bool)  # The planner takes diagonal steps, too.
        labels, count = ndimage.label(boundary, structure=diagonal)

        # Match the planner's 10% travel margin. A stop needs more room
        # than passing through a doorway.
        limit = self.config.occupancy_threshold
        inflated = simple_inflate(costmap, self.config.g.robot_width * 1.1 / 2)
        # Like the planner, step over raised floor. A door sill can be all there is
        # between the robot and the rest of the flat. But never cross unseen floor,
        # because it can be a drop.
        safe = (inflated.grid >= CostValues.FREE) & (inflated.grid < limit)
        if not count or not safe.any():
            return []

        # The robot's own cell can be unknown, because the lidar doesn't see the floor
        # under the robot, or too close to an obstacle. So start from the nearest safe one.
        rows, cols = np.nonzero(safe)
        away = np.hypot(rows - robot.y, cols - robot.x) * resolution
        around = away <= away.min() + 0.1  # The nearest one can be in a tiny pocket.
        areas, _ = ndimage.label(safe, structure=diagonal)
        reachable = np.isin(areas, areas[rows[around], cols[around]])

        # Match the planner's turning clearance at stops, not in transit.
        turning = simple_inflate(costmap, self.config.g.robot_rotation_diameter / 2)
        roomy = reachable & (turning.grid < limit)

        # Unseen floor can be a drop, and the robot takes a moment to stop. So keep a
        # distance, and only go closer in a narrow passage, to look around the next bend.
        # The lidar sees the walls of a passage less far than its floor, so what's near
        # a passage counts, too.
        rim = ndimage.binary_dilation(unknown) & ~unknown & (costmap.grid < limit)
        to_edge = ndimage.distance_transform_edt(~rim) * resolution
        width = round(2 * _EDGE_DISTANCE / resolution)
        passages = self._find_passages(costmap.grid >= limit, width)
        narrow = ~self._is_far(passages, _SAME_PLACE, resolution)
        options = [
            (self._find_closest(places), where)
            for places, where in (
                (roomy & (to_edge > _EDGE_DISTANCE), reachable),
                (reachable & (to_edge > _MIN_EDGE_DISTANCE), narrow),
            )
            if places.any()
        ]
        if not options:
            return []

        # How much floor is still unseen around each cell, in square meters.
        lookahead = self.config.lookahead_distance
        window = 2 * math.ceil(lookahead / (2 * resolution)) + 1
        unseen = ndimage.uniform_filter(unknown.astype(np.float32), window, mode="constant")
        unseen *= (window * resolution) ** 2
        known = self._count_costmap_information(costmap) * resolution**2
        needed = min(_WORTH_A_DRIVE, self.config.info_gain_threshold * known)

        frontiers = []
        sizes = []
        for label, region in enumerate(ndimage.find_objects(labels), start=1):
            edge = labels[region] == label
            size = int(edge.sum())
            if size * resolution < self.config.min_frontier_perimeter:
                continue
            cells = np.argwhere(edge & reachable[region]).T
            if not cells.size:
                continue
            cells += [[region[0].start], [region[1].start]]

            # A frontier can be as long as the building. Look from where the most is
            # unseen, preferably nearby, and not from where the last drives failed.
            rows, cols = cells
            views = np.hstack([at[:, rows, cols][:, where[rows, cols]] for at, where in options])
            if not views.size:
                continue
            rows, cols = np.unique(views, axis=1)
            exposed = -to_edge[rows, cols].clip(max=_EDGE_DISTANCE)
            x = costmap.origin.position.x + (cols + 0.5) * resolution
            y = costmap.origin.position.y + (rows + 0.5) * resolution
            gain = unseen[rows, cols]
            distance = np.hypot(x - robot_pose.x, y - robot_pose.y)
            useful = (gain >= needed) & (distance > _FRONTIER_CLEARANCE)
            useful &= self._count_near(self.explored_goals, x, y) == 0
            if not useful.any():
                continue
            failures = self._count_near(self.failed_goals, x, y)
            best = np.lexsort((-gain / (1 + distance / lookahead), exposed, failures, ~useful))[0]
            frontiers.append(Vector3(x[best], y[best], 0))
            sizes.append(size)

        return self._rank_frontiers(frontiers, sizes, robot_pose, inflated)

    @staticmethod
    def _is_far(places: NDArray[np.bool_], limit: float, resolution: float) -> NDArray[np.bool_]:
        """Tell for each cell if all of these places are farther away than the limit."""
        if not places.any():
            return np.ones_like(places)
        distance: NDArray[np.float64] = ndimage.distance_transform_edt(~places)
        return distance * resolution > limit

    @staticmethod
    def _find_passages(blocked: NDArray[np.bool_], width: int) -> NDArray[np.bool_]:
        """Mark the cells with obstacles on two opposite sides, at most this many cells apart."""
        padded = np.pad(blocked, width)
        across: NDArray[np.bool_] = ndimage.binary_closing(padded, np.ones((1, width)))
        along: NDArray[np.bool_] = ndimage.binary_closing(padded, np.ones((width, 1)))
        return (across | along)[width:-width, width:-width] & ~blocked

    @staticmethod
    def _find_closest(places: NDArray[np.bool_]) -> NDArray[np.int32]:
        """Return the row and column of the closest of these places for each cell."""
        closest: NDArray[np.int32] = ndimage.distance_transform_edt(
            ~places, return_distances=False, return_indices=True
        )
        return closest

    def _update_exploration_direction(
        self, robot_pose: Vector3, goal_pose: Vector3 | None = None
    ) -> None:
        """Update the current exploration direction based on robot movement or selected goal."""
        if goal_pose is not None:
            # Calculate direction from robot to goal
            direction = Vector3(goal_pose.x - robot_pose.x, goal_pose.y - robot_pose.y, 0.0)
            magnitude = np.sqrt(direction.x**2 + direction.y**2)
            if magnitude > 0.1:  # Avoid division by zero for very close goals
                self.exploration_direction = Vector3(
                    direction.x / magnitude, direction.y / magnitude, 0.0
                )

    def _compute_direction_momentum_score(self, frontier: Vector3, robot_pose: Vector3) -> float:
        """Compute direction momentum score for a frontier."""
        if self.exploration_direction.x == 0 and self.exploration_direction.y == 0:
            return 0.0  # No momentum if no previous direction

        # Calculate direction from robot to frontier
        frontier_direction = Vector3(frontier.x - robot_pose.x, frontier.y - robot_pose.y, 0.0)
        magnitude = np.sqrt(frontier_direction.x**2 + frontier_direction.y**2)

        if magnitude < 0.1:
            return 0.0  # Too close to calculate meaningful direction

        # Normalize frontier direction
        frontier_direction = Vector3(
            frontier_direction.x / magnitude, frontier_direction.y / magnitude, 0.0
        )

        # Calculate dot product for directional alignment
        dot_product = (
            self.exploration_direction.x * frontier_direction.x
            + self.exploration_direction.y * frontier_direction.y
        )

        # Return momentum score (higher for same direction, lower for opposite)
        return max(0.0, dot_product)  # Only positive momentum, no penalty for different directions

    def _compute_distance_to_explored_goals(self, frontier: Vector3) -> float:
        """Compute distance from frontier to the nearest explored goal."""
        if not self.explored_goals:
            return 5.0  # Default consistent value when no explored goals
        # Calculate distance to nearest explored goal
        min_distance = float("inf")
        for goal in self.explored_goals:
            distance = np.sqrt((frontier.x - goal.x) ** 2 + (frontier.y - goal.y) ** 2)
            min_distance = min(min_distance, distance)

        return min_distance

    def _compute_distance_to_obstacles(self, frontier: Vector3, costmap: OccupancyGrid) -> float:
        """Return the distance to the nearest obstacle, or the safe distance if none is nearby."""
        center = costmap.world_to_grid(frontier)
        x, y = int(center.x), int(center.y)
        radius = math.ceil(self.config.safe_distance / costmap.resolution)
        left, top = max(x - radius, 0), max(y - radius, 0)
        nearby = costmap.grid[top : y + radius + 1, left : x + radius + 1]
        rows, cols = np.nonzero(nearby >= self.config.occupancy_threshold)
        distances = np.hypot(rows + top - y, cols + left - x) * costmap.resolution
        return float(distances.min(initial=self.config.safe_distance))

    def _compute_comprehensive_frontier_score(
        self, frontier: Vector3, frontier_size: int, robot_pose: Vector3, costmap: OccupancyGrid
    ) -> float:
        """Compute comprehensive score considering multiple criteria."""

        # 1. Distance from robot (preference for moderate distances)
        robot_distance = get_distance(frontier, robot_pose)

        # Distance score: prefer moderate distances (not too close, not too far)
        # Normalized to 0-1 range
        distance_score = 1.0 / (1.0 + abs(robot_distance - self.config.lookahead_distance))

        # 2. Information gain (frontier size)
        # Normalize by a reasonable max frontier size
        max_expected_frontier_size = self.config.min_frontier_perimeter / costmap.resolution * 10
        info_gain_score = min(frontier_size / max_expected_frontier_size, 1.0)

        # 3. Distance to explored goals (bonus for being far from explored areas)
        # Normalize by a reasonable max distance (e.g., 10 meters)
        explored_goals_distance = self._compute_distance_to_explored_goals(frontier)
        explored_goals_score = min(explored_goals_distance / self.config.max_explored_distance, 1.0)

        # 4. Distance to obstacles (score based on safety)
        # 0 = too close to obstacles, 1 = at or beyond safe distance
        obstacles_distance = self._compute_distance_to_obstacles(frontier, costmap)
        if obstacles_distance >= self.config.safe_distance:
            obstacles_score = 1.0  # Fully safe
        else:
            obstacles_score = obstacles_distance / self.config.safe_distance  # Linear penalty

        # 5. Direction momentum (already in 0-1 range from dot product)
        momentum_score = self._compute_direction_momentum_score(frontier, robot_pose)

        logger.info(
            f"Distance score: {distance_score:.2f}, Info gain: {info_gain_score:.2f}, Explored goals: {explored_goals_score:.2f}, Obstacles: {obstacles_score:.2f}, Momentum: {momentum_score:.2f}"
        )

        # Combine scores with consistent scaling
        total_score = (
            0.3 * info_gain_score  # 30% information gain
            + 0.3 * explored_goals_score  # 30% distance from explored goals
            + 0.2 * distance_score  # 20% distance optimization
            + 0.15 * obstacles_score  # 15% distance from obstacles
            + 0.05 * momentum_score  # 5% direction momentum
        )

        return total_score

    def _rank_frontiers(
        self,
        frontier_centroids: list[Vector3],
        frontier_sizes: list[int],
        robot_pose: Vector3,
        costmap: OccupancyGrid,
    ) -> list[Vector3]:
        """
        Find the single best frontier using comprehensive scoring and filtering.

        Args:
            frontier_centroids: List of frontier centroids
            frontier_sizes: List of frontier sizes
            robot_pose: Current robot position
            costmap: Costmap for additional analysis

        Returns:
            List containing single best frontier, or empty list if none suitable
        """
        if not frontier_centroids:
            return []

        valid_frontiers = []

        for i, frontier in enumerate(frontier_centroids):
            # Compute comprehensive score
            frontier_size = frontier_sizes[i] if i < len(frontier_sizes) else 1
            score = self._compute_comprehensive_frontier_score(
                frontier, frontier_size, robot_pose, costmap
            )

            valid_frontiers.append((frontier, score))

        logger.info(f"Valid frontiers: {len(valid_frontiers)}")

        if not valid_frontiers:
            return []

        # Sort by score and return all valid frontiers (highest scores first)
        valid_frontiers.sort(key=lambda x: x[1], reverse=True)

        # Extract just the frontiers (remove scores) and return as list
        return [frontier for frontier, _ in valid_frontiers]

    @staticmethod
    def _count_near(
        goals: list[Vector3], x: NDArray[np.float64], y: NDArray[np.float64]
    ) -> NDArray[np.int64]:
        """Count the goals that are at the same place as each point."""
        count = np.zeros(len(x), dtype=np.int64)
        for goal in goals:
            count += np.hypot(x - goal.x, y - goal.y) <= _SAME_PLACE
        return count

    def get_exploration_goal(self, robot_pose: Vector3, costmap: OccupancyGrid) -> Vector3 | None:
        """Pick the best place among those with the fewest failed drives, or None if it's over."""
        # Only new floor keeps a run going. So it ends in any finite building.
        start = len(self._most_floor) - 1 - self.config.num_no_gain_attempts
        if start >= 0 and self._most_floor[-1] < self._most_floor[start] + _NEW_FLOOR:
            return None
        frontiers = self.detect_frontiers(robot_pose, costmap)
        if not frontiers:
            return None
        x, y = np.array([(f.x, f.y) for f in frontiers]).T
        return frontiers[self._count_near(self.failed_goals, x, y).argmin()]

    def _record_drive(self, goal: Vector3, arrived: bool, costmap: OccupancyGrid) -> None:
        if arrived:
            self.mark_explored_goal(goal)
        else:
            self.failed_goals.append(goal)

        floor = np.count_nonzero(costmap.grid == CostValues.FREE) * costmap.resolution**2
        self._most_floor.append(max(self._most_floor[-1], floor))

    def mark_explored_goal(self, goal: Vector3) -> None:
        """Mark a goal as explored."""
        self.explored_goals.append(goal)

    def reset_exploration_session(self) -> None:
        """
        Reset all exploration state variables for a new exploration session.

        Call this method when starting a new exploration or when the robot
        needs to forget its previous exploration history.
        """
        self.explored_goals = []
        self.failed_goals = []
        self._most_floor = [0.0]
        self.exploration_direction = Vector3(0.0, 0.0, 0.0)  # Reset exploration direction

        logger.info("Exploration session reset - all state variables cleared")

    @rpc
    def explore(self) -> bool:
        """
        Start autonomous frontier exploration.

        Returns:
            bool: True if exploration started, False if already exploring
        """
        with self._run_lock:
            if self._run is not None:
                logger.warning("Exploration already active")
                return False
            self.reset_exploration_session()
            self._run = _ExplorationRun(self._exploration_loop)
            self._run.thread.start()

        logger.info("Started autonomous frontier exploration")
        return True

    @rpc
    def stop_exploration(self) -> bool:
        """
        Stop autonomous frontier exploration.

        Returns:
            bool: True if exploration was stopped, False if not exploring
        """
        run = self._stop_run()
        if run is None:
            return False
        if run.thread is not threading.current_thread():
            run.thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)

        logger.info("Stopped autonomous frontier exploration")
        return True

    def _stop_run(self) -> _ExplorationRun | None:
        """Stop the current run and cancel its goal."""
        with self._run_lock:
            current = self._run
            if current is None:
                return None
            self._run = None
            current.stopped.set()
            self.goal_reached_event.set()
            has_position = self.latest_odometry is not None
        if has_position:
            # The send lock orders the cancel after a goal that is already being sent.
            self.goal_request.publish(cancel_goal("world"), cancelled=lambda: False)
        return current

    @rpc
    def is_exploration_active(self) -> bool:
        return self._run is not None

    def _exploration_loop(self, run: _ExplorationRun) -> None:
        """Explore until stopped, then release the movement hold unless a new run holds it."""
        try:
            self._run_exploration_loop(run)
        except Exception:
            # Otherwise the robot goes on to its last goal.
            self.goal_request.publish(cancel_goal("world"), cancelled=run.stopped.is_set)
            raise
        finally:
            with self._run_lock:
                if self._run is run:
                    self._run = None
                if self._run is None:
                    self.stop_tool("begin_exploration")

    def _publish_goal(self, run: _ExplorationRun, goal: PoseStamped) -> bool:
        """Send the goal unless the run has stopped, and return whether it is still running."""
        self.goal_request.publish(goal, cancelled=run.stopped.is_set)
        with self._run_lock:
            if run.stopped.is_set():
                return False
            # An arrival during the send may still be for the previous goal.
            self.goal_reached_event.clear()
        return True

    def _run_exploration_loop(self, run: _ExplorationRun) -> None:
        """Main exploration loop running in separate thread."""
        # Track number of goals published
        goals_published = 0
        consecutive_failures = 0
        max_consecutive_failures = 10  # Allow more attempts before giving up
        driving = False  # There's a goal that hasn't been cancelled.

        while not run.stopped.is_set():
            # Check if we have required data
            if self.latest_costmap is None or self.latest_odometry is None:
                run.stopped.wait(0.5)
                continue

            # Get robot pose from odometry
            robot_pose = Vector3(
                self.latest_odometry.position.x, self.latest_odometry.position.y, 0.0
            )

            # Get exploration goal
            costmap = self.latest_costmap
            goal = self.get_exploration_goal(robot_pose, costmap)

            if goal is not None:
                # Publish goal to navigator
                goal_msg = PoseStamped()
                goal_msg.position.x = goal.x
                goal_msg.position.y = goal.y
                goal_msg.position.z = 0.0
                goal_msg.orientation.w = 1.0  # No rotation
                goal_msg.frame_id = "world"
                goal_msg.ts = costmap.ts

                if not self._publish_goal(run, goal_msg):
                    return
                logger.info(f"Published frontier goal: ({goal.x:.2f}, {goal.y:.2f})")

                goals_published += 1
                driving = True
                consecutive_failures = 0  # Reset failure counter on success

                # Wait for goal to be reached or timeout. A long drive gets more time
                # for as long as the robot gets somewhere.
                logger.info("Waiting for goal to be reached...")
                for _ in range(_MAX_WAITS):
                    before = self.latest_odometry
                    goal_reached = self.goal_reached_event.wait(timeout=self.config.goal_timeout)
                    moved = get_distance(before, self.latest_odometry)
                    if goal_reached or moved < _GETS_SOMEWHERE:
                        break

                with self._run_lock:
                    if run.stopped.is_set():
                        return
                    # An arrival can be a late one, for the goal before.
                    pose = self.latest_odometry
                    nearby = math.hypot(pose.x - goal.x, pose.y - goal.y) <= _SAME_PLACE
                    arrived = goal_reached and nearby
                    self._record_drive(goal, arrived, self.latest_costmap)
                    self._update_exploration_direction(robot_pose, goal)
                logger.info("Drive ended, finding next frontier", arrived=arrived)
            else:
                if run.stopped.is_set():
                    return
                if driving:
                    # End the last drive. It can still be going even after an arrival,
                    # because that can be a late one, for the goal before.
                    self.goal_request.publish(cancel_goal("world"), cancelled=run.stopped.is_set)
                    driving = False
                consecutive_failures += 1

                if consecutive_failures >= max_consecutive_failures:
                    summary = self._summarize(self.detect_frontiers(robot_pose, costmap))
                    with self._run_lock:
                        if not run.stopped.is_set():
                            logger.info(summary, goals=goals_published)
                            self.tool_update("begin_exploration", summary)
                    break
                run.stopped.wait(_RETRY_DELAY)

    def _summarize(self, left: list[Vector3]) -> str:
        if not left:
            return "Exploration complete. The robot has seen everything it can get to."
        places = dict.fromkeys(f"({place.x:.1f}, {place.y:.1f})" for place in left)
        return f"Exploration ended. There's more to see at: {', '.join(places)}."

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def begin_exploration(self) -> str:
        """Command the robot to move around and explore the area. Cancelled with end_exploration."""
        # Open (or re-stamp, on a same-tool takeover) the tool-stream before the
        # loop starts, so the movement hold is always carried by a live stream
        # and gets released whether exploration ends via `end_exploration` or
        # self-terminates (see `_exploration_loop`'s finally). Opening it first
        # also avoids a race where a fast-failing loop could `stop_tool` before
        # the stream exists.
        with self._run_lock:
            self.start_tool("begin_exploration")
            started = self.explore()
        if not started:
            return "Exploration skill is already active. Use end_exploration to stop before starting again."
        return "Started exploration skill. The robot is now moving. Use end_exploration to stop."

    @skill
    def end_exploration(self) -> str:
        """Cancel the exploration. The robot will stop moving and remain where it is."""
        stopped = self.stop_exploration()
        with self._run_lock:
            if self._run is None:
                self.stop_tool("begin_exploration")
        if stopped:
            return "Stopped exploration and cancelled its goal."
        else:
            return "Exploration skill was not active, so nothing was stopped."
