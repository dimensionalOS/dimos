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
import time
from typing import Any, TypeVar, cast

import numpy as np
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
from dimos.navigation.go2.replanning_a_star.module_spec import ExplorationPlannerSpec
from dimos.navigation.spec import cancel_goal
from dimos.utils.logging_config import setup_logger
from dimos.utils.transform_utils import get_distance

logger = setup_logger()

_Answer = TypeVar("_Answer")

_FRONTIER_CLEARANCE = 0.25
_MIN_PASSAGE_WIDTH = 0.36
_RETRY_RADIUS = 0.5
_MAX_RETRIES = 3


class WavefrontConfig(ModuleConfig):
    min_frontier_perimeter: float = 0.5
    occupancy_threshold: int = 99
    safe_distance: float = 3.0
    lookahead_distance: float = 5.0
    max_explored_distance: float = 10.0
    info_gain_threshold: float = 0.03
    num_no_gain_attempts: int = 2
    goal_timeout: float = 15.0


def _ask(method: Callable[..., _Answer], *args: Any) -> _Answer:
    # A planner whose process is gone never answers, and a stop can't wait for that.
    bounded = getattr(method, "call_with_timeout", None)
    if bounded is None:
        return method(*args)
    return cast("_Answer", bounded(DEFAULT_THREAD_JOIN_TIMEOUT, *args))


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
    _planner: ExplorationPlannerSpec | None = None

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
            occupancy_threshold: Cost threshold above which a cell is considered occupied (0-255)
            safe_distance: Safe distance from obstacles for scoring (meters)
            info_gain_threshold: Minimum percentage increase in costmap information required to continue exploration (0.05 = 5%)
            num_no_gain_attempts: Maximum number of consecutive attempts with no information gain
        """
        super().__init__(**kwargs)
        self.explored_goals: list[Vector3] = []
        self.exploration_direction = Vector3(0.0, 0.0, 0.0)  # current exploration direction
        self.last_costmap: OccupancyGrid | None = None
        self._failures: dict[tuple[float, float], int] = {}
        self._arrived = False
        self._blocked = False
        self.no_gain_counter = 0  # track consecutive no-gain attempts

        # Latest data
        self.latest_costmap: OccupancyGrid | None = None
        self.latest_odometry: PoseStamped | None = None

        # Goal reached event
        self.goal_reached_event = threading.Event()

        # Exploration state
        self.exploration_active = False
        self.exploration_thread: threading.Thread | None = None
        self.stop_event = threading.Event()
        self._goal_lock = threading.RLock()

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
        # Without a planner to ask, a cancel looks like a failed drive. So both end the run.
        if not msg.data and self._planner is None:
            self.stop_event.set()
        self._arrived = bool(msg.data)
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
        if msg.data and self.exploration_active:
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

    @staticmethod
    def _unknown_cells(costmap: OccupancyGrid, x: int, y: int, radius: int) -> int:
        window = costmap.grid[
            max(0, y - radius) : y + radius + 1, max(0, x - radius) : x + radius + 1
        ]
        return int(np.count_nonzero(window == CostValues.UNKNOWN))

    def detect_frontiers(self, robot_pose: Vector3, costmap: OccupancyGrid) -> list[Vector3]:
        """Rank reachable observation points on the known side of each frontier."""
        robot = costmap.world_to_grid(robot_pose)
        if not (0 <= robot.x < costmap.width and 0 <= robot.y < costmap.height):
            return []

        start = int(robot.y), int(robot.x)
        free = costmap.grid == CostValues.FREE
        if costmap.grid[start] >= self.config.occupancy_threshold:
            return []

        # Measure the boundary before inflation. A doorway can have a long
        # enough frontier but just a single safe cell left down the middle.
        boundary = free & ndimage.binary_dilation(costmap.grid == CostValues.UNKNOWN)
        labels, count = ndimage.label(boundary, structure=np.ones((3, 3), dtype=bool))
        if not count:
            return []

        # Match the planner's 10% travel margin. A stop needs more room
        # than passing through a doorway.
        travel_width = max(self.config.g.robot_width * 1.1, _MIN_PASSAGE_WIDTH)
        inflated = simple_inflate(costmap, travel_width / 2)
        seed = np.zeros_like(free)
        seed[start] = True
        safe = inflated.grid == CostValues.FREE
        cells = int(np.ceil(max(_FRONTIER_CLEARANCE, travel_width / 2) / costmap.resolution))
        if not safe[start]:
            # A newly observed wall can inflate over the robot. Allow it to
            # step out of that margin, but never flood through an observed wall.
            mask = free if free[start] else costmap.grid < self.config.occupancy_threshold
            seed = ndimage.binary_dilation(seed, mask=mask, iterations=cells) & safe
        reachable = ndimage.binary_propagation(seed, mask=safe)

        # Match the planner's turning clearance at stops, not in transit.
        turning = simple_inflate(costmap, self.config.g.robot_rotation_diameter / 2)
        interior = reachable & (turning.grid == CostValues.FREE)
        interior &= ndimage.distance_transform_edt(free) > cells
        if not interior.any():
            return []
        closest = ndimage.distance_transform_edt(
            ~interior, return_distances=False, return_indices=True
        )

        # Avoid crossing the flat for a small blind spot. Estimate how much
        # could be revealed in a lookahead-sized window. Always allow
        # retries, and keep small alternatives after a blocked drive.
        lookahead = max(self.config.lookahead_distance, costmap.resolution)
        extent = math.ceil(lookahead / (2 * costmap.resolution))
        # Cap the required gain at a quarter of the local window on large maps.
        needed = min(
            self.config.info_gain_threshold * self._count_costmap_information(costmap),
            extent**2,
        )
        frontiers = []
        sizes = []
        for label, region in enumerate(ndimage.find_objects(labels), start=1):
            edge = labels[region] == label
            size = int(edge.sum())
            if size * costmap.resolution < self.config.min_frontier_perimeter:
                continue

            # The centroid of a ring can be the robot itself. Choose an actual
            # reachable edge cell nearest the centroid, never the mean position.
            candidates = np.argwhere(edge & reachable[region])
            if not len(candidates):
                continue
            center = np.argwhere(edge).mean(axis=0)
            nearest = np.square(candidates - center).sum(axis=1).argmin()
            y, x = candidates[nearest]
            row, col = closest[:, y + region[0].start, x + region[1].start]
            goal = costmap.grid_to_world((col + 0.5, row + 0.5))
            # Prefer different reachable viewpoints along the same edge on retries.
            site = self._site(goal)
            failures = self._failures.get(site, 0)
            if failures in (1, 2):
                rows, cols = closest[
                    :, candidates[:, 0] + region[0].start, candidates[:, 1] + region[1].start
                ]
                anchor = costmap.world_to_grid(Vector3(*site, 0))
                nearby = np.flatnonzero(
                    np.hypot(rows + 0.5 - anchor.y, cols + 0.5 - anchor.x) * costmap.resolution
                    <= _RETRY_RADIUS
                )
                if nearby.size:
                    index = nearby[0 if failures == 1 else -1]
                    alternate = costmap.grid_to_world((cols[index] + 0.5, rows[index] + 0.5))
                    if (
                        self._site(alternate) == site
                        and get_distance(alternate, robot_pose) >= _FRONTIER_CLEARANCE
                    ):
                        goal = alternate
            distance = get_distance(goal, robot_pose)
            if distance < _FRONTIER_CLEARANCE:
                continue
            if not failures and not self._blocked:
                unknown = self._unknown_cells(costmap, int(col), int(row), extent)
                if unknown < needed * min(1.0, distance / lookahead):
                    continue
            frontiers.append(goal)
            sizes.append(size)

        return self._rank_frontiers(frontiers, sizes, robot_pose, inflated)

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
        """
        Compute the minimum distance from a frontier point to the nearest obstacle.

        Args:
            frontier: Frontier point in world coordinates
            costmap: Costmap to check for obstacles

        Returns:
            Minimum distance to nearest obstacle in meters
        """
        # Convert frontier to grid coordinates
        grid_pos = costmap.world_to_grid(frontier)
        grid_x, grid_y = int(grid_pos.x), int(grid_pos.y)

        # Check if frontier is within costmap bounds
        if grid_x < 0 or grid_x >= costmap.width or grid_y < 0 or grid_y >= costmap.height:
            return 0.0  # Consider out-of-bounds as obstacle

        min_distance = float("inf")
        search_radius = (
            int(self.config.safe_distance / costmap.resolution) + 5
        )  # Search a bit beyond minimum

        # Search in a square around the frontier point
        for dy in range(-search_radius, search_radius + 1):
            for dx in range(-search_radius, search_radius + 1):
                check_x = grid_x + dx
                check_y = grid_y + dy

                # Skip if out of bounds
                if (
                    check_x < 0
                    or check_x >= costmap.width
                    or check_y < 0
                    or check_y >= costmap.height
                ):
                    continue

                # Check if this cell is an obstacle
                if costmap.grid[check_y, check_x] >= self.config.occupancy_threshold:
                    # Calculate distance in meters
                    distance = np.sqrt(dx**2 + dy**2) * costmap.resolution
                    min_distance = min(min_distance, distance)

        # If no obstacles found within search radius, return the safe distance
        # This indicates the frontier is safely away from obstacles
        return min_distance if min_distance != float("inf") else self.config.safe_distance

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

        # A long trip through several rooms is more likely to time out.
        return total_score / (
            1 + robot_distance / max(self.config.lookahead_distance, costmap.resolution)
        )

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

    def _site(self, goal: Vector3) -> tuple[float, float]:
        # A boundary can shift by several cells while the robot approaches.
        xy = (goal.x, goal.y)
        for site in self._failures:
            if math.dist(xy, site) <= _RETRY_RADIUS + 1e-9:
                return site
        return xy

    def get_exploration_goal(self, robot_pose: Vector3, costmap: OccupancyGrid) -> Vector3 | None:
        """Try other places first, then retry failed drives in order of attempt count."""
        frontiers = self.detect_frontiers(robot_pose, costmap)
        # The same narrow passage can put a goal far behind its frontier.
        active = {self._site(goal) for goal in frontiers}
        radius = math.ceil(_RETRY_RADIUS / costmap.resolution)
        for site in list(self._failures):
            goal = Vector3(*site, 0)
            cell = costmap.world_to_grid(goal)
            x, y = int(cell.x), int(cell.y)
            if not (0 <= cell.x < costmap.width and 0 <= cell.y < costmap.height):
                continue
            if site not in active and not self._unknown_cells(costmap, x, y, radius):
                self.mark_explored_goal(goal)
                del self._failures[site]

        def attempts(goal: Vector3) -> int:
            return self._failures.get(self._site(goal), 0)

        for goal in sorted(frontiers, key=attempts):
            failures = attempts(goal)
            if failures > _MAX_RETRIES:
                continue
            if (
                not failures
                and self.no_gain_counter >= self.config.num_no_gain_attempts
                and self._compute_distance_to_explored_goals(goal) <= _FRONTIER_CLEARANCE
            ):
                continue
            self._update_exploration_direction(robot_pose, goal)
            return goal
        return None

    def _record_drive(self, goal: Vector3, arrived: bool) -> None:
        site = self._site(goal)
        if not arrived:
            self._failures[site] = self._failures.get(site, 0) + 1
            return
        self._failures.pop(site, None)
        self.mark_explored_goal(goal)
        if self.latest_costmap is None or self.last_costmap is None:
            return
        previous = self._count_costmap_information(self.last_costmap)
        current = self._count_costmap_information(self.latest_costmap)
        if current <= previous or current < previous * (1 + self.config.info_gain_threshold):
            self.no_gain_counter += 1
        else:
            self.no_gain_counter = 0

    def mark_explored_goal(self, goal: Vector3) -> None:
        """Mark a goal as explored."""
        self.explored_goals.append(goal)

    def reset_exploration_session(self) -> None:
        """
        Reset all exploration state variables for a new exploration session.

        Call this method when starting a new exploration or when the robot
        needs to forget its previous exploration history.
        """
        self.explored_goals.clear()  # Clear all previously explored goals
        self.exploration_direction = Vector3(0.0, 0.0, 0.0)  # Reset exploration direction
        self.last_costmap = None
        self._failures.clear()
        self._blocked = False
        self.no_gain_counter = 0  # Reset no-gain attempt counter

        logger.info("Exploration session reset - all state variables cleared")

    @rpc
    def explore(self) -> bool:
        """
        Start autonomous frontier exploration.

        Returns:
            bool: True if exploration started, False if already exploring
        """
        with self._goal_lock:
            if self.exploration_active:
                return False
            self._generation = (
                0 if self._planner is None else _ask(self._planner.exploration_generation)
            )
            self.reset_exploration_session()
            self.exploration_active = True
            self.exploration_thread = threading.Thread(target=self._exploration_loop, daemon=True)
            self.stop_event.clear()
            self.exploration_thread.start()

        logger.info("Started autonomous frontier exploration")
        return True

    @rpc
    def stop_exploration(self) -> bool:
        """
        Stop autonomous frontier exploration.

        Returns:
            bool: True if exploration was stopped, False if not exploring
        """
        with self._goal_lock:
            if not self.exploration_active:
                return False
            thread = self.exploration_thread
            self.stop_event.set()
            self.exploration_active = False
            self.no_gain_counter = 0
            self.goal_reached_event.set()
            if self.latest_odometry is not None:
                self._cancel_drive()

        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)

        logger.info("Stopped autonomous frontier exploration")
        return True

    def _cancel_drive(self) -> None:
        # Finish the cancellation before a restart reads the generation.
        try:
            stopped = self._planner is not None and _ask(self._planner.cancel_goal)
        except Exception:
            logger.exception("Planner cancellation failed, sending a stop on the goal topic")
            stopped = False
        if not stopped:
            self.goal_request.publish(cancel_goal("world"), cancelled=lambda: False)

    @rpc
    def is_exploration_active(self) -> bool:
        return self.exploration_active

    def _is_current_run(self) -> bool:
        return threading.current_thread() is self.exploration_thread

    def _exploration_loop(self) -> None:
        """Release the movement hold on exit only if this is still the current run.

        A direct stop relies on this cleanup. `end_exploration` also closes the
        stream if the loop is slow to exit, unless exploration has restarted.
        """
        try:
            self._run_exploration_loop()
            if self._planner is None and self.stop_event.is_set():
                with self._goal_lock:
                    if self._is_current_run() and self.exploration_active:
                        summary = (
                            "Exploration stopped. The navigator reported a failure or cancellation. "
                            "Restart exploration to retry."
                        )
                        logger.warning(summary)
                        self.tool_update("begin_exploration", summary)
        except Exception:
            logger.exception("Exploration failed")
            with self._goal_lock:
                if self._is_current_run() and self.exploration_active:
                    # The robot can still be on its way, and a later stop would do nothing.
                    self._cancel_drive()
                    self.tool_update(
                        "begin_exploration",
                        "Exploration stopped because of an error. Restart exploration to retry.",
                    )
        finally:
            with self._goal_lock:
                if self._is_current_run():
                    self.exploration_active = False
                    self.stop_tool("begin_exploration")

    def _wait_for_drive(self, goal_id: int | None, generation: int) -> str:
        deadline = time.monotonic() + self.config.goal_timeout
        while True:
            answered = self.goal_reached_event.wait(timeout=max(0.0, deadline - time.monotonic()))
            with self._goal_lock:
                if self.stop_event.is_set() or not self._is_current_run():
                    return "cancelled"
                if self._planner is None or goal_id is None:
                    return "arrived" if answered and self._arrived else "timeout"
                # Clear before querying so a concurrent completion stays visible.
                self.goal_reached_event.clear()
            result = self._planner.get_exploration_status(goal_id, generation)
            if result != "active":
                return result
            if not answered or time.monotonic() >= deadline:
                return "timeout"

    def _run_exploration_loop(self) -> None:
        """Main exploration loop running in separate thread."""
        # Track number of goals published
        goals_published = 0
        consecutive_failures = 0
        max_consecutive_failures = 10  # Allow more attempts before giving up
        late: tuple[int, int] | None = None  # A drive that ran out of time can still be going.

        def cancelled() -> bool:
            # Publishing can call this under the send lock, so never take _goal_lock here.
            return self.stop_event.is_set() or not self._is_current_run()

        while self.exploration_active and not cancelled():
            # Check if we have required data
            if self.latest_costmap is None or self.latest_odometry is None:
                threading.Event().wait(0.5)
                continue

            # Get robot pose from odometry
            robot_pose = Vector3(
                self.latest_odometry.position.x, self.latest_odometry.position.y, 0.0
            )

            # Get exploration goal
            costmap = self.latest_costmap
            goal = self.get_exploration_goal(robot_pose, costmap)

            if goal:
                # Publish goal to navigator
                goal_msg = PoseStamped()
                goal_msg.position.x = goal.x
                goal_msg.position.y = goal.y
                goal_msg.position.z = 0.0
                goal_msg.orientation.w = 1.0  # No rotation
                goal_msg.frame_id = "world"
                goal_msg.ts = costmap.ts

                with self._goal_lock:
                    # A search can outlive both stop and a subsequent restart.
                    if cancelled():
                        return
                    generation = self._generation
                    self.last_costmap = costmap
                    self.goal_reached_event.clear()
                # A local subscriber may block. Let stop send the cancel in the meantime.
                if self._planner is None:
                    self.goal_request.publish(goal_msg, cancelled=cancelled)
                    goal_id = None
                else:
                    goal_id = self._planner.set_exploration_goal(goal_msg, generation)
                    if goal_id is None:
                        return
                with self._goal_lock:
                    if cancelled():
                        return
                logger.info(f"Published frontier goal: ({goal.x:.2f}, {goal.y:.2f})")

                goals_published += 1
                consecutive_failures = 0  # Reset failure counter on success

                result = self._wait_for_drive(goal_id, generation)
                late = None
                if result == "timeout" and goal_id is not None:
                    late = goal_id, generation
                with self._goal_lock:
                    if cancelled() or result == "cancelled":
                        return
                    # Reject a late arrival for another room.
                    pose = self.latest_odometry
                    nearby = math.hypot(pose.x - goal.x, pose.y - goal.y) <= _RETRY_RADIUS
                    self._blocked = result == "failed"
                    self._record_drive(goal, result == "arrived" and nearby)
            else:
                if cancelled():
                    return
                consecutive_failures += 1

                # A restart can already have a complete map, even before its first goal.
                if consecutive_failures >= max_consecutive_failures:
                    with self._goal_lock:
                        if cancelled():
                            return
                        if self._failures:
                            locations = ", ".join(f"({x:.1f}, {y:.1f})" for x, y in self._failures)
                            summary = f"Exploration ended. Unreached places: {len(self._failures)} at {locations}."
                        elif np.any(costmap.grid == CostValues.UNKNOWN):
                            summary = "Unreached places: 0. Unknown cells remain but no suitable frontier was found."
                        else:
                            summary = "Exploration complete. Everything in the map has been seen."
                        logger.info(summary, goals=goals_published)
                        self.tool_update("begin_exploration", summary)
                        if (
                            late is not None
                            and self._planner is not None
                            and _ask(self._planner.get_exploration_status, *late) == "active"
                        ):
                            self._cancel_drive()
                        self.exploration_active = False
                    break
                self.stop_event.wait(2.0)

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def begin_exploration(self) -> str:
        """Command the robot to move around and explore the area. Cancelled with end_exploration."""
        # Open (or re-stamp, on a same-tool takeover) the tool-stream before the
        # loop starts, so the movement hold is always carried by a live stream
        # and gets released whether exploration ends via `end_exploration` or
        # self-terminates (see `_exploration_loop`'s finally). Opening it first
        # also avoids a race where a fast-failing loop could `stop_tool` before
        # the stream exists.
        with self._goal_lock:
            self.start_tool("begin_exploration")
            try:
                started = self.explore()
            except Exception:
                self.stop_tool("begin_exploration")
                raise
        if not started:
            return "Exploration skill is already active. Use end_exploration to stop before starting again."
        return (
            "Exploration started. I will report coverage when it ends. Use end_exploration to stop."
        )

    @skill
    def end_exploration(self) -> str:
        """Cancel the exploration. The robot will stop moving and remain where it is."""
        stopped = self.stop_exploration()
        with self._goal_lock:
            if not self.exploration_active:
                self.stop_tool("begin_exploration")
        if stopped:
            return "Stopped exploration and cancelled its goal."
        else:
            return "Exploration skill was not active, so nothing was stopped."
