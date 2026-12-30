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

"""Rust multi-level surface path planner."""

from __future__ import annotations

import math
import threading
from typing import Any

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.LineSegments3D import LineSegments3D
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation import spec


class MLSPlannerNativeConfig(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-navigation/crates/dimos-mls-planner"
    executable: str = "result/bin/mls_planner"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-mls-planner"
    stdin_config: bool = True

    world_frame: str = "odom"
    # Frame whose tf pose in the world frame is the planning start.
    base_frame: str = "base_link"
    voxel_size: float = 0.08
    robot_height: float = 0.3
    # Height of base_frame above the ground while standing. Subtracted from
    # the start pose z before snapping to a surface.
    start_z_offset_m: float = 0.0
    max_overhead_m: float = 2.0

    surface_closing_radius: float = 0.3
    node_spacing_m: float = 1.0
    wall_clearance_m: float = 0.1
    wall_buffer_m: float = 0.75
    wall_buffer_weight: float = 100.0
    step_threshold_m: float = 0.16
    step_penalty_weight: float = 4.0
    goal_tolerance: float = 0.3
    goal_z_tolerance: float = 0.5
    # Heading error in radians under which a goal with a heading counts as reached.
    goal_yaw_tolerance: float = 0.25
    # Seconds a goal may go without a safe path before the planner aborts it.
    blocked_timeout_s: float = 2.0
    # Seconds a followed goal may go without the robot moving before it is aborted.
    progress_timeout_s: float = 10.0
    # Ground-plane meters the robot must move within the progress timeout window.
    progress_min_m: float = 0.2
    viz_publish_hz: float = 2.0
    # The surface and edge viz publish by square cells of this edge, only the
    # changed ones each tick, plus this many unchanged ones round robin.
    viz_cell_m: float = 4.0
    viz_sweep_cells: int = 32
    # Worker threads for parallel planner work.
    worker_threads: int = 4


class MLSPlannerNative(NativeModule, spec.GlobalPlanner):
    """Rust-backed MLS planner.

    Feed either global_map, which rebuilds fully per message, or the local_map
    plus region_bounds pair from RayTracingVoxelMap for incremental updates.
    Callers drive it through the go_to and stop_navigation RPCs.
    """

    config: MLSPlannerNativeConfig

    global_map: In[PointCloud2]
    local_map: In[PointCloud2]
    region_bounds: In[PoseStamped]
    # A seeded map's regions as RayTracingVoxelMap lands them, applied through
    # the region pipeline between live updates. Live updates keep priority.
    seed_map: In[PointCloud2]
    seed_bounds: In[PoseStamped]
    goal: In[PoseStamped]
    tf: In[TFMessage]

    path: Out[Path]
    nav_status: Out[GoalStatus]
    surface_map: Out[PointCloud2]
    nodes: Out[PointCloud2]
    node_edges: Out[LineSegments3D]

    @rpc
    def stop(self) -> None:
        # A planner that was never deployed has no goal transport to cancel on.
        if self.goal.transport is not None:
            self.stop_navigation()
        super().stop()

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._goal_lock = threading.Lock()
        self._last_goal_ns = -1

    def _goal_time(self) -> float:
        # IDs are the serialized (sec, nsec), including while physics is paused.
        if not self.clock.simulated:
            return self.time()
        ns = max(round(self.time() * 1e9), self._last_goal_ns + 1)
        stamp = ns / 1e9
        # Timestamped.ros_timestamp truncates the fractional part of a float.
        while True:
            sec = int(stamp)
            encoded = sec * 1_000_000_000 + int((stamp - sec) * 1e9)
            if encoded >= ns:
                self._last_goal_ns = encoded
                return stamp
            stamp = math.nextafter(stamp, math.inf)

    @rpc
    def go_to(self, pose: PoseStamped, face_heading: bool = False) -> Time:
        """Start driving to a pose and return the goal's stamp at once.

        Replaces any goal under way. The robot ends facing whichever way it arrives, unless
        `face_heading` is set, when it turns to the pose's orientation there. An empty frame
        is the world frame. `nav_status` reports carry the stamp in `goal_id.stamp`, and a
        report with a status other than PENDING or ACTIVE says the goal is over.
        """
        orientation = pose.orientation if face_heading else spec.NO_HEADING
        with self._goal_lock:
            goal = PoseStamped(
                ts=self._goal_time(),
                frame_id=pose.frame_id,
                position=pose.position,
                orientation=orientation,
            )
            self.goal.transport.publish(goal)
            return Time(*goal.ros_timestamp())

    @rpc
    def stop_navigation(self) -> None:
        """Cancel the current goal, whoever sent it, and return at once."""
        with self._goal_lock:
            self.goal.transport.publish(
                spec.cancel_goal(frame_id=self.config.world_frame, ts=self._goal_time())
            )
