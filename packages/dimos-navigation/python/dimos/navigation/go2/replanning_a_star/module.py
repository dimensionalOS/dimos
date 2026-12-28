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
from typing import Any

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.msgs.raw.std_msgs.String import String
from dimos.navigation.base import NavigationInterface, NavigationState
from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class ReplanningAStarPlannerConfig(ModuleConfig):
    robot_width: float = Field(default_factory=lambda m: m["g"].robot_width)
    robot_rotation_diameter: float = Field(default_factory=lambda m: m["g"].robot_rotation_diameter)
    nerf_speed: float = 1.0


class ReplanningAStarPlanner(Module, NavigationInterface):
    config: ReplanningAStarPlannerConfig

    odom: In[PoseStamped]  # TODO: Use TF.
    odometry: In[Odometry]
    global_costmap: In[OccupancyGrid]
    goal_request: In[PoseStamped]
    clicked_point: In[PointStamped]
    target: In[PoseStamped]
    stop_movement: In[Bool]

    goal_reached: Out[Bool]
    navigation_state: Out[String]  # TODO: set it
    nav_cmd_vel: Out[Twist]
    path: Out[Path]
    navigation_costmap: Out[OccupancyGrid]

    _planner: GlobalPlanner

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._planner = GlobalPlanner(
            robot_width=self.config.robot_width,
            robot_rotation_diameter=self.config.robot_rotation_diameter,
            nerf_speed=self.config.nerf_speed,
            simulation=bool(self.config.g.simulation),
        )

    @rpc
    def start(self) -> None:
        super().start()

        self.register_disposable(Disposable(self.odom.subscribe(self._planner.handle_odom)))
        self.register_disposable(
            Disposable(
                self.odometry.subscribe(
                    lambda msg: self._planner.handle_odom(msg.to_pose_stamped())
                )
            )
        )
        self.register_disposable(
            Disposable(self.global_costmap.subscribe(self._planner.handle_global_costmap))
        )
        if self.stop_movement.transport is not None:
            self.register_disposable(
                Disposable(self.stop_movement.subscribe(self._on_stop_movement))
            )

        self.register_disposable(self._planner.path.subscribe(self.path.publish))

        self.register_disposable(self._planner.cmd_vel.subscribe(self._publish_velocity))

        self.register_disposable(self._planner.goal_reached.subscribe(self.goal_reached.publish))

        if "DEBUG_NAVIGATION" in os.environ:
            self.register_disposable(
                self._planner.navigation_costmap.subscribe(self.navigation_costmap.publish)
            )

        self._planner.start()

        # A subscription can deliver a goal immediately, including its failure.
        self.register_disposable(
            Disposable(self.goal_request.subscribe(self._planner.handle_goal_request))
        )
        self.register_disposable(
            Disposable(self.target.subscribe(self._planner.handle_goal_request))
        )

        self.register_disposable(
            Disposable(
                self.clicked_point.subscribe(
                    lambda pt: self._planner.handle_goal_request(pt.to_pose_stamped())
                )
            )
        )

    @rpc
    def stop(self) -> None:
        self._planner.stop()

        super().stop()

    def _publish_velocity(self, command: Twist) -> None:
        self.nav_cmd_vel.publish(
            command, cancelled=lambda: not self._planner.is_current_command(command)
        )

    def _on_stop_movement(self, msg: Bool) -> None:
        if msg.data:
            self.cancel_goal(
                reason="stop_movement: external stop requested (teleop or manual stop)"
            )

    @rpc
    def set_goal(self, goal: PoseStamped) -> bool:
        self._planner.handle_goal_request(goal)
        return True

    @rpc
    def exploration_generation(self) -> int:
        return self._planner.cancel_generation

    @rpc
    def set_exploration_goal(self, goal: PoseStamped, generation: int) -> int | None:
        goal_id = self._planner.handle_goal_request(goal, generation=generation)
        return goal_id if generation == self._planner.cancel_generation else None

    @rpc
    def get_exploration_status(self, goal_id: int, generation: int) -> str:
        return self._planner.get_exploration_status(goal_id, generation)

    @rpc
    def get_state(self) -> NavigationState:
        return self._planner.get_state()

    @rpc
    def is_goal_reached(self) -> bool:
        return self._planner.is_goal_reached()

    @rpc
    def is_goal_cancelled(self) -> bool:
        return self._planner.is_goal_cancelled()

    @rpc
    def get_goal_cancel_reason(self) -> str | None:
        return self._planner.get_goal_cancel_reason()

    @rpc
    def cancel_goal(self, reason: str = "cancel_goal RPC: cancellation requested") -> bool:
        self._planner.cancel_goal(reason=reason)
        return True

    @rpc
    def set_replanning_enabled(self, enabled: bool) -> None:
        self._planner.set_replanning_enabled(enabled)

    @rpc
    def set_safe_goal_clearance(self, clearance: float) -> None:
        self._planner.set_safe_goal_clearance(clearance)

    @rpc
    def reset_safe_goal_clearance(self) -> None:
        self._planner.reset_safe_goal_clearance()
