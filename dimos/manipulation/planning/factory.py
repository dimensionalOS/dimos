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

"""Factory functions for manipulation planning components."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Literal, TypeAlias, get_args

from dimos.manipulation.planning.kinematics.config import (
    DrakeOptimizationKinematicsConfig,
    JacobianKinematicsConfig,
    ManipulationKinematicsConfig,
    MultiStartKinematicsConfig,
    PinkKinematicsConfig,
    kinematics_config_from_name,
)
from dimos.manipulation.planning.planners.config import (
    ManipulationPlannerConfig,
    RRTConnectPlannerConfig,
)
from dimos.manipulation.planning.planners.roboplan_config import RoboPlanPlannerConfig
from dimos.manipulation.planning.spec.protocols import (
    PlannerSpec,
    TrajectoryParametrizerSpec,
)
from dimos.manipulation.planning.trajectory_generator.config import (
    RoboPlanTOPPRAParametrizationConfig,
    SimpleTrapezoidParametrizationConfig,
    TrajectoryParametrizationConfig,
)
from dimos.manipulation.visualization.config import (
    ManipulationVisualizationConfig,
    NoManipulationVisualizationConfig,
)

if TYPE_CHECKING:
    from dimos.manipulation.planning.backends.motion_backend import MotionBackend
    from dimos.manipulation.planning.spec.protocols import (
        KinematicsSpec,
        WorldSpec,
    )


WorldBackend: TypeAlias = Literal["drake", "roboplan"]
KinematicsName: TypeAlias = Literal["jacobian", "drake_optimization", "pink"]

SUPPORTED_WORLD_BACKENDS = get_args(WorldBackend)

_ROBOPLAN_PLANNER_REQUIRES_ROBOPLAN_WORLD = (
    'planner.backend="roboplan" requires world_backend="roboplan"'
)

DEFAULT_KINEMATICS_NAME: KinematicsName = "pink"


def create_motion_backend(
    world_backend: WorldBackend,
    world_frame: str,
    planner: ManipulationPlannerConfig,
    kinematics: ManipulationKinematicsConfig,
    trajectory_parametrization: TrajectoryParametrizationConfig | None,
    planning_timeout: float,
) -> MotionBackend:
    """Build the motion backend for the chosen world; raise if it cannot use these settings.

    Args:
        world_backend: "roboplan" or "drake".
        world_frame: Frame that link poses carry and pose targets must be in.
        planner: Joint planner settings. RoboPlan plans only with "roboplan",
            Drake only with "rrt_connect".
        kinematics: IK solver settings. RoboPlan solves IK only with "pink" (or
            "multistart", Pink keeping its least-travel solution).
        trajectory_parametrization: How plans are timed. None uses the world's
            default; Drake times only with "simple_trapezoid".
        planning_timeout: Longest a joint-space plan may search, in seconds.
    """
    # The backends import this module, and importing one loads RoboPlan or Drake.
    if world_backend == "roboplan":
        from dimos.manipulation.planning.backends.roboplan import RoboPlanBackend

        if not isinstance(planner, RoboPlanPlannerConfig):
            raise ValueError(
                f'world_backend="roboplan" plans only with planner.backend="roboplan", '
                f'not "{planner.backend}"'
            )
        if not isinstance(kinematics, PinkKinematicsConfig | MultiStartKinematicsConfig):
            raise ValueError(
                f'world_backend="roboplan" solves IK only with kinematics.backend="pink" or '
                f'"multistart", not "{kinematics.backend}"'
            )
        pink = (
            kinematics.pink() if isinstance(kinematics, MultiStartKinematicsConfig) else kinematics
        )
        return RoboPlanBackend(
            world_frame, planner, pink, trajectory_parametrization, planning_timeout
        )
    if world_backend == "drake":
        from dimos.manipulation.planning.backends.drake import DrakeBackend

        if not isinstance(planner, RRTConnectPlannerConfig):
            raise ValueError(
                f'world_backend="drake" plans only with planner.backend="rrt_connect", '
                f'not "{planner.backend}"'
            )
        if trajectory_parametrization is not None and not isinstance(
            trajectory_parametrization, SimpleTrapezoidParametrizationConfig
        ):
            raise ValueError(
                'world_backend="drake" times plans only with '
                'trajectory_parametrization.backend="simple_trapezoid", '
                f'not "{trajectory_parametrization.backend}"'
            )
        return DrakeBackend(
            world_frame, planner, kinematics, trajectory_parametrization, planning_timeout
        )
    raise ValueError(
        f"Unknown backend: {world_backend}. Available: {list(SUPPORTED_WORLD_BACKENDS)}"
    )


def create_trajectory_parametrizer(
    config: TrajectoryParametrizationConfig,
    *,
    world_backend: str,
) -> TrajectoryParametrizerSpec:
    """Construct the one startup-selected path parametrizer."""
    if config.backend == "roboplan_toppra" and world_backend != "roboplan":
        raise ValueError(
            'trajectory_parametrization.backend="roboplan_toppra" requires world_backend="roboplan"'
        )
    if isinstance(config, SimpleTrapezoidParametrizationConfig):
        from dimos.manipulation.planning.trajectory_generator.simple_parametrizer import (
            SimpleTrapezoidParametrizer,
        )

        return SimpleTrapezoidParametrizer(config)
    if isinstance(config, RoboPlanTOPPRAParametrizationConfig):
        from dimos.manipulation.planning.trajectory_generator.roboplan_toppra_parametrizer import (
            RoboPlanTOPPRAParametrizer,
        )

        return RoboPlanTOPPRAParametrizer(config)
    raise TypeError(f"Unsupported trajectory parametrization config: {type(config).__name__}")


def create_world(
    backend: str = "roboplan",
    visualization: ManipulationVisualizationConfig | None = None,
    **kwargs: Any,
) -> WorldSpec:
    """Create a world instance for the selected planning backend."""
    visualization = visualization or NoManipulationVisualizationConfig()
    enable_viz = visualization.requires_world_visualization

    if backend == "drake":
        from dimos.manipulation.planning.world.drake_world import DrakeWorld

        return DrakeWorld(enable_viz=enable_viz, **kwargs)
    if backend == "roboplan":
        from dimos.manipulation.planning.world.roboplan_world import RoboPlanWorld

        return RoboPlanWorld(enable_viz=enable_viz, **kwargs)

    raise ValueError(f"Unknown backend: {backend}. Available: {list(SUPPORTED_WORLD_BACKENDS)}")


def create_kinematics(
    name: str = DEFAULT_KINEMATICS_NAME,
    config: ManipulationKinematicsConfig | None = None,
    **kwargs: Any,
) -> KinematicsSpec:
    """Create IK solver from a backend name or typed kinematics config."""
    if config is None:
        config = kinematics_config_from_name(name)

    if isinstance(config, JacobianKinematicsConfig):
        from dimos.manipulation.planning.kinematics.jacobian_ik import JacobianIK

        return JacobianIK(**kwargs)
    elif isinstance(config, DrakeOptimizationKinematicsConfig):
        from dimos.manipulation.planning.kinematics.drake_optimization_ik import (
            DrakeOptimizationIK,
        )

        return DrakeOptimizationIK(**kwargs)
    elif isinstance(config, PinkKinematicsConfig):
        from dimos.manipulation.planning.kinematics.pink_ik import PinkIK

        return PinkIK(config, **kwargs)
    elif isinstance(config, MultiStartKinematicsConfig):
        from dimos.manipulation.planning.kinematics.pink_ik import PinkIK

        return PinkIK(config.pink(), **kwargs)
    else:
        raise TypeError(f"Unsupported kinematics config: {type(config).__name__}")


def create_planner(
    config: ManipulationPlannerConfig,
    world: WorldSpec | None = None,
    world_backend: str | None = None,
    **kwargs: Any,
) -> PlannerSpec:
    """Create a motion planner from its typed backend configuration.

    RoboPlan-native planning is scene/backend-coupled, so its planner is bound to
    the supplied RoboPlan world.
    """
    if config.backend == "rrt_connect":
        from dimos.manipulation.planning.planners.rrt_planner import RRTConnectPlanner

        return RRTConnectPlanner(**kwargs)
    if config.backend == "roboplan":
        if world_backend != "roboplan" or world is None:
            raise ValueError(_ROBOPLAN_PLANNER_REQUIRES_ROBOPLAN_WORLD)
        from dimos.manipulation.planning.planners.roboplan_planner import RoboPlanPlanner

        return RoboPlanPlanner(world, config)

    raise TypeError(f"Unsupported planner config: {type(config).__name__}")
