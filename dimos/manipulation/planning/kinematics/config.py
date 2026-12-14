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

"""Configuration models for manipulation kinematics backends."""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import Field

from dimos.protocol.service.spec import BaseConfig


class JacobianKinematicsConfig(BaseConfig):
    """Configuration for the backend-agnostic Jacobian IK solver."""

    backend: Literal["jacobian"] = "jacobian"


class DrakeOptimizationKinematicsConfig(BaseConfig):
    """Configuration for the Drake mathematical-program IK solver."""

    backend: Literal["drake_optimization"] = "drake_optimization"


class PinkKinematicsConfig(BaseConfig):
    """Configuration for the Pink task/QP IK solver.

    Attributes:
        least_travel: Try every restart (``max_attempts``) instead of stopping at the first
            solution, and answer with the collision-free one that moves the joints least
            from the seed, so repeated targets give repeatable, short motions.
        travel_weights: Weight of each joint's travel for ``least_travel``, in a targeted
            group's joint order (e.g. shoulder joints cost more); None, or a group of
            another size, weighs every joint 1.
    """

    backend: Literal["pink"] = "pink"
    solver: str = "proxqp"
    dt: float = 0.05
    max_iterations: int = 200
    damping: float = 1e-8
    position_cost: float = 1.0
    orientation_cost: float = 1.0
    posture_cost: float = 1e-3
    joint_limit_posture_margin: float = Field(default=0.0, ge=0.0)
    lm_damping: float = 1e-6
    gain: float = 0.5
    safety_break: bool = True
    least_travel: bool = False
    travel_weights: list[float] | None = None


class MultiStartKinematicsConfig(BaseConfig):
    """Pink IK that answers with the least-travel solution of all its restarts.

    The same as ``PinkKinematicsConfig(least_travel=True)``, under its own backend name.
    """

    backend: Literal["multistart"] = "multistart"
    #: See ``PinkKinematicsConfig.travel_weights``.
    travel_weights: list[float] | None = None

    def pink(self) -> PinkKinematicsConfig:
        """The Pink settings this selects."""
        return PinkKinematicsConfig(least_travel=True, travel_weights=self.travel_weights)


ManipulationKinematicsConfig = Annotated[
    JacobianKinematicsConfig
    | DrakeOptimizationKinematicsConfig
    | PinkKinematicsConfig
    | MultiStartKinematicsConfig,
    Field(discriminator="backend"),
]


def kinematics_config_from_name(name: str) -> ManipulationKinematicsConfig:
    """Create a default kinematics config from the legacy backend name."""
    if name == "jacobian":
        return JacobianKinematicsConfig()
    if name == "drake_optimization":
        return DrakeOptimizationKinematicsConfig()
    if name == "pink":
        return PinkKinematicsConfig()
    if name == "multistart":
        return MultiStartKinematicsConfig()
    raise ValueError(
        f"Unknown kinematics solver: {name}. "
        "Available: ['jacobian', 'drake_optimization', 'pink', 'multistart']"
    )
