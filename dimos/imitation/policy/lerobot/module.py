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

"""Host contract for isolated LeRobot policy rollout."""

from __future__ import annotations

from pathlib import Path
from typing import Literal, Protocol, Self, TypedDict

from pydantic import Field, field_validator, model_validator

from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryCancellationResult,
    TrajectoryExecutionResult,
)
from dimos.core.core import rpc
from dimos.core.stream import In
from dimos.experimental.isolated_python.module import (
    IsolatedPythonModule,
    IsolatedPythonModuleConfig,
)
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.spec.utils import Spec
from dimos.teleop.webxr.controller_types import BUTTON_ALIASES, Buttons


class PolicyControlSpec(Spec, Protocol):
    """Coordinator operations used by policy rollout."""

    def execute_trajectory(
        self, trajectory: JointTrajectory, *, advance_first_tick: bool = False
    ) -> TrajectoryExecutionResult: ...

    def cancel_trajectory(self) -> TrajectoryCancellationResult: ...

    def list_tasks(self) -> list[str]: ...


class RolloutStatus(TypedDict):
    """Operator-facing state of the configured policy rollout."""

    active: bool
    policy_path: str
    task: str
    device: str | None
    policy_ready: bool
    observations_ready: bool
    chunks_accepted: int
    last_error: str | None


class RolloutControlSpec(Spec, Protocol):
    """The existing policy's operator controls, discoverable by attached clients."""

    def preflight_rollout(self) -> RolloutStatus: ...
    def start_rollout(self) -> RolloutStatus: ...
    def stop_rollout(self) -> RolloutStatus: ...
    def rollout_status(self) -> RolloutStatus: ...


ImagePort = Literal["color_image", "left_wrist_image", "right_wrist_image", "overhead_image"]


class LeRobotPolicyModuleConfig(IsolatedPythonModuleConfig):
    """Configuration for one checkpoint shared with the isolated runtime."""

    policy_path: str = Field(min_length=1)
    task: str = Field(min_length=1)
    device: str | None = None
    joint_names: list[str] = Field(min_length=1)
    fps: float = Field(default=30.0, gt=0)
    temporal_ensemble_coeff: float | None = Field(
        default=None,
        ge=0,
        allow_inf_nan=False,
        description="Override the ACT checkpoint temporal ensemble coefficient (one action per inference).",
    )
    robot_type: str = ""
    image_features: dict[ImagePort, str] = Field(
        default_factory=lambda: {"color_image": "observation.images.wrist"}, min_length=1
    )
    image_width: int = Field(default=640, gt=0)
    image_height: int = Field(default=480, gt=0)
    max_observation_age_s: float = Field(default=0.5, gt=0)
    rollout_button: str = "A"
    stop_buttons: list[str] = Field(default_factory=list)
    auto_preflight_on_button: bool = False

    @field_validator("policy_path")
    @classmethod
    def policy_path_must_not_be_blank(cls, policy_path: str) -> str:
        if not policy_path.strip():
            raise ValueError("policy_path must not be blank")
        path = Path(policy_path).expanduser()
        return str(path.resolve()) if path.exists() else policy_path

    @field_validator("joint_names")
    @classmethod
    def joint_names_must_be_unique(cls, joint_names: list[str]) -> list[str]:
        if len(set(joint_names)) != len(joint_names):
            raise ValueError("joint_names must not contain duplicates")
        return joint_names

    @field_validator("image_features")
    @classmethod
    def image_features_must_be_unique(cls, features: dict[ImagePort, str]) -> dict[ImagePort, str]:
        prefix = "observation.images."
        if any(
            not key.startswith(prefix) or not key[len(prefix) :].strip()
            for key in features.values()
        ):
            raise ValueError(
                "camera feature names must start with observation.images. and name a camera"
            )
        if len(set(features.values())) != len(features):
            raise ValueError("camera feature names must not contain duplicates")
        return features

    @field_validator("rollout_button")
    @classmethod
    def rollout_button_must_be_digital(cls, name: str) -> str:
        if BUTTON_ALIASES.get(name, name) not in Buttons.BITS:
            raise ValueError(f"unknown Quest button {name!r}")
        return name

    @field_validator("stop_buttons")
    @classmethod
    def stop_buttons_must_be_digital(cls, names: list[str]) -> list[str]:
        for name in names:
            cls.rollout_button_must_be_digital(name)
        return names

    @model_validator(mode="after")
    def rollout_and_stop_buttons_must_be_distinct(self) -> Self:
        rollout = BUTTON_ALIASES.get(self.rollout_button, self.rollout_button)
        if any(BUTTON_ALIASES.get(name, name) == rollout for name in self.stop_buttons):
            raise ValueError("stop_buttons must not contain the rollout_button")
        return self


class LeRobotPolicyModule(IsolatedPythonModule):
    """Convert live image and joint-state observations into joint targets."""

    project_dir = "native/python/lerobot"
    implementation = "dimos_lerobot.runtime:LeRobotPolicyRuntime"
    config: LeRobotPolicyModuleConfig

    color_image: In[Image]
    left_wrist_image: In[Image]
    right_wrist_image: In[Image]
    overhead_image: In[Image]
    coordinator_joint_state: In[JointState]
    button_pressed: In[Buttons]
    teleop_buttons: In[Buttons]

    _control: PolicyControlSpec

    @rpc
    def preflight_rollout(self) -> RolloutStatus:
        """Load and validate the policy and live inputs without moving the robot."""
        raise NotImplementedError

    @rpc
    def start_rollout(self) -> RolloutStatus:
        """Start the configured policy until explicitly stopped or it fails."""
        raise NotImplementedError

    @rpc
    def stop_rollout(self) -> RolloutStatus:
        """Stop rollout publication and clear the policy action queue."""
        raise NotImplementedError

    @rpc
    def rollout_status(self) -> RolloutStatus:
        """Return the lifecycle and observation state of the configured policy."""
        raise NotImplementedError
