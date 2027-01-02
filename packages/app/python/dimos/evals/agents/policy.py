# Copyright 2026-2027 Dimensional Inc.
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

"""A trained LeRobot policy as an eval subject.

dimos evals run dimos.evals.suites.xarm_policy --tags mujoco --agent dimos.evals.agents.policy \
    --set policy_path=<checkpoint> --set 'joint_names=["arm/joint1", ..., "arm/drive_joint"]'
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
import json

from pydantic import Field

from dimos.core.coordination.blueprints import config_key
from dimos.evals.agents.rollout import (
    STATUS_FILE as STATUS_FILE,
    RolloutSubject,
    RolloutSubjectConfig,
)
from dimos.evals.environments.base import Environment
from dimos.evals.environments.live import LiveEnvironment
from dimos.evals.types import Trajectory
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModule

POLICY_MODULE = "le-robot-policy-module"
POLICY_INSTANCE = LeRobotPolicyModule.__name__
LAUNCH_TASK = "set by the eval for each case"


class PolicySubjectConfig(RolloutSubjectConfig):
    modules: tuple[str, ...] = (POLICY_MODULE,)
    policy_path: str = Field(min_length=1)
    joint_names: tuple[str, ...] = Field(min_length=1)
    fps: float | None = Field(default=None, gt=0)
    device: str | None = None
    robot_type: str | None = None
    image_width: int | None = Field(default=None, gt=0)
    image_height: int | None = Field(default=None, gt=0)


class PolicySubject(RolloutSubject):
    """The original LeRobot launch settings and environment, on the shared RPC client."""

    config: PolicySubjectConfig

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, LiveEnvironment):
            raise RuntimeError(f"{type(self).__name__} needs a live robot")
        super().preflight(environment)

    def _finish(self, trajectory: Trajectory) -> Trajectory:
        # Keep the existing LeRobot subject's rollout summary as its final answer.
        summary = replace(trajectory.steps[-1], source="agent", model_name=self.model_name)
        return replace(trajectory, steps=(*trajectory.steps[:-1], summary))

    @property
    def model_name(self) -> str:
        return self.config.policy_path

    def module_env(self) -> Mapping[str, str]:
        settings: dict[str, object | None] = {
            "POLICY_PATH": self.config.policy_path,
            "TASK": LAUNCH_TASK,
            "JOINT_NAMES": json.dumps(list(self.config.joint_names)),
            "FPS": self.config.fps,
            "DEVICE": self.config.device,
            "ROBOT_TYPE": self.config.robot_type,
            "IMAGE_WIDTH": self.config.image_width,
            "IMAGE_HEIGHT": self.config.image_height,
        }
        prefix = f"{config_key(POLICY_INSTANCE).upper()}__"
        return {prefix + name: str(value) for name, value in settings.items() if value is not None}
