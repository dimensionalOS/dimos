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

"""A trained LeRobot policy as an eval subject.

dimos evals run dimos.evals.suites.mujoco_xarm_policy --agent dimos.evals.agents.policy \
    --set policy_path=outputs/pick/checkpoints/last/pretrained_model \
    --set 'joint_names=["arm/joint1", ..., "arm/gripper"]'

The environment launches ``LeRobotPolicyModule`` next to its robot, with the checkpoint from
this config. The subject takes the place of the operator who presses "start": it gives the
policy the case's instruction as its task, runs one rollout, and stops it. The case's own
grader scores what the robot did. There is no model call and no tool; the trajectory records
the rollout's status over time.

Loop for one case::

    runner      environment.preflight(subject)   takes subject.module_env()
                environment.start(modules)       launches dimos with those settings
    subject     connect to the policy module through the running dimos
                set_task(case instruction), then preflight_rollout until ready
                start_rollout, poll rollout_status until rollout_s, the case deadline,
                    or a policy error
                stop_rollout
    runner      environment.settle, then grade the recording
"""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING

from pydantic import Field

from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.imitation.policy.lerobot.module import RolloutControlSpec, RolloutStatus

if TYPE_CHECKING:
    from collections.abc import Mapping, Sequence

    from dimos.evals.environments.base import Environment
    from dimos.evals.types import RunningEnvironment, Trajectory

POLICY_MODULE = "le-robot-policy-module"
"""Registry name of the module the environment launches for this subject."""


class PolicySubjectConfig(SubjectConfig):
    """One checkpoint and how to run it for every case of a suite."""

    modules: tuple[str, ...] = (POLICY_MODULE,)
    # Instance name of the policy module in the running dimos, used to find it.
    instance_name: str = "LeRobotPolicyModule"

    # Passed to LeRobotPolicyModuleConfig. The task comes from each case, not from here.
    policy_path: str = Field(min_length=1)
    joint_names: tuple[str, ...] = Field(min_length=1)
    fps: float = Field(default=30.0, gt=0)
    device: str | None = None
    robot_type: str = ""
    image_width: int = Field(default=640, gt=0)
    image_height: int = Field(default=480, gt=0)

    # How long one rollout runs; None runs until the case deadline.
    rollout_s: float | None = Field(default=None, gt=0)
    # Loading a checkpoint can download weights; preflight retries until this runs out.
    ready_timeout_s: float = Field(default=300.0, gt=0)
    poll_s: float = Field(default=0.5, gt=0)


class PolicySubject(EvalSubject):
    """Run one LeRobot policy rollout per case, on the environment's robot."""

    config: PolicySubjectConfig

    def preflight(self, environment: Environment) -> None:
        """Raise unless the environment has a live robot this subject can add its module to."""
        raise NotImplementedError

    def module_env(self) -> Mapping[str, str]:
        """``LEROBOTPOLICYMODULE__*`` settings for the launched module, from this config."""
        raise NotImplementedError

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        """Roll the policy out once with ``inputs`` as its task, then stop it."""
        raise NotImplementedError

    def _connect(self, deadline: float) -> RolloutControlSpec:
        """The policy module's rollout controls, found in the running dimos by instance name."""
        raise NotImplementedError

    def _prepare(self, policy: RolloutControlSpec, task: str, deadline: float) -> RolloutStatus:
        """Set the task and repeat preflight until the policy and its observations are ready."""
        raise NotImplementedError

    def _roll_out(self, policy: RolloutControlSpec, deadline: float) -> list[RolloutStatus]:
        """Start, poll the status every ``poll_s`` until the end, and always stop."""
        raise NotImplementedError

    def _trajectory(self, inputs: str, statuses: Sequence[RolloutStatus]) -> Trajectory:
        """The rollout as an ATIF trajectory: the task, then one step per status change."""
        raise NotImplementedError
