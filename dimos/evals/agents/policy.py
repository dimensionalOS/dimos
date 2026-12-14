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

dimos evals run dimos.evals.suites.xarm_policy --tags mujoco --agent dimos.evals.agents.policy \
    --set policy_path=outputs/pick/checkpoints/last/pretrained_model \
    --set 'joint_names=["arm/joint1", ..., "arm/drive_joint"]'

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

from datetime import datetime, timezone
from importlib.metadata import version
import json
from pathlib import Path
import time
from typing import TYPE_CHECKING

from pydantic import Field

from dimos.core.coordination.blueprints import config_key
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.types import (
    AgentInfo,
    EndedBy,
    FinalMetrics,
    RunExtra,
    Step,
    Trajectory,
)
from dimos.imitation.policy.lerobot.module import RolloutControlSpec, RolloutStatus

if TYPE_CHECKING:
    from collections.abc import Mapping, Sequence

    from dimos.evals.environments.base import Environment
    from dimos.evals.types import RunningEnvironment
    from dimos.porcelain.dimos import Dimos

Polled = tuple[float, RolloutStatus]
"""A rollout status and the wall-clock time (epoch seconds) it was read."""

POLICY_MODULE = "le-robot-policy-module"
"""Registry name of the module the environment launches for this subject."""

LAUNCH_TASK = "set by the eval for each case"
"""The module needs a task to start; ``set_task`` replaces it before every rollout."""

STATUS_FILE = "rollout_status.jsonl"
"""Every polled status of the case's rollout, one JSON object per line, in the case dir."""


class PolicySubjectConfig(SubjectConfig):
    """One checkpoint and how to run it for every case of a suite."""

    modules: tuple[str, ...] = (POLICY_MODULE,)
    # Instance name of the policy module in the running dimos, used to find and configure it.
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
        from dimos.evals.environments.live import LiveEnvironment

        if not isinstance(environment, LiveEnvironment) or not environment.has_robot:
            raise RuntimeError(
                f"{type(self).__name__} needs a live robot; "
                f"{type(environment).__name__} does not launch one"
            )

    def module_env(self) -> Mapping[str, str]:
        """``LEROBOTPOLICYMODULE__*`` settings for the launched module, from this config."""
        prefix = f"{config_key(self.config.instance_name).upper()}__"
        settings = {
            "POLICY_PATH": self.config.policy_path,
            "TASK": LAUNCH_TASK,
            "JOINT_NAMES": json.dumps(list(self.config.joint_names)),
            "FPS": str(self.config.fps),
            "ROBOT_TYPE": self.config.robot_type,
            "IMAGE_WIDTH": str(self.config.image_width),
            "IMAGE_HEIGHT": str(self.config.image_height),
        }
        if self.config.device is not None:
            settings["DEVICE"] = self.config.device
        return {prefix + name: value for name, value in settings.items()}

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        """Roll the policy out once with ``inputs`` as its task, then stop it."""
        deadline = time.monotonic() + timeout_s
        statuses: list[Polled] = []
        app: Dimos | None = None
        try:
            app, policy = self._connect(deadline)
            ready = self._prepare(policy, inputs, deadline)
            statuses.append((time.time(), ready))
            if not (ready["policy_ready"] and ready["observations_ready"]):
                error = ready["last_error"] or "policy preflight did not pass in time"
                return self._trajectory(inputs, statuses, "error", error=error)
            statuses.extend(self._roll_out(policy, deadline))
        except Exception as exc:
            return self._trajectory(inputs, statuses, "error", error=f"{type(exc).__name__}: {exc}")
        finally:
            if app is not None:
                app.stop()  # closes this client only; the launched dimos keeps running
            run_dir.mkdir(parents=True, exist_ok=True)
            (run_dir / STATUS_FILE).write_text(
                "".join(json.dumps({"time": t, **s}) + "\n" for t, s in statuses)
            )

        # stop_rollout may clear an error the rollout ended with, so look at every status.
        errors = [s["last_error"] for _, s in statuses if s["last_error"]]
        if errors:
            return self._trajectory(inputs, statuses, "error", error=errors[-1])
        ended_by: EndedBy = "timeout" if time.monotonic() >= deadline else "answer"
        return self._trajectory(inputs, statuses, ended_by)

    def _connect(self, deadline: float) -> tuple[Dimos, RolloutControlSpec]:
        """A client of the running dimos and the policy module's rollout controls in it."""
        from dimos.porcelain.dimos import Dimos

        last_error: Exception | None = None
        while time.monotonic() < deadline:
            app = None
            try:
                app = Dimos.connect(timeout=min(5.0, max(0.1, deadline - time.monotonic())))
                policy = app.find_module_by_spec(
                    RolloutControlSpec, instance_name=self.config.instance_name
                )
                return app, policy
            except (RuntimeError, LookupError) as exc:
                if app is not None:
                    app.stop()
                last_error = exc
                time.sleep(self.config.poll_s)
        raise TimeoutError(
            f"no policy module {self.config.instance_name!r} in the running dimos: {last_error}"
        )

    def _prepare(self, policy: RolloutControlSpec, task: str, deadline: float) -> RolloutStatus:
        """Set the task and repeat preflight until the policy and its observations are ready."""
        status = policy.set_task(task)
        if status["last_error"]:
            return status
        ready_by = min(deadline, time.monotonic() + self.config.ready_timeout_s)
        while True:
            status = policy.preflight_rollout()
            if status["policy_ready"] and status["observations_ready"]:
                return status
            if time.monotonic() + self.config.poll_s >= ready_by:
                return status
            time.sleep(self.config.poll_s)

    def _roll_out(self, policy: RolloutControlSpec, deadline: float) -> list[Polled]:
        """Start, poll the status every ``poll_s`` until the end, and always stop.

        Keeps a status only when it differs from the one before."""
        end = deadline
        if self.config.rollout_s is not None:
            end = min(deadline, time.monotonic() + self.config.rollout_s)
        statuses: list[Polled] = [(time.time(), policy.start_rollout())]

        def keep(status: RolloutStatus) -> None:
            if status != statuses[-1][1]:
                statuses.append((time.time(), status))

        try:
            if not statuses[-1][1]["active"]:
                return statuses
            while time.monotonic() < end:
                time.sleep(min(self.config.poll_s, max(0.0, end - time.monotonic())))
                status = policy.rollout_status()
                keep(status)
                if not status["active"]:
                    return statuses
        finally:
            keep(policy.stop_rollout())
        return statuses

    def _trajectory(
        self,
        inputs: str,
        statuses: Sequence[Polled],
        ended_by: EndedBy,
        *,
        error: str = "",
    ) -> Trajectory:
        """The rollout as an ATIF trajectory: the task, then one step per status change."""
        now = _iso(time.time())
        steps = [Step(step_id=1, timestamp=now, source="user", message=inputs)]
        for t, status in statuses:
            steps.append(
                Step(
                    step_id=len(steps) + 1,
                    timestamp=_iso(t),
                    source="system",
                    message=json.dumps(status),
                )
            )
        chunks = max((s["chunks_accepted"] for _, s in statuses), default=0)
        summary = f"rollout ended ({ended_by}) after {chunks} action chunks"
        steps.append(
            Step(
                step_id=len(steps) + 1,
                timestamp=now,
                source="agent",
                message=f"{summary}: {error}" if error else summary,
                model_name=self.config.policy_path,
            )
        )
        return Trajectory(
            agent=AgentInfo(
                name=type(self).__name__,
                version=version("dimos"),
                model_name=self.config.policy_path,
            ),
            steps=tuple(steps),
            final_metrics=FinalMetrics(
                total_prompt_tokens=0,
                total_completion_tokens=0,
                total_cached_tokens=0,
                total_cost_usd=0.0,
                total_steps=len(steps),
            ),
            extra=RunExtra(ended_by=ended_by, error=error),
        )


def _iso(epoch: float) -> str:
    return datetime.fromtimestamp(epoch, tz=timezone.utc).isoformat()
