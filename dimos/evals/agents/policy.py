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
    --set policy_path=<checkpoint> --set 'joint_names=["arm/joint1", ..., "arm/drive_joint"]'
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
from dimos.evals.environments.live import LiveEnvironment
from dimos.evals.types import (
    AgentInfo,
    EndedBy,
    FinalMetrics,
    RunExtra,
    Step,
    Trajectory,
)
from dimos.imitation.policy.lerobot.module import (
    LeRobotPolicyModule,
    RolloutControlSpec,
    RolloutStatus,
)

if TYPE_CHECKING:
    from collections.abc import Mapping, Sequence

    from dimos.evals.environments.base import Environment
    from dimos.evals.types import RunningEnvironment
    from dimos.porcelain.dimos import Dimos

Polled = tuple[float, RolloutStatus]

POLICY_MODULE = "le-robot-policy-module"
POLICY_INSTANCE = LeRobotPolicyModule.__name__
LAUNCH_TASK = "set by the eval for each case"
STATUS_FILE = "rollout_status.jsonl"


class PolicySubjectConfig(SubjectConfig):
    modules: tuple[str, ...] = (POLICY_MODULE,)
    policy_path: str = Field(min_length=1)
    joint_names: tuple[str, ...] = Field(min_length=1)
    # None keeps the module's own value.
    fps: float | None = Field(default=None, gt=0)
    device: str | None = None
    robot_type: str | None = None
    image_width: int | None = Field(default=None, gt=0)
    image_height: int | None = Field(default=None, gt=0)
    rollout_s: float | None = Field(default=None, gt=0)
    ready_timeout_s: float = Field(default=300.0, gt=0)
    poll_s: float = Field(default=0.5, gt=0)


class PolicySubject(EvalSubject):
    config: PolicySubjectConfig

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, LiveEnvironment) or not environment.has_robot:
            raise RuntimeError(
                f"{type(self).__name__} needs a live robot; "
                f"{type(environment).__name__} does not launch one"
            )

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

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        """Setup has ``ready_timeout_s``; the case's ``timeout_s`` is all for the rollout."""
        started = time.time()
        statuses: list[Polled] = []
        app: Dimos | None = None

        def ended(ended_by: EndedBy, error: str = "") -> Trajectory:
            return self._trajectory(inputs, started, statuses, ended_by, error=error)

        try:
            ready_by = time.monotonic() + self.config.ready_timeout_s
            app, policy = self._connect(ready_by)
            ready = self._prepare(policy, inputs, ready_by)
            statuses.append((time.time(), ready))
            if not (ready["policy_ready"] and ready["observations_ready"]):
                return ended(
                    "error", ready["last_error"] or "policy preflight did not pass in time"
                )
            deadline = time.monotonic() + timeout_s
            self._roll_out(policy, deadline, statuses)
        except Exception as exc:
            # Any failure here is the case's result, not a crash of the whole suite.
            return ended("error", f"{type(exc).__name__}: {exc}")
        finally:
            if app is not None:
                app.stop()
            run_dir.mkdir(parents=True, exist_ok=True)
            (run_dir / STATUS_FILE).write_text(
                "".join(json.dumps({"time": t, **s}) + "\n" for t, s in statuses)
            )

        # An error while the rollout is still active is a slow stop, not a failed rollout.
        errors = [s["last_error"] for _, s in statuses if s["last_error"] and not s["active"]]
        if errors:
            return ended("error", errors[-1])
        return ended("timeout" if time.monotonic() >= deadline else "answer")

    def _connect(self, ready_by: float) -> tuple[Dimos, RolloutControlSpec]:
        from dimos.porcelain.dimos import Dimos

        last_error: Exception | None = None
        while time.monotonic() < ready_by:
            app = None
            try:
                app = Dimos.connect(timeout=min(5.0, max(0.1, ready_by - time.monotonic())))
                policy = app.find_module_by_spec(RolloutControlSpec, instance_name=POLICY_INSTANCE)
                return app, policy
            except (RuntimeError, LookupError, TimeoutError) as exc:
                if app is not None:
                    app.stop()
                last_error = exc
                time.sleep(self.config.poll_s)
        raise TimeoutError(f"no {POLICY_INSTANCE} in the running dimos: {last_error}")

    def _prepare(self, policy: RolloutControlSpec, task: str, ready_by: float) -> RolloutStatus:
        status = policy.set_task(task)
        if status["last_error"]:
            return status
        check = preflight = policy.preflight_rollout
        while True:
            try:
                status = check()
            except TimeoutError:
                # The checkpoint is still loading in the module; wait for it, do not load it twice.
                check = policy.rollout_status
            if status["policy_ready"] and status["observations_ready"]:
                return status
            # With observations in, an error is the checkpoint's: waiting will not fix it.
            failed = status["observations_ready"] and status["last_error"] and check == preflight
            if failed or time.monotonic() + self.config.poll_s >= ready_by:
                return status
            time.sleep(self.config.poll_s)

    def _roll_out(
        self, policy: RolloutControlSpec, deadline: float, statuses: list[Polled]
    ) -> None:
        end = deadline
        if self.config.rollout_s is not None:
            end = min(deadline, time.monotonic() + self.config.rollout_s)

        def keep(status: RolloutStatus) -> RolloutStatus:
            if status != statuses[-1][1]:
                statuses.append((time.time(), status))
            return status

        try:
            status = keep(policy.start_rollout())
            while status["active"] and time.monotonic() < end:
                time.sleep(min(self.config.poll_s, max(0.0, end - time.monotonic())))
                status = keep(policy.rollout_status())
        finally:
            keep(policy.stop_rollout())

    def _trajectory(
        self,
        inputs: str,
        started: float,
        statuses: Sequence[Polled],
        ended_by: EndedBy,
        *,
        error: str = "",
    ) -> Trajectory:
        now = _iso(time.time())
        steps = [Step(step_id=1, timestamp=_iso(started), source="user", message=inputs)]
        steps += [
            Step(step_id=i, timestamp=_iso(t), source="system", message=json.dumps(s))
            for i, (t, s) in enumerate(statuses, start=2)
        ]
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
