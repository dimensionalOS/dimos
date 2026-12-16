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
from typing import TYPE_CHECKING, cast

from pydantic import Field

from dimos.core.coordination.blueprints import config_key
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.contract import INSTRUCTION, JOINT_STATE, ActionSpace, Channel, SubjectContract
from dimos.evals.embodiments import WRIST_CAMERA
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
    LeRobotPolicyModuleConfig,
    RolloutControlSpec,
    RolloutStatus,
)
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping, Sequence

    from dimos.evals.environments.base import Environment
    from dimos.evals.types import RunningEnvironment
    from dimos.porcelain.dimos import Dimos

Polled = tuple[float, RolloutStatus]

POLICY_MODULE = "le-robot-policy-module"
POLICY_INSTANCE = LeRobotPolicyModule.__name__
LAUNCH_TASK = "set by the eval for each case"
STATUS_FILE = "rollout_status.jsonl"
RPC_S = 10.0
MIN_RPC_S = 1.0

logger = setup_logger()


class PolicySubjectConfig(SubjectConfig):
    modules: tuple[str, ...] = (POLICY_MODULE,)
    policy_path: str = Field(min_length=1)
    joint_names: tuple[str, ...] = Field(min_length=1)
    fps: float | None = Field(default=None, gt=0)
    device: str | None = None
    robot_type: str | None = None
    image_width: int | None = Field(default=None, gt=0)
    image_height: int | None = Field(default=None, gt=0)
    rollout_s: float | None = Field(default=None, gt=0)
    ready_timeout_s: float = Field(default=300.0, gt=0)
    settle_s: float = Field(default=2.0, ge=0)
    poll_s: float = Field(default=0.5, gt=0)


class PolicySubject(EvalSubject):
    config: PolicySubjectConfig

    def contract(self) -> SubjectContract:
        module = LeRobotPolicyModuleConfig.model_fields
        height = self.config.image_height or module["image_height"].default
        width = self.config.image_width or module["image_width"].default
        return SubjectContract(
            consumes=(
                Channel(name=INSTRUCTION, msg_type=str),
                Channel(
                    name=JOINT_STATE, msg_type=JointState, shape=(len(self.config.joint_names),)
                ),
                Channel(name=WRIST_CAMERA, msg_type=Image, shape=(height, width)),
            ),
            emits=ActionSpace.JOINT_POSITION,
            joint_names=tuple(self.config.joint_names),
        )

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

        def ended(ended_by: EndedBy, error: str = "", note: str = "") -> Trajectory:
            return self._trajectory(inputs, started, statuses, ended_by, error, note or error)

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
            error, stop_problem = self._roll_out(policy, deadline, statuses)
        except Exception as exc:
            return ended("error", f"{type(exc).__name__}: {exc}")
        finally:
            if app is not None:
                app.stop()
            run_dir.mkdir(parents=True, exist_ok=True)
            (run_dir / STATUS_FILE).write_text(
                "".join(
                    json.dumps({"time": polled_at, **status}) + "\n"
                    for polled_at, status in statuses
                )
            )

        if error:
            return ended("error", error)
        ended_by: EndedBy = "timeout" if time.monotonic() >= deadline else "answer"
        note = ""
        if stop_problem:
            note = f"STOP NOT CONFIRMED: {stop_problem}"
            logger.warning("the policy did not confirm the stop", problem=stop_problem)
        time.sleep(self.config.settle_s)
        return ended(ended_by, note=note)

    def _connect(self, ready_by: float) -> tuple[Dimos, RolloutControlSpec]:
        from dimos.porcelain.dimos import Dimos

        last_error: Exception | None = None
        while time.monotonic() < ready_by:
            app = None
            try:
                app = Dimos.connect(timeout=min(5.0, max(0.1, ready_by - time.monotonic())))
                policy = app.find_module_by_spec(RolloutControlSpec)
                return app, policy
            except (RuntimeError, LookupError, TimeoutError) as exc:
                if app is not None:
                    app.stop()
                last_error = exc
                time.sleep(self.config.poll_s)
        raise TimeoutError(f"no policy module in the running dimos: {last_error}")

    def _prepare(self, policy: RolloutControlSpec, task: str, ready_by: float) -> RolloutStatus:
        refused = _call(policy.set_task, RPC_S, task)["last_error"]
        if refused:
            raise RuntimeError(f"the policy refused the task: {refused}")
        check = preflight = policy.preflight_rollout
        status: RolloutStatus | None = None
        while time.monotonic() < ready_by:
            try:
                status = _call(check, ready_by - time.monotonic())
            except TimeoutError:
                check = policy.rollout_status
                continue
            if status["policy_ready"] and status["observations_ready"]:
                return status
            if status["observations_ready"] and status["last_error"] and check is preflight:
                return status
            time.sleep(self.config.poll_s)
        if status is None:
            raise TimeoutError("the policy did not answer before ready_timeout_s")
        return status

    def _roll_out(
        self, policy: RolloutControlSpec, deadline: float, statuses: list[Polled]
    ) -> tuple[str, str]:
        """Roll out, then stop; return the rollout's error and the stop's problem, or ""."""
        end = deadline
        if self.config.rollout_s is not None:
            end = min(deadline, time.monotonic() + self.config.rollout_s)

        def keep(status: RolloutStatus) -> RolloutStatus:
            if status != statuses[-1][1]:
                statuses.append((time.time(), status))
            return status

        try:
            status = keep(_call(policy.start_rollout, RPC_S))
            while status["active"]:
                time.sleep(max(0.0, min(self.config.poll_s, end - time.monotonic())))
                if (left := end - time.monotonic()) <= 0:
                    break
                try:
                    status = keep(_call(policy.rollout_status, left))
                except TimeoutError:
                    break
        finally:
            stopped, stop_problem = _stop(policy, keep)
        # A policy that failed after the last poll shows its error first in the stop reply.
        late_error = stopped["rollout_error"] if stopped is not None else None
        return status["last_error"] or late_error or "", stop_problem

    def _trajectory(
        self,
        inputs: str,
        started: float,
        statuses: Sequence[Polled],
        ended_by: EndedBy,
        error: str,
        detail: str,
    ) -> Trajectory:
        now = _iso(time.time())
        steps = [Step(step_id=1, timestamp=_iso(started), source="user", message=inputs)]
        steps += [
            Step(
                step_id=step_id,
                timestamp=_iso(polled_at),
                source="system",
                message=json.dumps(status),
            )
            for step_id, (polled_at, status) in enumerate(statuses, start=2)
        ]
        chunks = max((status["chunks_accepted"] for _, status in statuses), default=0)
        summary = f"rollout ended ({ended_by}) after {chunks} action chunks"
        steps.append(
            Step(
                step_id=len(steps) + 1,
                timestamp=now,
                source="agent",
                message=f"{summary}: {detail}" if detail else summary,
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


def _stop(
    policy: RolloutControlSpec, keep: Callable[[RolloutStatus], RolloutStatus]
) -> tuple[RolloutStatus | None, str]:
    """Stop the rollout; its reply, and what went wrong with the stop or "" when confirmed."""
    try:
        status = keep(_call(policy.stop_rollout, RPC_S))
    except Exception as exc:
        return None, f"{type(exc).__name__}: {exc}"
    problem = status["stop_error"] or ("the rollout is still active" if status["active"] else "")
    return status, problem


def _call(method: Callable[..., RolloutStatus], timeout_s: float, *args: str) -> RolloutStatus:
    """Call a policy RPC and wait at most ``timeout_s`` for its answer."""
    bounded = getattr(method, "call_with_timeout", None)
    if bounded is None:
        return method(*args)
    return cast("RolloutStatus", bounded(max(timeout_s, MIN_RPC_S), *args))


def _iso(epoch: float) -> str:
    return datetime.fromtimestamp(epoch, tz=timezone.utc).isoformat()
