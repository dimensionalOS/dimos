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

"""Drive a configured rollout provider using only its typed operator RPCs."""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import time
from typing import TYPE_CHECKING, Any, cast

from pydantic import Field

from dimos.autoresearch.artifact import digest
from dimos.autoresearch.session import Trial
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.types import (
    EndedBy,
    RunningEnvironment,
    Trajectory,
)
from dimos.protocols.rollout import RolloutControlSpec, RolloutStatus
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Callable

    from dimos.evals.environments.base import Environment
    from dimos.porcelain.dimos import Dimos

Polled = tuple[float, RolloutStatus]

STATUS_FILE = "rollout_status.jsonl"
RPC_S = 10.0
MIN_RPC_S = 1.0

logger = setup_logger()


@dataclass(frozen=True, kw_only=True)
class RunningRollout(RunningEnvironment):
    """The named rollout provider selected by a task in a composite blueprint."""

    instance_name: str


class RolloutSubjectConfig(SubjectConfig):
    candidate_sha256: str | None = Field(default=None, pattern=r"^[a-f0-9]{64}$")
    rollout_s: float | None = Field(default=None, gt=0)
    ready_timeout_s: float = Field(default=300.0, gt=0)
    settle_s: float = Field(default=2.0, ge=0)
    poll_s: float = Field(default=0.5, gt=0)


class RolloutSubject(EvalSubject):
    config: RolloutSubjectConfig

    def __init__(self, *, trial: Trial | None = None, **kwargs: Any) -> None:
        self.trial = trial
        if trial is not None:
            kwargs.update(candidate_sha256=digest(trial.artifact), settle_s=0)
        super().__init__(**kwargs)

    def preflight(self, environment: Environment) -> None:
        if not environment.has_robot:
            raise RuntimeError(
                f"{type(self).__name__} needs a live robot; "
                f"{type(environment).__name__} does not launch one"
            )

    @property
    def model_name(self) -> str:
        return self.config.candidate_sha256 or "configured rollout"

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        """Setup has ``ready_timeout_s``; the case's ``timeout_s`` is all for the rollout."""
        trajectory = TrajectoryBuilder(inputs, name=type(self).__name__, model=self.model_name)
        statuses: list[Polled] = []
        app: Dimos | None = None

        def ended(ended_by: EndedBy, error: str = "", note: str = "") -> Trajectory:
            for polled_at, status in statuses:
                trajectory.event(json.dumps(status), at=polled_at)
            chunks = max((s.get("chunks_accepted", 0) for _, s in statuses), default=0)
            summary = f"rollout ended ({ended_by}) after {chunks} action chunks"
            detail = note or error
            trajectory.event(f"{summary}: {detail}" if detail else summary)
            return self._finish(trajectory.build(ended_by, error=error))

        try:
            ready_by = time.monotonic() + self.config.ready_timeout_s
            instance = env.instance_name if isinstance(env, RunningRollout) else None
            app, policy = self._connect(ready_by, instance)
            ready = self._prepare(policy, inputs, ready_by)
            statuses.append((time.time(), ready))
            if not (ready["policy_ready"] and ready["observations_ready"]):
                return ended(
                    "error", ready["last_error"] or "policy preflight did not pass in time"
                )
            if self._candidate_changed(ready):
                return ended(
                    "error",
                    f"Preflight candidate differs from expected {self.config.candidate_sha256}",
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

        if not error and any(self._candidate_changed(s) for _, s in statuses):
            error = "Loaded candidate changed during rollout"
        if stop_problem and self.config.candidate_sha256 is not None:
            return ended("error", f"{error} STOP NOT CONFIRMED: {stop_problem}".strip())
        if error:
            return ended("error", error)
        ended_by: EndedBy = "timeout" if time.monotonic() >= deadline else "answer"
        note = ""
        if stop_problem:
            note = f"STOP NOT CONFIRMED: {stop_problem}"
            logger.warning("the policy did not confirm the stop", problem=stop_problem)
        time.sleep(self.config.settle_s)
        return ended(ended_by, note=note)

    def _connect(
        self, ready_by: float, instance_name: str | None
    ) -> tuple[Dimos, RolloutControlSpec]:
        from dimos.porcelain.dimos import Dimos

        last_error: Exception | None = None
        while time.monotonic() < ready_by:
            app = None
            try:
                app = Dimos.connect(timeout=min(5.0, max(0.1, ready_by - time.monotonic())))
                policy = app.find_module_by_spec(RolloutControlSpec, instance_name=instance_name)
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

    def _candidate_changed(self, status: RolloutStatus) -> bool:
        expected = self.config.candidate_sha256
        return expected is not None and status.get("candidate_sha256") != expected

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
            while status["active"] and not self._candidate_changed(status):
                time.sleep(max(0.0, min(self.config.poll_s, end - time.monotonic())))
                if (left := end - time.monotonic()) <= 0:
                    break
                try:
                    status = keep(_call(policy.rollout_status, left))
                except TimeoutError:
                    break
            error = status["last_error"]
        except Exception as exc:
            error = f"{type(exc).__name__}: {exc}"
        finally:
            stopped, stop_problem = _stop(policy, keep)
        # A policy that failed after the last poll shows its error first in the stop reply.
        late_error = stopped["rollout_error"] if stopped is not None else None
        return error or late_error or "", stop_problem

    def _finish(self, trajectory: Trajectory) -> Trajectory:
        return trajectory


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
