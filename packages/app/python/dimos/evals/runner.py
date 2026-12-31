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

"""EvalRunner — the one engine behind CLI, MCP skill, and pytest.

Per case: preflight both sides, start the environment, run the agent under
the case's timeout, let the world settle on the budget the agent didn't use,
stop the environment, check the declared artifacts exist, grade once. The
runner never branches on the agent type.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import asdict, dataclass, replace
import json
import math
import os
from pathlib import Path
import re
import subprocess
import tempfile
import time
from typing import Any

from dimos.constants import DIMOS_PROJECT_ROOT, STATE_DIR
from dimos.evals.agents.base import EvalSubject
from dimos.evals.constants import DENIED
from dimos.evals.environments.lib.recorded_poses import LiftReading, bodies_asked_for, lift_reading
from dimos.evals.types import (
    EvalCase,
    EvalResult,
    OperatorAnswer,
    Outcome,
    Suite,
    Trajectory,
    total_cost,
)
from dimos.protocol.service.spec import BaseConfig, Configurable
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class EvalRunnerConfig(BaseConfig):
    strict: bool = False  # preflight failure aborts the whole run
    out_dir: Path = STATE_DIR / "evals"


@dataclass(frozen=True, kw_only=True)
class RunSummary:
    n: int
    mean_score: float
    pass_rate: float
    errors: int
    helped: int  # done, but the operator had to help
    unknown: int  # the operator couldn't tell, also counted in errors
    duration_s: float
    cost_usd: float | None


def summarize(results: Sequence[EvalResult]) -> RunSummary:
    """Score the cases that ran. ``n`` and ``errors`` still count the whole suite.

    Preflight and other ``error`` rows are infrastructure, not a model judgment, so
    they stay out of ``mean_score`` / ``pass_rate``. A run of only errors scores 0.
    """
    n = len(results)
    judged = [r for r in results if not r.error]
    k = len(judged)
    return RunSummary(
        n=n,
        mean_score=sum(r.score for r in judged) / k if k else 0.0,
        pass_rate=sum(r.passed for r in judged) / k if k else 0.0,
        errors=n - k,
        helped=sum(result.operator_answer == OperatorAnswer.WITH_HELP for result in results),
        unknown=sum(result.operator_answer == OperatorAnswer.UNKNOWN for result in results),
        duration_s=sum(r.duration_s for r in results),
        cost_usd=total_cost(r.cost_usd for r in results),
    )


class EvalRunner(Configurable):
    config: EvalRunnerConfig

    def __init__(self, **kwargs: Any) -> None:
        Configurable.__init__(self, **kwargs)
        self._run_dir: Path | None = None
        self._recording: str | None = ""  # of the case being run
        self._settled_s = 0.0  # the same case: see EvalResult

    def run(
        self,
        cases: Suite,
        agent: EvalSubject,
        *,
        tags: frozenset[str] = frozenset(),
        limit: int = 0,
        provenance: dict[str, Any] | None = None,
    ) -> list[EvalResult]:
        selected = [c for c in cases if not tags or tags & c.tags]
        if limit:
            selected = selected[:limit]
        ids = [case.id for case in selected]
        reserved = {".", "..", "manifest.json", "summary.json", "results.jsonl"}
        for case_id in ids:
            if not case_id or set(case_id) & {"/", "\\"} or case_id in reserved:
                raise ValueError(f"unsafe eval case ID: {case_id!r}")
        if len(ids) != len(set(ids)):
            raise ValueError("duplicate eval case IDs")
        self._run_dir = self._new_run_dir()
        provenance = provenance or {"source": {"kind": "unavailable"}, "agent": None}
        manifest = {
            "schema_version": 1,
            "source": provenance["source"],
            "selection": {"tags": sorted(tags), "limit": limit, "case_ids": ids},
            "agent": provenance["agent"],
            "runner": {"strict": self.config.strict},
            "code": _git_record(),
        }
        with (self.run_dir / "manifest.json").open("x") as stream:
            json.dump(manifest, stream, indent=2, allow_nan=False)

        errors = {case.id: self._preflight(case, agent) for case in selected}
        results: list[EvalResult] = []
        with (self.run_dir / "results.jsonl").open("w") as rows:
            for case in selected:
                if error := errors[case.id]:
                    result = EvalResult(case_id=case.id, error=error)
                else:
                    result = self.run_case(case, agent)
                results.append(result)
                # Saved as each case ends, so that a run that is stopped keeps what it finished.
                rows.write(json.dumps(asdict(result)) + "\n")
                rows.flush()
                if not error:
                    logger.info(
                        "eval case done",
                        case=case.id,
                        score=round(result.score, 3),
                        ended_by=result.ended_by or None,
                        error=result.error or None,
                    )
        self._write_summary(results)
        return results

    def _preflight(self, case: EvalCase, agent: EvalSubject) -> str:
        """Both sides checked before anything starts: the failure text, or ``""``."""
        try:
            case.environment.preflight(agent)
            agent.preflight(case.environment)
        except Exception as e:
            if self.config.strict:
                raise
            logger.warning("preflight failed", case=case.id, error=str(e))
            return f"preflight: {e}"
        return ""

    def run_case(self, case: EvalCase, agent: EvalSubject) -> EvalResult:
        t0 = time.monotonic()
        case_dir = self.run_dir / case.id
        case_dir.mkdir(parents=True, exist_ok=True)
        trajectory: Trajectory | None = None
        agent_duration_s = 0.0
        tools: list[str] = []
        self._recording, self._settled_s = "", 0.0
        try:
            try:
                env = case.environment.start(agent.config.modules, requires_mcp=agent.requires_mcp)
                if not case.environment.has_robot:
                    self._recording = None
                elif path := env.artifacts.get("recording"):
                    self._recording = os.path.relpath(path.resolve(), self.run_dir.resolve())
                tools = list(
                    dict.fromkeys(agent.available_tools(tuple(_tools_exposed(env.mcp_url))))
                )
                started = time.monotonic()
                try:
                    agent_artifacts = {
                        name: env.artifacts[name]
                        for name in case.environment.config.agent_artifacts
                    }
                    trajectory = agent.run(
                        case.inputs,
                        replace(env, artifacts=agent_artifacts),
                        case_dir,
                        timeout_s=case.timeout_s,
                    )
                finally:
                    agent_duration_s = time.monotonic() - started
                _write_trajectory(case_dir, trajectory, tools)
                case.environment.settle(max(0.0, case.timeout_s - agent_duration_s))
                self._settled_s = time.monotonic() - started
            finally:
                case.environment.stop()
            if violation := forbidden_call(
                trajectory, agent.config.excluded_keywords, str(case_dir)
            ):
                return self._result(
                    case, t0, trajectory, agent_duration_s=agent_duration_s, error=violation
                )
            if trajectory.extra.ended_by == "error":
                return self._result(
                    case,
                    t0,
                    trajectory,
                    agent_duration_s=agent_duration_s,
                    error=trajectory.extra.error or "agent error",
                )
            missing = [name for name, path in env.artifacts.items() if not path.exists()]
            if missing:
                return self._result(
                    case,
                    t0,
                    trajectory,
                    agent_duration_s=agent_duration_s,
                    error=f"missing artifacts: {missing}",
                )
            graded_bodies: dict[str, bool] = {}
            reading = None
            if self._recording and not getattr(case.environment.config, "attach", False):
                reading = LiftReading(case.grade)
            asked = bodies_asked_for.set(graded_bodies)
            token = lift_reading.set(reading)
            try:
                grade = case.grade(Outcome(trajectory=trajectory, artifacts=env.artifacts))
            finally:
                lift_reading.reset(token)
                bodies_asked_for.reset(asked)
            if not isinstance(grade, OperatorAnswer):
                result = self._result(
                    case, t0, trajectory, agent_duration_s=agent_duration_s, score=grade
                )
                missing_bodies = tuple(body for body, found in graded_bodies.items() if not found)
                return replace(
                    result,
                    graded_bodies=tuple(graded_bodies),
                    missing_bodies=missing_bodies if result.attached else (),
                    lift=reading.lift if reading else None,
                )
            unknown = grade == OperatorAnswer.UNKNOWN
            result = self._result(
                case,
                t0,
                trajectory,
                agent_duration_s=agent_duration_s,
                score=float(grade == OperatorAnswer.WITHOUT_HELP),
                error="not measured: the operator couldn't tell" if unknown else "",
            )
            # The answer alone decides, whatever the threshold of the case.
            passed = grade == OperatorAnswer.WITHOUT_HELP
            return replace(result, passed=passed, operator_answer=grade)
        except Exception as e:
            return self._result(
                case, t0, trajectory, agent_duration_s=agent_duration_s, error=repr(e)
            )

    def _result(
        self,
        case: EvalCase,
        t0: float,
        trajectory: Trajectory | None,
        *,
        agent_duration_s: float = 0.0,
        score: float = 0.0,
        error: str = "",
    ) -> EvalResult:
        score = float(score)  # JSON takes no NumPy numbers
        if not math.isfinite(score):
            raise ValueError(f"the grade is {score}")
        result = EvalResult(
            case_id=case.id,
            score=score,
            passed=score >= float(case.threshold) and not error,
            duration_s=time.monotonic() - t0,
            agent_duration_s=agent_duration_s,
            settled_s=self._settled_s,
            error=error,
            recording=self._recording,
            attached=getattr(case.environment.config, "attach", False),
        )
        if trajectory is None:
            return result
        totals = trajectory.final_metrics
        return replace(
            result,
            final_answer=trajectory.final_answer,
            steps=totals.total_steps,
            model_turns=sum(s.source == "agent" for s in trajectory.steps),
            tool_calls=sum(len(s.tool_calls or ()) for s in trajectory.steps),
            request_attempts=len(list((self.run_dir / case.id / "raw").glob("*-request.json"))),
            prompt_tokens=totals.total_prompt_tokens,
            completion_tokens=totals.total_completion_tokens,
            cached_tokens=totals.total_cached_tokens,
            reasoning_tokens=sum(s.extra.reasoning_tokens for s in trajectory.steps if s.extra),
            cost_usd=totals.total_cost_usd,
            ended_by=trajectory.extra.ended_by,
            trajectory=str(self.run_dir / case.id / "trajectory.json"),
        )

    @property
    def run_dir(self) -> Path:
        assert self._run_dir is not None, "run_dir is available only during run()"
        return self._run_dir

    def _new_run_dir(self) -> Path:
        self.config.out_dir.mkdir(parents=True, exist_ok=True)
        prefix = time.strftime("run-%Y%m%d-%H%M%S-")
        path = Path(tempfile.mkdtemp(prefix=prefix, dir=self.config.out_dir))
        # The eval container runs as root; open the run dir so the host user can read it.
        if os.environ.get("DIMOS_EVALS_OPEN_OUTPUT") == "1":
            path.chmod(0o777)
        return path

    def _write_summary(self, results: list[EvalResult]) -> None:
        summary: dict[str, Any] = asdict(summarize(results))
        summary["manifest"] = "manifest.json"
        (self.run_dir / "summary.json").write_text(json.dumps(summary, indent=2))


def forbidden_call(trajectory: Trajectory, keywords: Sequence[str], *ignored: str) -> str:
    """``"invalid: ..."`` when a tool call mentioning an excluded keyword executed anyway."""
    if not keywords:
        return ""
    pattern = re.compile("|".join(rf"(?<![a-z0-9]){re.escape(k)}(?![a-z0-9])" for k in keywords))
    for step in trajectory.steps:
        results = step.observation.results if step.observation else ()
        denied = {r.source_call_id for r in results if r.content.startswith(DENIED)}
        for call in step.tool_calls or ():
            if call.tool_call_id in denied:
                continue
            text = json.dumps(call.arguments).lower()
            for path in ignored:
                text = text.replace(path.lower(), "")
            if match := pattern.search(text):
                return f"invalid: step {step.step_id} ran {call.function_name} mentioning {match.group()!r}"
    return ""


def _tools_exposed(mcp_url: str) -> list[str]:
    """What the MCP server exposed at start — the tool set is the blueprint."""
    if not mcp_url:
        return []
    from dimos.agents.mcp.mcp_adapter import McpAdapter

    return [str(t["name"]) for t in McpAdapter(mcp_url).list_tools()]


def _write_trajectory(case_dir: Path, trajectory: Trajectory, tools: list[str]) -> None:
    """The ATIF document, with the tools the agent could call and no nulls."""
    definitions: dict[str, dict[str, Any]] = {name: {"name": name} for name in tools}
    for request in sorted((case_dir / "raw").glob("*-request.json")):
        try:
            body = json.loads(request.read_text()).get("body", {})
            for tool in body.get("tools", []):
                definition = tool.get("function", tool)
                name = definition.get("name")
                if name:
                    definitions[name] = definition
        except (ValueError, AttributeError):
            continue  # An interrupted request can leave an incomplete trace.
    agent = replace(trajectory.agent, tool_definitions=tuple(definitions.values()))
    record = _without_none(asdict(replace(trajectory, agent=agent)))
    (case_dir / "trajectory.json").write_text(json.dumps(record, indent=2, default=str))


def _without_none(value: Any) -> Any:
    if isinstance(value, dict):
        return {k: _without_none(v) for k, v in value.items() if v is not None}
    if isinstance(value, (list, tuple)):
        return [_without_none(v) for v in value]
    return value


def _git(*args: str) -> str:
    return subprocess.run(
        ["git", *args],
        cwd=DIMOS_PROJECT_ROOT,
        capture_output=True,
        text=True,
        timeout=5,
        check=False,
    ).stdout.strip()


def _git_record() -> dict[str, Any]:
    try:
        return {
            "git_sha": _git("rev-parse", "HEAD") or None,
            "dirty": bool(_git("status", "--porcelain")),
        }
    except (OSError, subprocess.SubprocessError):
        return {"git_sha": None, "dirty": False}
