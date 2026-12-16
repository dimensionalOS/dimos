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

"""MCP surface for evals — lets a coding agent spin runs and grep the run dir."""

from __future__ import annotations

import importlib
from pathlib import Path
import pkgutil

from dimos.agents.annotation import skill
from dimos.agents.skill_result import SkillResult
from dimos.core.module import Module


def list_suites() -> list[str]:
    """Suite module paths, including nested suites and excluding shared helpers."""
    from dimos.evals import suites

    return sorted(
        f"{suites.__name__}.{'.'.join(path.relative_to(root).with_suffix('').parts)}"
        for root in map(Path, suites.__path__)
        for path in root.rglob("*.py")
        if not any(
            part == "lib" or part.startswith(("_", "test_"))
            for part in path.relative_to(root).parts
        )
    )


def list_agents() -> list[str]:
    """Agent module paths, excluding tests and shared helpers."""
    from dimos.evals import agents

    return [
        f"{agents.__name__}.{name}"
        for _, name, ispkg in pkgutil.iter_modules(agents.__path__)
        if not ispkg and name not in {"base", "conftest"} and not name.startswith(("_", "test_"))
    ]


class EvalModule(Module):
    """Expose eval runs as skills so agents can iterate: run, read the summary,
    grep trajectories in the returned run_dir, edit code/prompts, run again."""

    @skill
    def run_evals(
        self, suite: str, agent: str = "dimos.evals.agents.question_answer", tags: str = ""
    ) -> SkillResult:
        """Run an eval suite by dotted module path (see list_eval_suites).

        Args:
            suite: e.g. "dimos.evals.suites.go2_smoke" (must export SUITE).
            agent: agent module (see list_eval_agents), run with its defaults.
            tags: optional comma-separated tag filter.
        """
        from dimos.evals.cli import load_agent, run_provenance
        from dimos.evals.runner import EvalRunner, summarize

        cases = importlib.import_module(suite).SUITE
        runner = EvalRunner()
        results = runner.run(
            cases,
            load_agent(agent),
            tags=frozenset(t for t in tags.split(",") if t) if tags else frozenset(),
            provenance=run_provenance({"kind": "suite_module", "value": suite}, agent, {}),
        )
        s = summarize(results)
        skipped = "".join(
            f"\nskipped {result.case_id}: {result.skipped}" for result in results if result.skipped
        )
        return SkillResult(
            f"{s.n} cases: mean={s.mean_score:.2f} pass={s.pass_rate:.0%} errors={s.errors}"
            f" skipped={s.skipped}{skipped}",
            metadata={"run_dir": str(runner.run_dir)},
        )

    @skill
    def list_eval_suites(self) -> SkillResult:
        """List available eval suite module paths."""
        return SkillResult(", ".join(list_suites()))

    @skill
    def list_eval_agents(self) -> SkillResult:
        """List available agent module paths."""
        return SkillResult(", ".join(list_agents()))
