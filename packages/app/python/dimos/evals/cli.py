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

"""``dimos evals`` — run and list eval suites. Heavy imports stay inside
command bodies (test_cli_startup budget)."""

from __future__ import annotations

from collections.abc import Iterable
import importlib
import inspect
import json
import os
from pathlib import Path
import re
import secrets
import subprocess
import time
from typing import TYPE_CHECKING, Any

import typer

if TYPE_CHECKING:
    from dimos.evals.agents.base import EvalSubject

app = typer.Typer(help="Run agent evals on recordings, sim, or a live robot.")


def agent_class(module: str) -> type[EvalSubject]:
    """The one agent class defined in *module* — an agent is a module."""
    from dimos.evals.agents.base import EvalSubject

    mod = importlib.import_module(module)
    found = [
        v
        for v in vars(mod).values()
        if isinstance(v, type)
        and v.__module__ == mod.__name__
        and issubclass(v, EvalSubject)
        and not inspect.isabstract(v)
    ]
    if len(found) != 1:
        raise TypeError(f"{module} defines {len(found)} agents, expected one")
    return found[0]


def _value(text: str) -> Any:
    """A ``--set`` value: JSON where it parses (``10``, ``null``, ``true``), else text."""
    try:
        return json.loads(text)
    except ValueError:
        return text


def agent_kwargs(overrides: Iterable[str]) -> dict[str, Any]:
    pairs = (item.partition("=") for item in overrides)
    return {name: _value(text) for name, _, text in pairs}


def _key_words(key: str) -> list[str]:
    """``accessToken`` -> ["access", "token"], ``max_output_tokens`` -> ["max", "output", "tokens"]."""
    spaced = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", " ", key)
    return re.split(r"[\s_\-]+", spaced.casefold())


def _has_secret(value: Any) -> bool:
    words = {"key", "apikey", "token", "secret", "password", "credential", "authorization"}
    if isinstance(value, dict):
        return any(
            bool(words & set(_key_words(str(key)))) or _has_secret(item)
            for key, item in value.items()
        )
    return isinstance(value, list) and any(_has_secret(item) for item in value)


def run_provenance(source: dict[str, Any], module: str, kwargs: dict[str, Any]) -> dict[str, Any]:
    unavailable = _has_secret(kwargs)
    try:
        json.dumps(kwargs, allow_nan=False)
    except (TypeError, ValueError):
        unavailable = True
    agent = {"module": module, "kwargs": None if unavailable else kwargs}
    if unavailable:
        agent["unavailable_reason"] = "agent arguments could not be safely serialized"
    return {"source": source, "agent": agent}


def load_agent(module: str, overrides: Iterable[str] = ()) -> EvalSubject:
    """``--agent module --set field=value ...``: the agent class in *module*,
    constructed with the overrides. A field the agent does not have is the
    constructor's own ``TypeError``."""
    return agent_class(module)(**agent_kwargs(overrides))


def _lift_value(value: float, full: float, digits: int = 1) -> str:
    """Show extra precision when a near miss would round to full credit."""
    rounded = round(value, digits)
    if value < full and rounded == round(full, digits):
        precise = f"{value:g}"
        return str(value) if precise == f"{full:g}" else precise
    return f"{rounded or 0.0:.{digits}f}"


@app.command("run")
def run(
    suite: str = typer.Argument(
        help="Dotted suite module exporting SUITE, e.g. dimos.evals.suites.go2_smoke"
    ),
    agent: str = typer.Option(
        ..., help="Dotted agent module, e.g. dimos.evals.agents.question_answer"
    ),
    set_: list[str] = typer.Option(
        [], "--set", help="Agent field override, e.g. --set model=gpt-5.6-luna --set max_steps=10"
    ),
    allow: str | None = typer.Option(
        None, "--allow", help="Allowed tool names, e.g. bash,grep; empty string disables tools"
    ),
    exclude: str | None = typer.Option(
        None,
        "--exclude",
        help="Deny tool calls mentioning these keywords, e.g. dimos,dimensionalos",
    ),
    tags: str = typer.Option("", help="Comma-separated tag filter"),
    limit: int = typer.Option(0, min=0, help="Run at most N cases"),
    docker: bool = typer.Option(
        False, "--docker", help="Run in a detached container (docker/evals/compose.yaml)"
    ),
) -> None:
    """Run an eval suite.

    Exits 1 when a case errored or no case was selected. A case that scored
    below its threshold is a measurement, not an error, and exits 0. With
    --docker the status only says whether the container started.
    """
    if docker:
        _run_in_docker(suite, agent, set_, allow, exclude, tags, limit)
        return

    from dimos.evals.runner import EvalRunner, summarize
    from dimos.evals.types import OperatorAnswer

    cases = importlib.import_module(suite).SUITE
    kwargs = agent_kwargs(set_)
    if allow is not None:
        if "allowed_tools" in kwargs:
            raise typer.BadParameter("Use --allow or --set allowed_tools, not both")
        names = [name.strip() for name in allow.split(",")] if allow.strip() else []
        if any(not name for name in names) or len(names) != len(set(names)):
            raise typer.BadParameter("Tool names must be nonempty and unique", param_hint="--allow")
        kwargs["allowed_tools"] = names
    if exclude is not None:
        if "excluded_keywords" in kwargs:
            raise typer.BadParameter("Use --exclude or --set excluded_keywords, not both")
        kwargs["excluded_keywords"] = [w.strip() for w in exclude.split(",") if w.strip()]
    runner = EvalRunner()
    results = runner.run(
        cases,
        agent_class(agent)(**kwargs),
        tags=frozenset(t for t in tags.split(",") if t) if tags else frozenset(),
        limit=limit,
        provenance=run_provenance({"kind": "suite_module", "value": suite}, agent, kwargs),
    )

    for result in results:
        status = "ERROR" if result.error else ("PASS" if result.passed else "fail")
        if result.operator_answer == OperatorAnswer.WITH_HELP:
            status = "HELPED"
        lift = result.lift if not result.passed and not result.error else None
        score = _lift_value(result.score, 1.0, 2) if lift else f"{result.score:.2f}"
        detail = result.error or (
            f"score={score} steps={result.steps} answer={result.final_answer[:60]!r}"
        )
        typer.echo(f"{status:6} {result.case_id:30} {detail} ({result.duration_s:.1f}s)")
        if lift:
            when = f" at {lift.peak_ts} s" if lift.peak_ts is not None else ""
            full = lift.by_m * 1000
            peak = _lift_value(lift.peak_m * 1000, full)
            end = _lift_value(lift.end_m * 1000, full)
            typer.echo(
                f"       Recorded rise of {lift.body}: peak {peak} mm{when}, "
                f"end {end} mm, full credit {full} mm"
            )
    summary = summarize(results)
    operator = ""
    if summary.helped or summary.unknown:
        operator = f"| helped {summary.helped} | couldn't tell {summary.unknown} "
    typer.echo(
        f"\n{summary.n} cases | mean {summary.mean_score:.2f} | pass {summary.pass_rate:.0%} {operator}"
        f"| errors {summary.errors} | {summary.duration_s:.0f}s | {runner.run_dir}"
    )
    if summary.errors or not summary.n:
        raise typer.Exit(1)


def _run_in_docker(
    suite: str,
    agent: str,
    set_: list[str],
    allow: str | None,
    exclude: str | None,
    tags: str,
    limit: int,
) -> None:
    """The same ``dimos evals run`` in a one-off worker of docker/evals/compose.yaml.

    The container has its own network namespace, so any number of these run
    side by side on one host without sharing a port or a multicast bus. It is
    detached: this returns as soon as it is started, and it removes itself when
    the eval ends. Results, recordings and Rerun files land under the runs
    directory the compose file mounts on ``/state``.
    """
    from dimos.constants import DIMOS_PROJECT_ROOT

    argv = [suite, "--agent", agent]
    for item in set_:
        argv += ["--set", item]
    if allow is not None:
        argv += ["--allow", allow]
    if exclude is not None:
        argv += ["--exclude", exclude]
    if tags:
        argv += ["--tags", tags]
    if limit:
        argv += ["--limit", str(limit)]

    stamp = time.strftime("%Y%m%d-%H%M%S")
    name = f"evals-{stamp}-{secrets.token_hex(2)}-{suite.rsplit('.', 1)[-1]}"
    # COMPOSE_FILE set in the environment (e.g. to add compose.gpu.yaml) wins.
    override = os.environ.get("COMPOSE_FILE")
    if override:
        separator = os.environ.get("COMPOSE_PATH_SEPARATOR") or os.pathsep
        compose = Path(override.split(separator, 1)[0]).absolute()
    else:
        compose = DIMOS_PROJECT_ROOT / "docker" / "evals" / "compose.yaml"
        if not compose.is_file():
            raise typer.BadParameter(
                f"the default worker needs a DimOS source checkout ({compose} is missing). "
                "Set COMPOSE_FILE to use your own worker.",
                param_hint="--docker",
            )
    files = [] if override else ["-f", str(compose)]
    command = ["docker", "compose", *files, "run", "--rm", "-d", "--name", name, "worker"]
    command += ["dimos", "evals", "run", *argv]
    runs = compose.parent / (os.environ.get("EVAL_RUNS_DIR") or "eval-runs")
    # Created as the host user, else docker makes the mount points root-owned.
    (runs / "dimos" / "runs").mkdir(parents=True, exist_ok=True)
    subprocess.run(command, check=True, stdout=subprocess.DEVNULL)
    typer.echo(f"{name}: started (detached)")
    typer.echo(f"  follow:   docker logs -f {name}")
    typer.echo(
        f"  results:  {runs}/dimos/evals/   recordings + rerun.rrd: {runs}/dimos/recordings/"
    )


@app.command("compare")
def compare(
    runs: list[Path] = typer.Argument(
        metavar="BEFORE AFTER | BEFORE... vs AFTER...", help="Run folders before and after a change"
    ),
) -> None:
    """Compare two run folders: what broke, what was fixed, and what to check first.

    With several runs of each, as in run-A* vs run-B*, it says whether that can be chance.
    """
    from dimos.evals.compare import compare_repeats, compare_runs, save_answer

    between = Path("vs")
    if len(runs) == 2 and (between not in runs or between.is_dir()):
        before, after = runs[:1], runs[1:]
    else:
        cut = runs.index(between) if runs.count(between) == 1 else 0
        before, after = runs[:cut], runs[cut + 1 :]
    if not before or not after:
        raise typer.BadParameter("put vs between the runs before and the runs after the change")
    try:
        if len(before) == len(after) == 1:
            report = compare_runs(before[0], after[0])
        else:
            report = compare_repeats(before, after)
    except (OSError, ValueError, KeyError) as error:
        needs = "Each folder needs the results.jsonl of a run."
        raise typer.BadParameter(f"{error}. {needs}") from error
    typer.echo(report)
    try:
        save_answer(before, after, report)
    except OSError as error:
        typer.echo(f"The answer was not saved: {error}", err=True)


@app.command("list")
def list_() -> None:
    """List the eval suites."""
    from dimos.evals.module import list_suites

    for name in list_suites():
        typer.echo(name)
