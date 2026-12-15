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

"""Use a DimOS eval suite as an existing autoresearch CommandEvaluator.

Reads the framework's Trial JSON on stdin and writes Evaluation JSON on stdout.
The framework owns candidate versions, budgets and freeze/heldout policy; evals
owns environments, trials and grading. A child process captures native stdout
without polluting the JSON contract or changing the caller's Python environment.
"""

import argparse
from collections.abc import Callable, Sequence
from dataclasses import asdict, dataclass, replace
import hashlib
import importlib
import inspect
import json
from pathlib import Path
import shutil
import subprocess
import sys
from typing import Any

from filelock import FileLock
from pydantic import TypeAdapter

from dimos.autoresearch.artifact import digest, relative_name
from dimos.autoresearch.command import CommandEvaluator
from dimos.autoresearch.session import Budget, Session, SessionInfo, Split, TrialRecord
from dimos.autoresearch.storage import write_text
from dimos.evals.cli import agent_class, agent_kwargs, run_provenance
from dimos.evals.reports.reuse import paired_delta
from dimos.evals.runner import EvalRunner
from dimos.evals.types import EvalCase, Outcome, Trajectory


def select_case(cases: Sequence[EvalCase], split: str, index: int) -> EvalCase:
    if split not in ("dev", "heldout") or type(index) is not int or index < 0:
        raise ValueError("Trial requires dev/heldout and a nonnegative integer index")
    if any({"dev", "heldout"} <= case.tags for case in cases):
        raise ValueError("A case cannot belong to both development and heldout")
    selected = [case for case in cases if split in case.tags]
    if index >= len(selected):
        raise ValueError(f"Trial index {index} exceeds the {len(selected)} declared {split} cases")
    return selected[index]


def load_cases(
    suite: str, plan: Path | None = None, sha256: str | None = None
) -> Sequence[EvalCase]:
    """Suites own their data formats. The session pins the exact bytes before any launch."""
    if (plan is None) != (sha256 is None):
        raise ValueError("Pass both --plan and --plan-sha256")
    module = importlib.import_module(suite)
    if plan is None:
        cases: Sequence[EvalCase] = module.SUITE
    else:
        data = plan.read_bytes()
        if hashlib.sha256(data).hexdigest() != sha256:
            raise ValueError("Trial plan changed since the session was created")
        cases = module.load_cases(data)
    if not cases or len({c.id for c in cases}) != len(cases):
        raise ValueError("Declare a nonempty suite of unique case IDs")
    return cases


def _grader(case: EvalCase) -> str:
    # Pin the grader source as well as its name. Transitive dependencies are
    # pinned separately by the installed wheel and environment lock.
    path = inspect.getsourcefile(case.grade)
    return digest(Path(path)) if path and Path(path).is_file() else ""


def archive_evidence(evidence: dict[str, Any], folder: Path) -> Path:
    """Materialize all grading files under a new directory. Write the manifest last.

    This copies trusted, closed recordings, never a running database. Retain
    original provenance but use portable paths for every input to the grader.
    """
    if not evidence.get("trajectory") or not evidence.get("grader_sha256"):
        raise ValueError("This measurement predates offline regrading")
    folder.mkdir(parents=True, exist_ok=False)

    def save(item: dict[str, Any], index: int) -> dict[str, Any]:
        src = Path(item["path"])
        if not item.get("sha256") or not src.is_file():
            raise ValueError(f"Missing grading evidence {src}")
        wal = src.with_name(src.name + "-wal")
        if wal.is_file() and wal.stat().st_size:
            raise ValueError(f"Checkpoint and close recording before copying {src}")
        relative = relative_name(f"inputs/{index}/{src.name}")
        dest = folder / relative
        dest.parent.mkdir(parents=True)
        shutil.copyfile(src, dest)
        if digest(dest) != item["sha256"]:
            raise ValueError(f"Missing or modified grading evidence {src}")
        return {**item, "path": relative}

    result = {
        **evidence,
        "trajectory": save(evidence["trajectory"], 0),
        "artifacts": {k: save(v, i) for i, (k, v) in enumerate(evidence["artifacts"].items(), 1)},
    }
    target = folder / "evidence.json"
    target.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return target


def regrade(case: EvalCase, evidence: dict[str, Any] | Path) -> float:
    """Run the original grader over trusted local files without launching a subject or robot."""
    root: Path | None = None
    receipt: dict[str, Any]
    if isinstance(evidence, Path):
        root = evidence.resolve(strict=True).parent
        receipt = json.loads(evidence.read_bytes())
    else:
        receipt = evidence
    if (
        case.id != receipt["result"]["case_id"]
        or not receipt.get("grader_sha256")
        or _grader(case) != receipt["grader_sha256"]
    ):
        raise ValueError("Case or grader differs from the original measurement")

    def checked(item: dict[str, Any]) -> Path:
        path = Path(item["path"])
        if root is not None:
            path = (root / relative_name(item["path"])).resolve()
            if not path.is_relative_to(root):
                raise ValueError("Evidence path escapes the exported trial")
        if not path.is_file() or not item["sha256"] or digest(path) != item["sha256"]:
            raise ValueError(f"Missing or modified grading evidence {path}")
        return path

    files = {key: checked(item) for key, item in receipt["artifacts"].items()}
    path = checked(receipt["trajectory"])
    trajectory = TypeAdapter(Trajectory).validate_json(path.read_bytes())
    return case.grade(Outcome(trajectory=trajectory, artifacts=files))


def evaluate(
    request: dict[str, Any],
    *,
    suite: str,
    agent: str,
    artifact_field: str,
    overrides: Sequence[str] = (),
    plan: Path | None = None,
    plan_sha256: str | None = None,
) -> dict[str, Any]:
    artifact = Path(request["artifact"])
    directory = Path(request["directory"])
    if not artifact.is_absolute() or not directory.is_absolute() or not artifact.is_file():
        raise ValueError(
            "Trial artifact and output directory must be absolute; artifact must exist"
        )
    case = select_case(load_cases(suite, plan, plan_sha256), request["split"], request["index"])
    options = agent_kwargs(overrides)
    if artifact_field in options or any("=" not in item for item in overrides):
        raise ValueError("Use --set field=value only for non-artifact subject settings")
    payload = digest(artifact)
    subject = agent_class(agent)(**options, **{artifact_field: artifact})
    files: dict[str, Any] = {}

    def grade(outcome: Outcome) -> float:
        score = case.grade(outcome)
        # The subject has stopped. Hash the actual recording and grade inputs,
        # including those which must never be handed to the subject.
        for key, path in outcome.artifacts.items():
            files[key] = {
                "path": str(path.absolute()),
                "sha256": digest(path) if path.is_file() else None,
            }
        return score

    runner = EvalRunner(out_dir=directory / "evals", strict=True)
    source = {
        "kind": "autoresearch_command",
        "suite": suite,
        "split": request["split"],
        "index": request["index"],
        "artifact_field": artifact_field,
        "artifact_sha256": payload,
    }
    if plan_sha256 is not None:
        source["plan_sha256"] = plan_sha256
    provenance = run_provenance(source, agent, {**options, artifact_field: str(artifact)})
    result = runner.run([replace(case, grade=grade)], subject, provenance=provenance)[0]
    if digest(artifact) != payload:
        raise RuntimeError("The candidate changed during evaluation")
    if result.error:
        # Infrastructure errors remain unresolved attempts in Session until
        # stop/reset recovery; they are not measured candidate failures.
        raise RuntimeError(
            f"Evaluation infrastructure failed: {result.error}; see {runner.run_dir}"
        )
    trajectory = Path(result.trajectory) if result.trajectory else None
    return {
        "score": result.score,
        "note": f"{result.case_id}: {'passed' if result.passed else 'failed'}",
        "evidence": {
            "run_dir": str(runner.run_dir),
            "result": asdict(result),
            "artifacts": files,
            "grader_sha256": _grader(case),
            "plan_sha256": plan_sha256,
            "trajectory": {"path": str(trajectory.absolute()), "sha256": digest(trajectory)}
            if trajectory and trajectory.is_file()
            else None,
            "artifact_sha256": payload,
        },
    }


@dataclass(frozen=True)
class Development:
    """The proposal method only sees completed development trials."""

    artifact: Path
    trials: tuple[TrialRecord, ...]


@dataclass(frozen=True)
class Proposal:
    hypothesis: str
    bundle: bytes


@dataclass(frozen=True)
class Practice:
    """A suite supplies the same subject and artifact binding as an ordinary eval."""

    agent: str
    propose: Callable[[tuple[Development, ...], str, Path], Proposal | None]
    artifact_field: str = "candidate"
    overrides: tuple[str, ...] = ()


def run_practice(
    directory: Path,
    suite: str,
    revision: str,
    lockfile: Path,
    *,
    plan: Path | None,
    candidates: int,
    seconds: float,
    cpu_seconds: float,
    minimum_gain: float,
) -> dict[str, Any]:
    """Create or resume one local experiment pinned to the installed suite and world."""
    directory = directory.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    lockfile = lockfile.resolve(strict=True)
    if not revision.strip() or not 0 < minimum_gain <= 1:
        raise ValueError("Declare the installed source revision and minimum gain")
    module = importlib.import_module(suite)
    if not module.__file__:
        raise ValueError("Practice requires an installed suite source")
    recipe: Practice = module.PRACTICE
    plan_hash = digest(plan) if plan is not None else None
    cases = load_cases(suite, plan, plan_hash)
    dev = sum("dev" in case.tags for case in cases)
    heldout = sum("heldout" in case.tags for case in cases)
    if dev + heldout != len(cases) or not dev or not heldout:
        raise ValueError("Declare separate development and reserved cases")
    select_case(cases, "dev", 0)
    command = [
        sys.executable,
        "-m",
        "dimos.evals.autoresearch",
        "--suite",
        suite,
        "--agent",
        recipe.agent,
        "--artifact-field",
        recipe.artifact_field,
    ]
    for override in recipe.overrides:
        command.extend(("--set", override))
    if plan is not None and plan_hash is not None:
        command.extend(("--plan", str(directory / "plan.json"), "--plan-sha256", plan_hash))
    backend = CommandEvaluator(
        argv=command, cwd=directory, timeout_s=max(c.timeout_s for c in cases) + 120
    )
    budget = Budget(
        max_candidates=candidates,
        dev_trials=dev,
        heldout_trials=heldout,
        max_attempts=dev * candidates + 2 * heldout + 1,
        max_recoveries=1,
        max_wall_seconds=seconds,
        max_cpu_seconds=cpu_seconds,
    )
    settings = backend.model_dump(mode="json")
    settings.update(
        revision=revision,
        lock_sha256=digest(lockfile),
        minimum_gain=minimum_gain,
        suite_sha256=digest(Path(module.__file__)),
        runner_sha256=digest(Path(__file__)),
        cases={case.id: _grader(case) for case in cases},
    )
    info = SessionInfo(
        task=suite,
        experiment="command",
        settings=settings,
        metric="complete success",
        budget=budget,
    )
    with FileLock(directory / ".practice.lock", timeout=0):
        if (directory / "session.json").exists():
            session = Session(directory)
            saved = session.info()
            if saved.settings != info.settings or saved.budget != budget or saved.task != suite:
                raise ValueError("Study changed. Start a separate session")
        else:
            if plan is not None:
                shutil.copyfile(plan, directory / "plan.json")
            session = Session.create(directory, info)
        if plan_hash and digest(directory / "plan.json") != plan_hash:
            raise ValueError("Session plan changed")
        return practice(
            session,
            cases,
            lambda history: recipe.propose(history, revision, lockfile),
            minimum_gain=minimum_gain,
            plan_sha256=plan_hash,
        )


def practice(
    session: Session,
    cases: Sequence[EvalCase],
    propose: Callable[[tuple[Development, ...]], Proposal | None],
    *,
    minimum_gain: float,
    plan_sha256: str | None = None,
) -> dict[str, Any]:
    """Search a binary physical suite. Reopening the same session resumes it.

    Candidate 1 is the installed baseline. Never trade an earlier failure against
    a partial reward. Only a full dev pass can open the paired reserve, once.
    The report is evidence for review and has no deployment side effects.
    """
    info = session.info()
    budget = info.budget
    if info.direction != "maximize" or not 0 < minimum_gain <= 1:
        raise ValueError("Expected binary success and a positive minimum gain")
    backend = CommandEvaluator.from_session(info)
    checked: dict[tuple[int, Split], tuple[TrialRecord, ...]] = {}

    def measure(number: int, split: Split) -> tuple[TrialRecord, ...]:
        if (number, split) in checked:
            return checked[number, split]
        count = budget.dev_trials if split == "dev" else budget.heldout_trials
        artifact = digest(session.artifact(number))

        def verified_rows(previous: tuple[TrialRecord, ...] = ()) -> tuple[TrialRecord, ...]:
            rows = tuple(r for r in session.results(number) if r.split == split)
            if len(rows) > count or [r.index for r in rows] != list(range(len(rows))):
                raise ValueError("Incomplete or repeated trial indices")
            if rows[: len(previous)] != previous:
                raise ValueError("Previously measured trials changed")
            for row in rows[len(previous) :]:
                evidence = row.evidence
                if (
                    evidence.get("artifact_sha256") != artifact
                    or evidence.get("plan_sha256") != plan_sha256
                    or row.score not in (0, 1)
                    or regrade(select_case(cases, split, row.index), evidence) != row.score
                ):
                    raise ValueError("Recorded score, plan or candidate failed verification")
            return rows

        # Check every receipt already on disk before allowing the next process
        # to start. Interrupted studies can have a partially populated split.
        rows = verified_rows()
        if split != "dev" or info.frozen_candidate is None:
            session.evaluate(number, split, backend)
            rows = verified_rows(rows)
        if len(rows) != count:
            raise ValueError("Incomplete or repeated trial indices")
        checked[number, split] = rows
        return rows

    def report(decision: str, **details: Any) -> dict[str, Any]:
        usage = session.usage()
        if (
            budget.max_cpu_seconds is not None
            and (usage.unknown_cpu or usage.cpu_seconds > budget.max_cpu_seconds)
        ) or (
            budget.max_wall_seconds is not None
            and (usage.unknown_wall or usage.wall_seconds > budget.max_wall_seconds)
        ):
            decision = "over_budget"
        result = dict(
            decision=decision,
            minimum_gain=minimum_gain,
            plan_sha256=plan_sha256,
            candidate_sha256={str(n): digest(session.artifact(n)) for n in session.candidates()},
            development=[row.model_dump() for row in session.leaderboard()],
            usage=usage.model_dump(),
            **details,
        )
        write_text(session.dir / "comparison.json", json.dumps(result, indent=2))
        return result

    while info.frozen_candidate is None:
        history = tuple(
            Development(session.artifact(n), measure(n, "dev")) for n in session.candidates()
        )
        solved = next(
            (n for n, item in enumerate(history, 1) if all(t.score for t in item.trials)), None
        )
        if solved == 1:
            return report("baseline_passed")
        if solved is not None:
            session.freeze(solved, reference=1)
            info = session.info()
            break
        if len(history) >= budget.max_candidates:
            return report("no_qualified_candidate")
        new = propose(history)
        if new is None:
            return report("no_supported_change")
        if not new.hypothesis.strip() or not new.bundle:
            raise ValueError("A proposal needs a hypothesis and a packaged candidate")
        if any(digest(h.artifact) == hashlib.sha256(new.bundle).hexdigest() for h in history):
            raise ValueError("Repeated proposal")
        session.submit("candidate.zip", new.bundle, new.hypothesis)

    selected = info.frozen_candidate
    if selected is None or info.reference_candidate != 1:
        raise ValueError("Expected a frozen baseline comparison")
    if all(r.score for r in measure(1, "dev")) or not all(
        r.score for r in measure(selected, "dev")
    ):
        raise ValueError("The measured development evidence does not justify this comparison")
    baseline = measure(1, "heldout")
    improved = measure(selected, "heldout")
    effect = paired_delta([bool(r.score) for r in improved], [bool(r.score) for r in baseline])
    decision = "inconclusive"
    if any(not r.score for r in improved) or effect["ci95"][1] < minimum_gain:
        decision = "reject"
    elif effect["ci95"][0] >= minimum_gain:
        decision = "accept"
    return report(decision, reference=1, selected=selected, effect=effect)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", required=True)
    parser.add_argument("--agent", required=True)
    parser.add_argument("--plan", type=Path)
    parser.add_argument("--plan-sha256")
    parser.add_argument("--artifact-field", default="candidate")
    parser.add_argument(
        "--set", dest="overrides", action="append", default=[], metavar="FIELD=VALUE"
    )
    parser.add_argument("--request", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--result", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if (args.plan is None) != (args.plan_sha256 is None):
        parser.error("Pass both --plan and --plan-sha256")
    if args.request is not None:
        if args.result is None:
            parser.error("--request requires --result")
        result = evaluate(
            json.loads(args.request.read_text()),
            suite=args.suite,
            agent=args.agent,
            artifact_field=args.artifact_field,
            overrides=args.overrides,
            plan=args.plan,
            plan_sha256=args.plan_sha256,
        )
        args.result.write_text(json.dumps(result, allow_nan=False) + "\n")
        return
    request = json.load(sys.stdin)
    directory = Path(request["directory"])
    if not directory.is_absolute() or not directory.is_dir():
        raise ValueError("Trial directory must be an existing absolute path")
    request_path, result_path = directory / "eval-request.json", directory / "eval-result.json"
    request_path.write_text(json.dumps(request, allow_nan=False) + "\n")
    log_path = directory / "eval.log"
    with log_path.open("wb") as log:
        completed = subprocess.run(
            [
                sys.executable,
                "-m",
                "dimos.evals.autoresearch",
                "--suite",
                args.suite,
                "--agent",
                args.agent,
                "--artifact-field",
                args.artifact_field,
                *(f"--set={value}" for value in args.overrides),
                *(
                    ["--plan", str(args.plan.resolve()), "--plan-sha256", args.plan_sha256]
                    if args.plan
                    else []
                ),
                "--request",
                str(request_path),
                "--result",
                str(result_path),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            check=False,
        )
    if completed.returncode:
        raise RuntimeError(f"Eval subprocess exited {completed.returncode}; see {log_path}")
    sys.stdout.write(result_path.read_text())


if __name__ == "__main__":
    main()
