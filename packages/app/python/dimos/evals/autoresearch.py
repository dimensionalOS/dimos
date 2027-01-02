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

"""Use a DimOS eval suite as an existing autoresearch CommandEvaluator.

Reads the framework's Trial JSON on stdin and writes Evaluation JSON on stdout.
Session owns candidate versions, budgets and split selection. Evals owns
environments, execution and grading. A child process captures native stdout
without polluting the JSON contract or changing the caller's Python environment.
"""

import argparse
from collections.abc import Callable, Sequence
from dataclasses import asdict, replace
from functools import partial
import hashlib
import importlib
import inspect
import json
from pathlib import Path
import shutil
import subprocess
import sys
from typing import Any

from pydantic import TypeAdapter

from dimos.autoresearch.artifact import digest, relative_name
from dimos.autoresearch.session import Trial
from dimos.evals.cli import agent_class, agent_kwargs, run_provenance
from dimos.evals.paired import batch_verdicts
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


def _grader_identity(fn: Callable[..., object]) -> dict[str, Any]:
    if isinstance(fn, partial):
        return {"function": _grader_identity(fn.func), "args": fn.args, "kwargs": fn.keywords}
    if not inspect.isfunction(fn):
        raise TypeError("Regrading requires a source-backed function or functools.partial")
    source = inspect.getsourcefile(fn)
    if source is None or not Path(source).is_file():
        raise ValueError("Grader source must be available to record evidence")
    return {
        "source": digest(Path(source)),
        "name": fn.__qualname__,
        "line": fn.__code__.co_firstlineno,
        "defaults": fn.__defaults__,
        "keywords": fn.__kwdefaults__,
        "closure": [cell.cell_contents for cell in fn.__closure__ or ()],
    }


def grader_digest(case: EvalCase) -> str:
    """Bind the grader and JSON parameters. The worker lock pins imported dependencies."""
    identity = {"grade": _grader_identity(case.grade)}
    if case.verdicts is not None:
        identity["verdicts"] = _grader_identity(case.verdicts)
    encoded = json.dumps(identity, sort_keys=True, allow_nan=False)
    return hashlib.sha256(encoded.encode()).hexdigest()


def archive_evidence(evidence: dict[str, Any], folder: Path) -> Path:
    """Materialize all grading files under a new directory. Write the manifest last.

    This copies trusted, closed recordings, never a running database. Retain
    original provenance. Portable graders use the serialized trajectory and
    named artifacts. Request/response paths inside trace metadata are local.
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


def recorded_outcome(case: EvalCase, evidence: dict[str, Any] | Path) -> Outcome:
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
        or grader_digest(case) != receipt["grader_sha256"]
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
    return Outcome(trajectory=trajectory, artifacts=files)


def regrade(case: EvalCase, evidence: dict[str, Any] | Path) -> float:
    return case.grade(recorded_outcome(case, evidence))


def physical_verdicts(case: EvalCase, outcome: Outcome, score: float) -> dict[str, bool]:
    """A scalar success rate cannot stand in for a paired sample."""
    batch = batch_verdicts(case, outcome, score)
    if batch is not None:
        return batch
    if score not in (0, 1):
        raise ValueError("Fractional scores require individual physical verdicts")
    return {case.id: bool(score)}


def evaluate(
    request: dict[str, Any],
    *,
    suite: str,
    agent: str,
    artifact_field: str,
    overrides: Sequence[str] = (),
    bind_trial: bool = False,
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
    grader_sha256 = grader_digest(case)
    options = agent_kwargs(overrides)
    if (artifact_field in options or "trial" in options) or any(
        "=" not in item for item in overrides
    ):
        raise ValueError("Use --set field=value only for non-artifact subject settings")
    payload = digest(artifact)
    binding: dict[str, object] = (
        {"trial": Trial.model_validate(request)} if bind_trial else {artifact_field: artifact}
    )
    subject = agent_class(agent)(**options, **binding)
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
    provenance = run_provenance(
        source,
        agent,
        {**options, **({"trial": request} if bind_trial else {artifact_field: str(artifact)})},
    )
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
            "grader_sha256": grader_sha256,
            "plan_sha256": plan_sha256,
            "trajectory": {"path": str(trajectory.absolute()), "sha256": digest(trajectory)}
            if trajectory and trajectory.is_file()
            else None,
            "artifact_sha256": payload,
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", required=True)
    parser.add_argument("--agent", required=True)
    parser.add_argument("--plan", type=Path)
    parser.add_argument("--plan-sha256")
    parser.add_argument("--artifact-field", default="candidate")
    parser.add_argument("--bind-trial", action="store_true")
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
            bind_trial=args.bind_trial,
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
                *(["-I"] if sys.flags.isolated else []),
                "-m",
                "dimos.evals.autoresearch",
                *sys.argv[1:],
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
