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

"""A durable search over immutable candidate artifacts and repeatable trials."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
from statistics import fmean
import tempfile
import time
from typing import Literal

from filelock import FileLock, Timeout
from pydantic import AliasChoices, BaseModel, Field, FiniteFloat, JsonValue

from dimos.autoresearch.artifact import digest
from dimos.autoresearch.storage import artifact_path, read_manifest, read_trials, write_text

Split = Literal["dev", "heldout"]
Direction = Literal["maximize", "minimize"]
SessionStatus = Literal["idle", "running", "frozen", "scored"]


class Budget(BaseModel):
    max_candidates: int = Field(default=15, gt=0)
    dev_trials: int = Field(default=5, gt=0)
    heldout_trials: int = Field(default=10, gt=0)
    max_attempts: int | None = Field(default=None, gt=0)
    max_wall_seconds: FiniteFloat | None = Field(default=None, gt=0)
    max_cpu_seconds: FiniteFloat | None = Field(default=None, gt=0)
    max_recoveries: int | None = Field(default=None, ge=0)


class SessionInfo(BaseModel):
    task: str
    budget: Budget
    experiment: str
    metric: str
    direction: Direction = "maximize"
    settings: dict[str, JsonValue] = Field(default_factory=dict)
    model: str = ""
    status: SessionStatus = "idle"
    frozen_candidate: int | None = None
    reference_candidate: int | None = None
    heldout_score: FiniteFloat | None = Field(
        default=None, validation_alias=AliasChoices("heldout_score", "heldout_rate")
    )


class Trial(BaseModel):
    """Everything an evaluator receives. Paths are absolute; outputs belong in directory."""

    task: str
    artifact: Path
    directory: Path
    split: Split
    index: int
    remaining_seconds: FiniteFloat | None = Field(default=None, gt=0)


class Evaluation(BaseModel):
    """One measurement in the session's metric and any evidence explaining it."""

    score: FiniteFloat
    note: str = ""
    evidence: dict[str, JsonValue] = Field(default_factory=dict)


class TrialRecord(Evaluation):
    directory: Path | None = None
    split: Split
    index: int


class Attempt(BaseModel):
    """Durable execution receipt; an exception is not evidence that motion stopped."""

    trial: Trial
    status: Literal["running", "completed", "failed", "recovered"]
    started_at: FiniteFloat
    wall_seconds: FiniteFloat | None = None
    session_cpu_seconds: FiniteFloat | None = None
    child_cpu_seconds: FiniteFloat | None = None
    error: str | None = None
    recovery_note: str | None = None


class TrainingRun(BaseModel):
    """A local fit between evaluations. The checkpoint stays with the training run."""

    parent_sha256: str
    argv: list[str]
    inputs: dict[str, str]
    started_at: float
    checkpoint: Path
    checkpoint_sha256: str | None = None
    candidate_sha256: str | None = None
    wall_seconds: float | None = None
    cpu_seconds: float | None = None
    error: str | None = None


class Usage(BaseModel):
    """Local accounting across all attempts, including failed ones.

    Child CPU covers reaped subprocesses on POSIX. Remote jobs and accelerator
    use must be reported by the evaluator, never inferred from wall time.
    """

    attempts: int
    training_runs: int = 0
    training_seconds: float = 0.0
    recoveries: int
    wall_seconds: float
    cpu_seconds: float
    unknown_wall: int
    unknown_cpu: int

    def remaining(self, budget: Budget) -> float | None:
        """Admission check before starting the next evaluation."""
        if budget.max_attempts is not None and self.attempts >= budget.max_attempts:
            raise RuntimeError("Attempt budget spent")
        if budget.max_recoveries is not None and self.recoveries > budget.max_recoveries:
            raise RuntimeError("Recovery budget exceeded")
        if budget.max_cpu_seconds is not None:
            if self.unknown_cpu or os.name != "posix":
                raise RuntimeError("Cannot enforce CPU budget with incomplete accounting")
            if self.cpu_seconds >= budget.max_cpu_seconds:
                raise RuntimeError("CPU budget spent")
        if budget.max_wall_seconds is None:
            return None
        if self.unknown_wall:
            raise RuntimeError("Cannot enforce time budget with incomplete accounting")
        remaining = budget.max_wall_seconds - self.wall_seconds
        if remaining <= 0:
            raise RuntimeError("Time budget spent")
        return remaining


class CandidateScore(BaseModel):
    candidate: int
    dev_trials: int
    dev_score: float | None


class Session:
    def __init__(self, directory: Path) -> None:
        self.dir = directory.resolve()
        if not (self.dir / "session.json").is_file():
            raise FileNotFoundError(f"{directory} holds no session.json")

    @classmethod
    def create(cls, directory: Path, info: SessionInfo) -> Session:
        directory.mkdir(parents=True, exist_ok=True)
        with FileLock(directory / ".session.lock"):
            manifest = directory / "session.json"
            if manifest.exists():
                raise FileExistsError(f"{directory} already holds a session")
            (directory / "candidates").mkdir(exist_ok=True)
            (directory / "library").mkdir(exist_ok=True)
            write_text(manifest, info.model_dump_json(indent=2))
        return cls(directory)

    @property
    def name(self) -> str:
        return self.dir.name

    def info(self) -> SessionInfo:
        return SessionInfo.model_validate(read_manifest(self.dir))

    def _save(self, info: SessionInfo) -> None:
        write_text(self.dir / "session.json", info.model_dump_json(indent=2))

    def set_model(self, model: str) -> None:
        with FileLock(self.dir / ".session.lock"):
            info = self.info()
            info.model = model
            self._save(info)

    def candidates(self) -> list[int]:
        return sorted(
            int(p.name) for p in (self.dir / "candidates").iterdir() if p.name.isdecimal()
        )

    def candidate_dir(self, candidate: int) -> Path:
        path = self.dir / "candidates" / f"{candidate:02d}"
        if not path.is_dir():
            raise KeyError(f"session {self.name} has no candidate {candidate}")
        return path

    def artifact(self, candidate: int) -> Path:
        directory = self.candidate_dir(candidate)
        path = artifact_path(directory)
        pin = directory / "artifact.sha256"
        # Legacy sessions predate the pin. Do not retrospectively certify them.
        if pin.exists() and digest(path) != pin.read_text().strip():
            raise ValueError(f"Candidate {candidate} artifact digest changed")
        return path

    def hypothesis(self, candidate: int) -> str:
        return (self.candidate_dir(candidate) / "hypothesis.md").read_text()

    def submit(self, filename: str, content: bytes, hypothesis: str) -> int:
        """Store an opaque file and the reason for trying it."""
        if not filename or filename in (".", "..") or Path(filename).name != filename:
            raise ValueError("candidate filename must be a single file name")
        with FileLock(self.dir / ".session.lock"):
            info = self.info()
            if info.frozen_candidate is not None:
                raise RuntimeError(f"cannot submit: session {self.name} is {info.status}")
            number = len(self.candidates()) + 1
            if number > info.budget.max_candidates:
                raise RuntimeError(
                    f"the budget of {info.budget.max_candidates} candidates is spent"
                )
            candidates = self.dir / "candidates"
            with tempfile.TemporaryDirectory(dir=candidates, prefix=".submit-") as temp:
                path = Path(temp) / "candidate"
                (path / "artifact").mkdir(parents=True)
                artifact = path / "artifact" / filename
                (path / "artifact-name").write_text(filename)
                artifact.write_bytes(content)
                artifact.chmod(0o444)
                (path / "artifact.sha256").write_text(hashlib.sha256(content).hexdigest())
                (path / "hypothesis.md").write_text(hypothesis)
                (path / "results.json").write_text("[]")
                path.rename(candidates / f"{number:02d}")
        return number

    def results(self, candidate: int) -> list[TrialRecord]:
        records = read_trials(self.candidate_dir(candidate))
        return [TrialRecord.model_validate(record) for record in records]

    def attempts(self, candidate: int) -> list[Attempt]:
        """Inspect every attempted evaluation, including crashes without a score."""
        return [
            Attempt.model_validate_json(path.read_text())
            for path in sorted((self.candidate_dir(candidate) / "trials").glob("*/attempt.json"))
        ]

    def training_runs(self) -> list[TrainingRun]:
        return [
            TrainingRun.model_validate_json(path.read_bytes())
            for path in sorted((self.dir / "training").glob("*/run.json"))
        ]

    @contextmanager
    def training(self, directory: Path, run: TrainingRun) -> Iterator[float | None]:
        """Charge a fit even if the trainer fails. It does not consume a physical trial."""
        with self._exclusive_run():
            info = self.info()
            if info.frozen_candidate is not None:
                raise RuntimeError("Cannot train from a frozen session")
            if directory.parent != self.dir / "training":
                raise ValueError("Training outputs belong in this session")
            remaining = self.usage().remaining(info.budget)
            directory.mkdir(parents=True)
            receipt = directory / "run.json"
            write_text(receipt, run.model_dump_json(indent=2))
            start, cpu, children = time.monotonic(), time.process_time(), os.times()
            try:
                yield remaining
                run.checkpoint_sha256 = digest(run.checkpoint)
            except BaseException as exc:
                run.error = f"{type(exc).__name__}: {exc}"
                raise
            finally:
                run.wall_seconds = time.monotonic() - start
                if os.name == "posix":
                    end = os.times()
                    run.cpu_seconds = (
                        time.process_time()
                        - cpu
                        + end.children_user
                        - children.children_user
                        + end.children_system
                        - children.children_system
                    )
                write_text(receipt, run.model_dump_json(indent=2))

    def usage(self) -> Usage:
        attempts = [a for c in self.candidates() for a in self.attempts(c)]
        fits = self.training_runs()
        training_time = sum(run.wall_seconds or 0 for run in fits)
        return Usage(
            attempts=len(attempts),
            training_runs=len(fits),
            training_seconds=training_time,
            recoveries=sum(a.recovery_note is not None for a in attempts),
            wall_seconds=training_time + sum(a.wall_seconds or 0 for a in attempts),
            cpu_seconds=sum(run.cpu_seconds or 0 for run in fits)
            + sum((a.session_cpu_seconds or 0) + (a.child_cpu_seconds or 0) for a in attempts),
            unknown_wall=sum(a.wall_seconds is None for a in attempts)
            + sum(run.wall_seconds is None for run in fits),
            unknown_cpu=sum(run.cpu_seconds is None for run in fits)
            + sum(a.session_cpu_seconds is None or a.child_cpu_seconds is None for a in attempts),
        )

    def confirm_recovery(self, candidate: int, directory: Path, note: str) -> None:
        """Record confirmed stop/reset evidence before retrying an interrupted action.

        This records the caller's reconciliation; it does not stop or reset a
        robot. The owning executor/operator must establish those facts first.
        Evidence and the original error are retained. The next attempt receives
        a new directory and cannot overwrite the failed attempt.
        """
        if not note.strip():
            raise ValueError("Recovery requires stop/reset evidence")
        with self._exclusive_run():
            attempt = next(
                (a for a in self.attempts(candidate) if a.trial.directory == directory.resolve()),
                None,
            )
            if attempt is None or attempt.status not in ("running", "failed"):
                raise ValueError("Choose an unresolved attempt in this candidate")
            # The result is committed before the final receipt. An interruption
            # between those writes must not discard a measured trial or replay it.
            trial = attempt.trial
            recorded = any(
                (r.directory, r.split, r.index) == (trial.directory, trial.split, trial.index)
                for r in self.results(candidate)
            )
            attempt.status = "completed" if recorded else "recovered"
            attempt.recovery_note = note
            write_text(directory / "attempt.json", attempt.model_dump_json(indent=2))

    def leaderboard(self) -> list[CandidateScore]:
        board = []
        for candidate in self.candidates():
            scores = [r.score for r in self.results(candidate) if r.split == "dev"]
            board.append(
                CandidateScore(
                    candidate=candidate,
                    dev_trials=len(scores),
                    dev_score=fmean(scores) if scores else None,
                )
            )
        sign = -1 if self.info().direction == "maximize" else 1
        return sorted(
            board,
            key=lambda row: (row.dev_score is None, sign * (row.dev_score or 0.0), row.candidate),
        )

    def pending(self, candidate: int, split: Split) -> list[int]:
        info = self.info()
        if split == "dev" and info.frozen_candidate is not None:
            raise RuntimeError(
                f"the session is frozen on candidate {info.frozen_candidate}; dev runs are over"
            )
        if split == "heldout" and (
            info.frozen_candidate is None
            or candidate not in (info.frozen_candidate, info.reference_candidate)
        ):
            raise RuntimeError("held-out trials run on the frozen candidate: call freeze")
        done = {r.index for r in self.results(candidate) if r.split == split}
        count = info.budget.dev_trials if split == "dev" else info.budget.heldout_trials
        return [i for i in range(count) if i not in done]

    @contextmanager
    def _exclusive_run(self) -> Iterator[None]:
        lock = FileLock(self.dir / ".run.lock")
        try:
            lock.acquire(timeout=0)
        except Timeout as exc:
            raise RuntimeError("a trial run is already in progress") from exc
        try:
            yield
        finally:
            lock.release()

    def recover(self) -> None:
        """Clear the "running" status a dead process left. Raises while a run is in progress."""
        with self._exclusive_run():
            if self.info().status == "running":
                self._set_phase("idle")

    def _require_resolved_attempts(self) -> None:
        unresolved = [
            a.trial.directory
            for c in self.candidates()
            for a in self.attempts(c)
            if a.status in ("running", "failed")
        ]
        if unresolved:
            raise RuntimeError(
                f"Unresolved evaluation attempts: {unresolved}; confirm_recovery with stop/reset evidence before executing again"
            )

    def freeze(self, candidate: int, *, reference: int | None = None) -> None:
        """Commit to one candidate. Repeating the same choice permits resuming evaluation."""
        with self._exclusive_run(), FileLock(self.dir / ".session.lock"):
            self.artifact(candidate)
            info = self.info()
            if info.frozen_candidate == candidate:
                if reference is not None and reference != info.reference_candidate:
                    raise RuntimeError("Cannot change the frozen comparison")
                return
            if info.frozen_candidate is not None:
                raise RuntimeError(f"session is frozen on candidate {info.frozen_candidate}")
            self._require_resolved_attempts()
            if reference is not None:
                if reference == candidate or digest(self.artifact(reference)) == digest(
                    self.artifact(candidate)
                ):
                    raise ValueError("Paired evaluation requires distinct candidates")
                if self.pending(reference, "dev") or self.pending(candidate, "dev"):
                    raise RuntimeError("Complete both development sets before paired evaluation")
                info.reference_candidate = reference
            info.frozen_candidate = candidate
            info.status = "frozen"
            self._save(info)

    def evaluate(
        self,
        candidate: int,
        split: Split,
        evaluator: Callable[[Trial], Evaluation],
        *,
        on_trial: Callable[[int], None] | None = None,
    ) -> None:
        """Measure pending trials, checkpoint each result, and score a completed held-out split.

        Evaluator exceptions leave the index pending but block further execution
        until confirm_recovery records stop/reset evidence. An abrupt process
        exit leaves a running receipt and is blocked on reopening as well.
        A recovered retry gets a fresh directory; evidence is never overwritten.
        """
        with self._exclusive_run():
            pending = self.pending(candidate, split)
            self._require_resolved_attempts()
            info = self.info()
            base = self.candidate_dir(candidate)
            if split == "dev":
                self._set_phase("running")
            try:
                records = self.results(candidate)
                for index in pending:
                    remaining = self.usage().remaining(info.budget)
                    if on_trial is not None:
                        on_trial(index)
                    directory = base / "trials" / f"{split}-{index:02d}"
                    directory.parent.mkdir(exist_ok=True)
                    if directory.exists():
                        directory = Path(
                            tempfile.mkdtemp(dir=directory.parent, prefix=f"{directory.name}-")
                        )
                    else:
                        directory.mkdir()
                    trial = Trial(
                        task=info.task,
                        artifact=self.artifact(candidate),
                        directory=directory,
                        split=split,
                        index=index,
                        remaining_seconds=remaining,
                    )
                    attempt = Attempt(trial=trial, status="running", started_at=time.time())
                    receipt = directory / "attempt.json"
                    write_text(receipt, attempt.model_dump_json(indent=2))
                    children = os.times()
                    started, cpu_started = time.monotonic(), time.process_time()
                    try:
                        measurement = evaluator(trial)
                        self.artifact(candidate)  # Refuse a result after a payload mutation.
                    except BaseException as exc:
                        attempt.status = "failed"
                        attempt.error = f"{type(exc).__name__}: {exc}"
                        raise
                    finally:
                        attempt.wall_seconds = time.monotonic() - started
                        if os.name == "posix":
                            end = os.times()
                            attempt.child_cpu_seconds = (
                                end.children_user
                                - children.children_user
                                + end.children_system
                                - children.children_system
                            )
                        attempt.session_cpu_seconds = time.process_time() - cpu_started
                        write_text(receipt, attempt.model_dump_json(indent=2))
                    records.append(
                        TrialRecord(
                            directory=directory,
                            split=split,
                            index=index,
                            **measurement.model_dump(),
                        )
                    )
                    write_text(
                        base / "results.json",
                        json.dumps([r.model_dump(mode="json") for r in records], indent=2),
                    )
                    attempt.status = "completed"
                    write_text(receipt, attempt.model_dump_json(indent=2))
                if split == "heldout":
                    selected = info.frozen_candidate
                    assert selected is not None
                    if not self.pending(selected, split) and (
                        info.reference_candidate is None
                        or not self.pending(info.reference_candidate, split)
                    ):
                        self._set_phase(
                            "scored",
                            fmean(r.score for r in self.results(selected) if r.split == split),
                        )
            finally:
                if split == "dev":
                    self._set_phase("idle")

    def _set_phase(self, phase: SessionStatus, score: float | None = None) -> None:
        with FileLock(self.dir / ".session.lock"):
            info = self.info()
            info.status = phase
            info.heldout_score = score
            self._save(info)

    def note(self, title: str, text: str) -> Path:
        slug = re.sub(r"[^a-z0-9]+", "-", title.lower()).strip("-")
        if not slug:
            raise ValueError(f"title {title!r} has no letters or digits to name a file by")
        path = self.dir / "library" / f"{slug}.md"
        write_text(path, f"# {title}\n\n{text.strip()}\n")
        return path

    def library(self) -> list[Path]:
        return sorted((self.dir / "library").glob("*.md"))
