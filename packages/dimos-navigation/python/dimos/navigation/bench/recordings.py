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

"""Run one isolated Python interpreter per side with identical recording inputs."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager, suppress
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tarfile
from tempfile import TemporaryDirectory
from typing import Any

import typer

from dimos.navigation.bench.recording_data import NoDestinationsError, prepare, stream_scans
from dimos.navigation.bench.recording_report import illustrate, score, write

WORKER = Path(__file__).with_name("recording_worker.py")


def git(*args: str) -> str:
    try:
        return subprocess.check_output(
            ["git", *args],
            text=True,
            stderr=subprocess.PIPE,
            env=dict(os.environ, GIT_LFS_SKIP_SMUDGE="1", GIT_NO_LAZY_FETCH="1"),
        ).rstrip("\n")
    except (FileNotFoundError, subprocess.CalledProcessError) as error:
        raise ValueError("Run this command inside a local dimOS Git checkout.") from error


def resolve(revision: str) -> str:
    try:
        return git("rev-parse", "--verify", "--end-of-options", f"{revision}^{{commit}}")
    except ValueError as error:
        raise ValueError(
            f"Cannot find {revision!r} locally, so choose an available commit or fetch the missing history."
        ) from error


def changed_files(baseline: str, new: str | None) -> set[str]:
    root = git("rev-parse", "--show-toplevel")
    refs = [resolve(baseline)]
    if new is not None:
        refs.append(resolve(new))
    paths = git("-C", root, "diff", "--name-only", "--no-renames", "-z", *refs, "--")
    if new is None:
        paths += git("-C", root, "ls-files", "--others", "--exclude-standard", "-z")
    return set(paths.split("\0")) - {""}


@contextmanager
def checkout(revision: str | None, folder: Path) -> Iterator[tuple[Path, str]]:
    sha = resolve(revision or "HEAD")
    root = Path(git("rev-parse", "--show-toplevel"))
    if revision is None:

        def edits() -> dict[str, int | None]:
            return {
                name: path.lstat().st_mtime_ns if (path := root / name).exists() else None
                for name in changed_files("HEAD", None)
            }

        initial = edits()
        dirty = " (dirty)" if initial else ""
        yield root, f"checkout {sha[:10]}{dirty}"
        if resolve("HEAD") != sha or edits() != initial:
            raise ValueError("The checkout changed during replay. Run again or use --new REF.")
        return
    # A detached source snapshot leaves no worktree registered, even after SIGKILL.
    with TemporaryDirectory(dir=folder.parent, prefix=folder.name) as tmp:
        cmd = [
            "git",
            "-c",
            "filter.lfs.process=",
            "-c",
            "filter.lfs.smudge=",
            "-c",
            "filter.lfs.required=false",
            "archive",
            "--format=tar",
            sha,
        ]
        with subprocess.Popen(
            cmd,
            cwd=root,
            stdout=subprocess.PIPE,
            env=dict(os.environ, GIT_LFS_SKIP_SMUDGE="1", GIT_NO_LAZY_FETCH="1"),
        ) as process:
            assert process.stdout is not None
            with tarfile.open(fileobj=process.stdout, mode="r|") as archive:
                archive.extractall(tmp, filter="data")
            # Consume any tar padding before closing the pipe.
            process.stdout.read()
        if process.returncode:
            raise subprocess.CalledProcessError(process.returncode, cmd)
        yield Path(tmp), sha[:10] if sha.startswith(revision) else f"{revision} {sha[:10]}"


def environment(root: Path, build: Path) -> dict[str, str]:
    """Use this side's Python sources, generated message classes and compiled search."""
    packages = root / "packages"
    if not (packages / "dimos-core").is_dir():
        raise ValueError("Choose a dimOS revision with a packages/dimos-core directory.")
    paths = [build, *sorted(packages.glob("*/python"))]
    core = packages / "dimos-core"
    subprocess.run(
        [
            sys.executable,
            core / "python/dimos/messages/generate_python.py",
            build / "dimos/msgs/raw",
            core / "msgs",
        ],
        check=True,
    )
    subprocess.run(
        [
            "uv",
            "pip",
            "install",
            "--quiet",
            "--offline",
            "--python",
            sys.executable,
            "--no-deps",
            "--target",
            build,
            packages / "dimos-astar/python",
        ],
        cwd=root,
        check=True,
    )
    return dict(
        os.environ,
        PYTHONPATH=os.pathsep.join(map(str, paths)),
        PYTHONHASHSEED="0",
        CUDA_VISIBLE_DEVICES="",
        OMP_NUM_THREADS="1",
        MKL_NUM_THREADS="1",
        OPENBLAS_NUM_THREADS="1",
        NUMBA_NUM_THREADS="1",
        OPENCV_FOR_THREADS_NUM="1",
        DIMOS_LOG_LEVEL="ERROR",
    )


def run_worker(
    path: Path, data: Path, output: Path, cpu: int, root: Path, env: dict[str, str], noise: bool
) -> None:
    cmd = [sys.executable, "-B", str(WORKER), str(cpu), str(output), str(data)]
    if noise:
        cmd.append("--noise")
    side = "before" if noise else "after"
    with subprocess.Popen(
        cmd, cwd=root, env=env, stdin=subprocess.PIPE, start_new_session=True
    ) as process:
        assert process.stdin is not None
        try:
            try:
                stream_scans(path, process.stdin)
            except BrokenPipeError:
                # The exit status tells us why a worker stopped accepting scans.
                pass
            with suppress(BrokenPipeError):
                process.stdin.close()
            status = process.wait()
        except BaseException:
            process.kill()
            process.wait()
            with suppress(BrokenPipeError):
                process.stdin.close()
            raise
    if status:
        reason = f"exit code {status}"
        if status < 0:
            reason = f"signal {signal.Signals(-status).name}"
            if -status == signal.SIGKILL:
                reason += " (possibly out of memory)"
        raise ValueError(f"{path.name}: {side} worker failed with {reason}.")


def compare(files: list[Path], baseline: str, new: str | None, out: Path) -> str:
    cpu = min(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else -1
    rows: list[dict[str, Any]] = []
    cards: list[dict[str, Any]] = []
    repairs: dict[str, int] = {}
    skipped = []
    untested = changed_files(baseline, new)
    with TemporaryDirectory() as tmp:
        root = Path(tmp)
        prepared = root / "inputs"
        prepared.mkdir()
        for path in sorted(files):
            try:
                repairs[path.stem] = prepare(path, prepared / path.stem)
            except NoDestinationsError as error:
                skipped.append(path.name)
                typer.echo(f"Skipping {error}", err=True)
        if not repairs:
            raise ValueError("No recordings have usable later destinations.")

        with checkout(baseline, root / "base") as base, checkout(new, root / "new") as candidate:
            before = environment(base[0], root / "left")
            after = environment(candidate[0], root / "right")
            for path in sorted(files):
                if path.stem not in repairs:
                    continue
                typer.echo(f"Replaying {path.name}")
                data = prepared / path.stem
                with TemporaryDirectory(dir=tmp) as job:
                    left, right = Path(job) / "before", Path(job) / "after"
                    run_worker(path, data, left, cpu, base[0], before, True)
                    run_worker(path, data, right, cpu, candidate[0], after, False)
                    old, current = left / path.stem, right / path.stem
                    for folder in (old, current):
                        untested.difference_update(
                            json.loads((folder / "imports.json").read_text())
                        )
                    cases = score(data, old, current)
                    rows.extend(cases)
                    cards.extend(illustrate(path, cases, old, current))
    return write(
        out,
        (base[1], candidate[1]),
        rows,
        cards,
        repairs,
        untested=sorted(untested),
        skipped=skipped,
    )
