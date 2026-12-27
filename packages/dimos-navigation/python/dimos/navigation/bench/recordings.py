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
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from contextlib import contextmanager
import os
from pathlib import Path
import subprocess
import sys
import tarfile
from tempfile import TemporaryDirectory
from typing import Any

import typer

from dimos.navigation.bench.recording_data import prepare, stream_scans
from dimos.navigation.bench.recording_report import illustrate, score, write

WORKER = Path(__file__).with_name("recording_worker.py")


def git(*args: str) -> str:
    return subprocess.check_output(
        ["git", *args],
        text=True,
        env=dict(os.environ, GIT_LFS_SKIP_SMUDGE="1", GIT_NO_LAZY_FETCH="1"),
    ).strip()


@contextmanager
def checkout(revision: str | None, folder: Path) -> Iterator[tuple[Path, str]]:
    sha = git("rev-parse", "--verify", "--end-of-options", f"{revision or 'HEAD'}^{{commit}}")
    root = Path(git("rev-parse", "--show-toplevel"))
    if revision is None:
        dirty = " (dirty)" if git("status", "--porcelain") else ""
        yield root, f"checkout {sha[:10]}{dirty}"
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
    if (packages / "dimos-core").is_dir():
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
    else:
        # Monolithic revisions can need historical dependencies supplied by the caller.
        paths = [root, *(Path(p) for p in os.environ.get("PYTHONPATH", "").split(os.pathsep) if p)]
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
    with subprocess.Popen(cmd, cwd=root, env=env, stdin=subprocess.PIPE) as process:
        assert process.stdin is not None
        stream_scans(path, process.stdin)
    if process.returncode:
        raise subprocess.CalledProcessError(process.returncode, cmd)


def compare(
    files: list[Path], baseline: str, new: str | None, out: Path, *, parallel: bool = False
) -> str:
    cpus = sorted(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else [-1]
    rows: list[dict[str, Any]] = []
    cards: list[dict[str, Any]] = []
    repairs: dict[str, int] = {}
    concurrency = 2 if parallel else 1

    def replay(path: Path, pair: list[int]) -> None:
        typer.echo(f"Replaying {path.name}")
        with TemporaryDirectory(dir=tmp) as job, ThreadPoolExecutor(concurrency) as workers:
            data = Path(job) / path.stem
            repairs[path.stem] = prepare(path, data)
            outputs = [Path(job) / side for side in ("baseline", "candidate")]
            tasks = [
                workers.submit(run_worker, path, data, output, cpu, root, env, output == outputs[0])
                for cpu, output, root, env in zip(pair, outputs, roots, envs, strict=True)
            ]
            for task in tasks:
                task.result()
            left, right = (p / path.stem for p in outputs)
            cases = score(data, left, right)
            rows.extend(cases)
            cards.extend(illustrate(path, cases, left, right))

    with (
        TemporaryDirectory() as tmp,
        checkout(baseline, Path(tmp) / "base") as base,
        checkout(new, Path(tmp) / "new") as candidate,
        ThreadPoolExecutor(concurrency) as pool,
    ):
        roots, labels = zip(base, candidate, strict=True)
        envs = list(pool.map(environment, roots, [Path(tmp) / "left", Path(tmp) / "right"]))
        # Start the longest recording first, with at most two pairs in memory.
        pairs = [cpus[:2], cpus[2:4]] if parallel and len(cpus) >= 4 else [(cpus * 2)[:2]]
        pending = {}
        for path in sorted(files, key=lambda p: -p.stat().st_size):
            if not pairs:
                done, _ = wait(pending, return_when=FIRST_COMPLETED)
                for task in done:
                    task.result()
                    pairs.append(pending.pop(task))
            pair = pairs.pop(0)
            pending[pool.submit(replay, path, pair)] = pair
        for task in pending:
            task.result()
    rows.sort(key=lambda r: (r["recording"], r["scan"], r["ahead"]))
    return write(out, labels, rows, cards, dict(sorted(repairs.items())))
