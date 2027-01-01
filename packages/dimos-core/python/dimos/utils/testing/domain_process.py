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

"""Run assertions against a fresh DimOS interpreter in a test workspace."""

from collections.abc import Callable
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Any


def run_in_workspace(
    args: list[str], *, cwd: Path, env: dict[str, str] | None = None, timeout: float = 45
) -> subprocess.CompletedProcess[str]:
    environment = {
        key: os.environ[key]
        for key in (
            "PATH",
            "LANG",
            "LC_ALL",
            "LD_LIBRARY_PATH",
            "COVERAGE_PROCESS_START",
            "COVERAGE_FILE",
            "ZENOH_SCOUT_ADDR",
            "DIMOS_PYTEST_RUN_ID",
        )
        if key in os.environ
    }
    environment.update(
        HOME=str(cwd),
        XDG_STATE_HOME=str(cwd / "state"),
        XDG_CONFIG_HOME=str(cwd / "config"),
        PYTHONPATH=os.pathsep.join(sys.path),
        PYTHONDONTWRITEBYTECODE="1",
    )
    environment.update(env or {})
    return subprocess.run(
        args,
        cwd=cwd,
        env=environment,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=timeout,
        check=False,
    )


def run_domain_probe(
    probe: Callable[..., Any], *args: str, cwd: Path, env: dict[str, str] | None = None
) -> Any:
    command = (
        "import importlib, json, sys\n"
        "module, name, *args = sys.argv[1:]\n"
        "value = getattr(importlib.import_module(module), name)(*args)\n"
        "print('DOMAIN_RESULT ' + json.dumps(value))"
    )
    result = run_in_workspace(
        [sys.executable, "-c", command, probe.__module__, probe.__name__, *args], cwd=cwd, env=env
    )
    assert result.returncode == 0, result.stdout
    return json.loads(
        next(
            line.removeprefix("DOMAIN_RESULT ")
            for line in result.stdout.splitlines()
            if line.startswith("DOMAIN_RESULT ")
        )
    )


def make_git_worktrees(root: Path) -> tuple[Path, Path, Path, Path]:
    """Create a real git repo ``dimos-a``, subdir ``scripts``, worktree ``dimos-b``, and ``outside``."""
    repo_a = root / "dimos-a"
    repo_a.mkdir()
    git_env = os.environ | {
        "GIT_AUTHOR_NAME": "Test",
        "GIT_AUTHOR_EMAIL": "test@example.com",
        "GIT_COMMITTER_NAME": "Test",
        "GIT_COMMITTER_EMAIL": "test@example.com",
    }
    subprocess.run(["git", "init", "-q"], cwd=repo_a, env=git_env, check=True)
    (repo_a / "README.md").write_text("worktree test\n")
    subprocess.run(["git", "add", "README.md"], cwd=repo_a, env=git_env, check=True)
    subprocess.run(["git", "commit", "-q", "-m", "init"], cwd=repo_a, env=git_env, check=True)

    sub_a = repo_a / "scripts"
    sub_a.mkdir()

    worktree_b = root / "dimos-b"
    subprocess.run(
        ["git", "worktree", "add", "-q", "-b", "branch-b", str(worktree_b)],
        cwd=repo_a,
        env=git_env,
        check=True,
    )

    outside = root / "outside"
    outside.mkdir()
    return repo_a, sub_a, worktree_b, outside


def sweep_leftover_daemons(state_dir: Path) -> None:
    """Kill any daemon process group left behind by a test failure."""
    for entry_path in state_dir.glob("dimos/runs/*.json"):
        try:
            pid = json.loads(entry_path.read_text())["pid"]
        except (json.JSONDecodeError, KeyError, OSError):
            continue
        for sig in (signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(os.getpgid(pid), sig)
            except (ProcessLookupError, PermissionError):
                break
            time.sleep(0.5)


def clean_env(
    extra: dict[str, str] | None = None, *, strip: set[str] | None = None
) -> dict[str, str]:
    drop = {"DIMOS_DOMAIN_ID", "DOMAIN_ID", "ZENOH_DOMAIN"} | (strip or set())
    env = {key: value for key, value in os.environ.items() if key not in drop}
    if extra:
        env.update(extra)
    return env


def parse_probe_json(stdout: str) -> dict[str, Any]:
    for line in reversed(stdout.splitlines()):
        if line.startswith("PROBE_JSON:"):
            return dict(json.loads(line.removeprefix("PROBE_JSON:")))
    raise AssertionError(f"PROBE_JSON marker not found in stdout:\n{stdout}")


def write_run_entry(state: Path, run_id: str, **fields: Any) -> Path:
    directory = state / "dimos" / "runs"
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{run_id}.json"
    path.write_text(
        json.dumps(
            {
                "run_id": run_id,
                "pid": os.getpid(),
                "blueprint": "test",
                "started_at": "2026-01-01T00:00:00+00:00",
                "log_dir": str(state / run_id),
                **fields,
            }
        )
    )
    return path


def run_cli_with_state(cwd: Path, state: Path, *args: str) -> str:
    result = run_in_workspace(
        [sys.executable, "-m", "dimos.cli.dimos", *args],
        cwd=cwd,
        env={"XDG_STATE_HOME": str(state)},
    )
    assert result.returncode == 0, result.stdout
    return result.stdout
