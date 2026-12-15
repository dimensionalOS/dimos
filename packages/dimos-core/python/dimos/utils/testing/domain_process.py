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

"""Run assertions against a fresh DimOS interpreter in a test workspace."""

from collections.abc import Callable
import json
import os
from pathlib import Path
import subprocess
import sys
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
