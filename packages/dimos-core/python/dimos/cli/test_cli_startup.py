# Copyright 2025-2026 Dimensional Inc.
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

"""Guard against import-time regressions in the CLI entrypoint.

`dimos --help` should never pull in heavy ML/viz libraries. If it does,
startup time balloons from <2s to >5s, which is a terrible UX.
"""

import os
from pathlib import Path
import subprocess
import sys
import threading

import pytest

from dimos.cli.run_test_support import CLI_MUST_NOT_IMPORT, leaked_modules
from dimos.robot.all_blueprints import all_commands

# CI runners are slower — give generous headroom but still catch gross regressions.
HELP_TIMEOUT_SECONDS = 8


def test_help_does_not_import_heavy_deps() -> None:
    """GlobalConfig import must not drag in matplotlib, torch, or scipy."""
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            (
                "import sys; "
                "from dimos.core.global_config import GlobalConfig; "
                "bad = [m for m in ('matplotlib', 'torch', 'scipy') if m in sys.modules]; "
                "assert not bad, f'Heavy deps imported: {bad}'"
            ),
        ],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, f"Heavy deps leaked into GlobalConfig import:\n{result.stderr}"


def test_cli_import_does_not_pull_ipython() -> None:
    """Importing the CLI must not drag in IPython (~1700 modules, ~1.3s)."""
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; import dimos.cli.dimos; assert 'IPython' not in sys.modules",
        ],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, f"IPython leaked into CLI import:\n{result.stderr}"


def test_help_startup_time() -> None:
    """`dimos --help` must finish in under {HELP_TIMEOUT_SECONDS}s."""
    with subprocess.Popen(
        [sys.executable, "-m", "dimos.cli.dimos", "--help"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    ) as proc:
        assert proc.stdout is not None
        # Wall-clock safety net for a hung child only; it never decides pass/fail.
        killer = threading.Timer(60, proc.kill)
        killer.start()
        try:
            output = proc.stdout.read()  # EOF once the child has exited
        finally:
            killer.cancel()
        # wait4 reaps the child and hands back its resource usage, which
        # Popen.wait() would discard.
        _, status, usage = os.wait4(proc.pid, 0)
        proc.returncode = os.waitstatus_to_exitcode(status)
    cpu_seconds = usage.ru_utime + usage.ru_stime
    assert proc.returncode == 0, f"dimos --help failed:\n{output}"
    assert cpu_seconds < HELP_TIMEOUT_SECONDS, (
        f"dimos --help used {cpu_seconds:.1f}s of CPU (limit: {HELP_TIMEOUT_SECONDS}s). "
        f"Check for heavy imports in the CLI entrypoint or GlobalConfig."
    )


@pytest.mark.parametrize(
    ("command", "ui_module"),
    [
        ("top", "dimos.cli.dtop"),
        ("agentspy", "dimos.agents.agentspy.agentspy"),
        ("humancli", "dimos.agents.humancli.humanclianim"),
    ],
)
def test_tui_transport_can_correct_the_environment(command: str, ui_module: str) -> None:
    if command != "top" and command not in all_commands:
        pytest.skip("requires dimos-agents")
    code = """
import sys
from types import SimpleNamespace
from dimos.cli.dimos import cli_main
from dimos.core.global_config import global_config

def report():
    print(global_config.transport, global_config.n_workers)

sys.modules[sys.argv.pop(1)] = SimpleNamespace(main=report)
cli_main()
"""
    result = subprocess.run(
        [sys.executable, "-c", code, ui_module, "--n-workers", "3", command, "--transport", "lcm"],
        env={**os.environ, "DIMOS_TRANSPORT": "invalid", "N_WORKERS": "invalid"},
        text=True,
        capture_output=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == "lcm 3"


def test_entry_module_does_not_import_the_cli() -> None:
    """Forkserver workers re-run the console script as __mp_main__; it must stay free."""
    assert leaked_modules("import dimos.cli.entry", ("dimos.cli.dimos", "typer")) == []


def test_cli_import_does_not_pull_heavy_deps() -> None:
    assert leaked_modules("import dimos.cli.dimos", CLI_MUST_NOT_IMPORT) == []


@pytest.mark.parametrize(
    ("setting", "command", "exit_code", "expected"),
    [
        ("N_WORKERS=[bad", "--help", 0, "Usage"),
        ("N_WORKERS=[bad", "host id --help", 0, "Usage"),
        ("N_WORKERS=[bad", "top -- --help", 0, "dtop"),
        ("N_WORKERS=[bad", "--n-workers 3 show-config", 0, "n_workers: 3"),
        ("N_WORKERS=[bad", "show-config", 2, "n_workers"),
        ("SIMULATION=", "--simulation=mujco show-config", 2, "mujco"),
        ("SIMULATION=", "run missing --simulation status --help", 2, "Unknown simulator 'status'"),
        ("SIMULATION=mujco", "show-config", 2, "mujco"),
        ("SIMULATION=mujco", "--help", 0, "Usage"),
        ("SIMULATION=mujco", "--simulation DiMsIm show-config", 0, "simulation: dimsim"),
        ("G__SIMULATION=mujco", "--simulation TrUe show-config", 0, "simulation: mujoco"),
        ("SIMULATION=", "--simulation run static-tf-publisher --help", 0, "--publish-hz"),
        ("RECORD=", "--record show-config", 0, "record: sqlite"),
    ],
)
def test_cli_validates_environment_after_options(
    setting: str, command: str, exit_code: int, expected: str, tmp_path: Path
) -> None:
    key, value = setting.split("=", 1)
    result = subprocess.run(
        [sys.executable, "-c", "from dimos.cli.entry import main; main()", *command.split()],
        # The first simulator spelling in the environment wins, so drop the inherited ones.
        env={
            name: inherited
            for name, inherited in os.environ.items()
            if name.lower() not in {"simulation", "g__simulation"}
        }
        | {key: value},
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
    )
    output = result.stdout + result.stderr
    assert result.returncode == exit_code, output
    assert expected in output
