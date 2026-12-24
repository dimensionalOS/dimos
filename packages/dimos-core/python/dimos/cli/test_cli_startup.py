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

from dimos.cli.environment import DOTENV_KEYS_ENV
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
    ("command", "exit_code", "expected"),
    [
        ("--help", 0, "Usage"),
        ("host id --help", 0, "Usage"),
        ("top -- --help", 0, "dtop"),
        ("--n-workers 3 show-config", 0, "n_workers: 3"),
        ("show-config", 2, "n_workers"),
    ],
)
def test_cli_validates_environment_after_options(
    command: str, exit_code: int, expected: str, tmp_path: Path
) -> None:
    result = subprocess.run(
        [sys.executable, "-c", "from dimos.cli.entry import main; main()", *command.split()],
        env={**os.environ, "N_WORKERS": "[bad"},
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
    )
    output = result.stdout + result.stderr
    assert result.returncode == exit_code, output
    assert expected in output


@pytest.fixture
def cli_env(tmp_path: Path) -> dict[str, str]:
    (tmp_path / ".git").mkdir()
    excluded = {"PYTEST_VERSION", "PYTHON_DOTENV_DISABLED", DOTENV_KEYS_ENV}
    for name in ("DIMOS_TRANSPORT", "TRANSPORT", "N_WORKERS"):
        excluded.update((name, f"G__{name}"))
    return {
        name: value
        for name, value in os.environ.items()
        if name.upper().replace("-", "_") not in excluded
    }


def _cli_output(cwd: Path, env: dict[str, str], code: str, *args: str) -> list[str]:
    # Exercise normal startup without loading the developer's checkout .env.
    startup = (
        "import subprocess, sys; import dimos.cli.environment as environment; "
        "environment.IS_CHECKOUT = False; import dimos.cli.dimos; "
    )
    return subprocess.check_output(
        [sys.executable, "-c", startup + code, *args], cwd=cwd, env=env, text=True, timeout=30
    ).splitlines()


@pytest.mark.parametrize(
    ("field", "shell_name", "shell_value", "dotenv_name", "dotenv_value"),
    [
        ("transport", "TRANSPORT", "zenoh", "DIMOS_TRANSPORT", "lcm"),
        ("transport", "G__TRANSPORT", "zenoh", "dimos_transport", "lcm"),
        ("transport", "G__DIMOS_TRANSPORT", "zenoh", "TRANSPORT", "lcm"),
        ("n_workers", "G__N_WORKERS", "7", "N_WORKERS", "invalid"),
    ],
)
def test_cli_and_its_child_keep_the_exported_global(
    tmp_path: Path,
    cli_env: dict[str, str],
    field: str,
    shell_name: str,
    shell_value: str,
    dotenv_name: str,
    dotenv_value: str,
) -> None:
    (tmp_path / ".env").write_text(f"{dotenv_name}={dotenv_value}\n")
    cli_env[shell_name] = shell_value
    read_global = (
        "from dimos.core.global_config import global_config; "
        "from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser; "
        f"print(global_config.{field}, BlueprintConfigParser.preparse_global_config()[{field!r}], flush=True)"
    )
    if field == "transport":
        # Native child processes select their backend directly from the environment.
        read_global += f"; import os; assert os.environ['DIMOS_TRANSPORT'] == {shell_value!r}"
    code = f"{read_global}; subprocess.run([sys.executable, '-c', {read_global!r}], check=True)"
    assert _cli_output(tmp_path, cli_env, code) == [f"{shell_value} {shell_value}"] * 2


@pytest.mark.parametrize("source", ["shell", "dotenv"])
def test_cli_and_blueprint_prefer_bare_globals_in_either_order(
    tmp_path: Path, cli_env: dict[str, str], source: str
) -> None:
    settings = [
        ("DIMOS_TRANSPORT", "zenoh"),
        ("G__DIMOS_TRANSPORT", "lcm"),
        ("N_WORKERS", "3"),
        ("G__N_WORKERS", "7"),
    ]
    read_config = """
from dimos.core.global_config import global_config
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.module import Module

parser = BlueprintConfigParser(Module.blueprint())
for values in (global_config.model_dump(), parser.preparse_global_config(), parser.parse().global_config):
    print(values["transport"], values["n_workers"])
"""
    code = (
        f"subprocess.run([sys.executable, '-c', {read_config!r}], check=True); "
        "dimos.cli.dimos.cli_main()"
    )
    for order in (settings, list(reversed(settings))):
        env = cli_env.copy()
        if source == "shell":
            env.update(order)
        else:
            (tmp_path / ".env").write_text("".join(f"{name}={value}\n" for name, value in order))
        output = _cli_output(tmp_path, env, code, "show-config")
        assert output[:3] == ["zenoh 3"] * 3
        assert "transport: zenoh" in output
        assert "n_workers: 3" in output
