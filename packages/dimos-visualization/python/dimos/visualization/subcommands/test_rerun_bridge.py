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

from collections.abc import Callable
from importlib.metadata import distribution
import os
from pathlib import Path
import subprocess
import sys
from typing import Any

import pytest
from pytest_mock import MockerFixture
from typer.testing import CliRunner

from dimos.cli import environment
from dimos.cli.dimos import main
from dimos.core.coordination.blueprint_config import sources
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.global_config import GlobalConfig, global_config
from dimos.protocol.service.lcmservice import LCMConfig
import dimos.visualization.rerun.bridge as bridge
from dimos.visualization.subcommands import rerun_bridge


def test_rerun_bridge_resolves_its_settings_like_a_blueprint_module(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    recorded: dict[str, Any] = {}
    monkeypatch.setattr(bridge, "run_bridge", lambda **config: recorded.update(config))
    monkeypatch.setenv("RERUNBRIDGEMODULE__HOST", "0.0.0.0")

    result = CliRunner().invoke(
        main,
        ["rerun-bridge", "--rerun-open", "none", "--rerunbridgemodule.memory-limit", "4GB"],
    )

    assert result.exit_code == 0, result.output
    assert recorded == {
        "host": "0.0.0.0",
        "rerun_open": "none",
        "memory_limit": "4GB",
        "rerun_web": True,
    }
    help_output = CliRunner().invoke(main, ["rerun-bridge", "--help"]).output
    assert "--rerunbridgemodule.host" in help_output


def test_rerun_bridge_respects_loaded_environment_and_global_overrides(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, mocker: MockerFixture
) -> None:
    dotenv = tmp_path / ".env"
    dotenv.write_text("G__DOMAIN_ID=file\nG__N_WORKERS=oops\n")
    shell = {"DOMAIN_ID": "shell", "N_WORKERS": "4"}
    monkeypatch.setattr(environment, "IS_CHECKOUT", False)
    monkeypatch.setattr(environment, "workspace_dotenv_paths", lambda: (dotenv,))
    monkeypatch.setattr(sources, "ENV_FILE", str(dotenv))

    def load_settings() -> GlobalConfig:
        # Each invocation starts from shell exports alone. Loading drops shadowed file aliases.
        monkeypatch.setattr(os, "environ", shell.copy())
        environment.load_cli_dotenv()
        settings = GlobalConfig.model_construct(domain_id="", robot_width=5.75)
        monkeypatch.setattr(rerun_bridge, "global_config", settings)
        return settings

    monkeypatch.setattr(bridge, "LCM", LCMConfig)
    run_bridge = mocker.patch.object(bridge, "run_bridge")
    runner = CliRunner()
    settings = load_settings()
    inherited = runner.invoke(main, ["rerun-bridge"])
    assert inherited.exit_code == 0, inherited.output
    run_bridge.assert_called_once()
    assert (settings.domain_id, settings.n_workers) == ("shell", 4)

    del shell["N_WORKERS"]
    load_settings()
    run_bridge.reset_mock()
    failed = runner.invoke(main, ["rerun-bridge"])
    assert failed.exit_code == 2 and "n_workers" in failed.output
    run_bridge.assert_not_called()

    settings = load_settings()
    result = runner.invoke(main, ["--n-workers", "3", "rerun-bridge", "--transport", "lcm"])
    assert result.exit_code == 0, result.output
    run_bridge.assert_called_once()
    assert (settings.transport, settings.n_workers, settings.robot_width) == (
        "lcm",
        3,
        5.75,
    )


def test_bridge_defaults_use_the_parsed_settings(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("DIMOS_TRANSPORT", "invalid")
    monkeypatch.delenv("LCM_DEFAULT_URL", raising=False)
    monkeypatch.setattr("dimos.core.global_config._pending_config", global_config)
    # Resolve the same URL default without opening a transport.
    monkeypatch.setattr(bridge, "LCM", LCMConfig)
    parser = BlueprintConfigParser(bridge.RerunBridgeModule.blueprint())
    parsed = parser.parse(["--transport", "lcm"])
    assert parsed.global_config["transport"] == "lcm"


@pytest.fixture
def rerun_bridge_entrypoint() -> Callable[[], None]:
    entry_points = distribution("dimos-visualization").entry_points
    return next(entry for entry in entry_points if entry.name == "rerun-bridge").load()


@pytest.mark.parametrize(
    ("args", "exit_code", "message"),
    [
        (["--help"], 0, "--rerunbridgemodule.host"),
        (["--rerun-open", "invalid"], 2, "Error:"),
    ],
)
def test_rerun_bridge_exits_without_starting_bridge(
    rerun_bridge_entrypoint: Callable[[], None],
    monkeypatch: pytest.MonkeyPatch,
    mocker: MockerFixture,
    capsys: pytest.CaptureFixture[str],
    args: list[str],
    exit_code: int,
    message: str,
) -> None:
    run_bridge = mocker.patch.object(bridge, "run_bridge")
    monkeypatch.setattr(sys, "argv", ["rerun-bridge", *args])

    with pytest.raises(SystemExit) as exited:
        rerun_bridge_entrypoint()

    assert exited.value.code == exit_code
    captured = capsys.readouterr()
    assert message in captured.out + captured.err
    run_bridge.assert_not_called()


def test_rerun_bridge_forwards_bridge_and_global_options(
    rerun_bridge_entrypoint: Callable[[], None],
    monkeypatch: pytest.MonkeyPatch,
    mocker: MockerFixture,
) -> None:
    run_bridge = mocker.patch.object(bridge, "run_bridge")
    monkeypatch.setattr(
        sys,
        "argv",
        ["rerun-bridge", "--rerun-open", "none", "--memory-limit", "4GB", "--transport", "lcm"],
    )

    with pytest.raises(SystemExit) as exited:
        rerun_bridge_entrypoint()

    assert exited.value.code == 0
    run_bridge.assert_called_once_with(rerun_open="none", memory_limit="4GB", rerun_web=True)
    assert global_config.transport == "lcm"


def test_console_script_module_does_not_import_the_cli() -> None:
    """As for dimos.cli.entry: workers import the console script again."""
    code = (
        "import sys; import dimos.visualization.rerun.entry; "
        "print([name for name in ('dimos.cli.dimos', 'typer', 'rerun') if name in sys.modules])"
    )

    result = subprocess.run(
        [sys.executable, "-c", code], capture_output=True, text=True, timeout=60, check=True
    )

    assert result.stdout.strip() == "[]"
