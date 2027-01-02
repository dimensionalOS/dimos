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

from pathlib import Path
import sys

import pytest
from typer.testing import CliRunner

from dimos.core.packages import MissingPackageError
from dimos.navigation.bench import cli
from dimos.navigation.bench.cli import DEFAULT_BLUEPRINT, app
from dimos.robot.all_blueprints import all_blueprints
from dimos.robot.get_all_blueprints import get_module_by_name
from dimos.visualization.rerun.constants import missing_viewer

NEEDS_SIMULATION = "needs dimos-simulation: pip install dimos-simulation==1.2.3"


# The last argument is a folder. A command that gets past the check stops at it and runs nothing.
@pytest.mark.parametrize(
    "command", ["freeze --probe none --out", "run --suite", "score", "report", "replay"]
)
def test_a_command_without_the_simulation(command: str, tmp_path: Path, uninstall) -> None:
    uninstall("dimos-simulation", "dimos.simulation.scenes.procedural")

    result = CliRunner().invoke(app, [*command.split(), str(tmp_path)])
    assert result.exit_code == 1
    assert result.output == f"nav-bench {NEEDS_SIMULATION}\n"

    assert CliRunner().invoke(app, [command.split()[0], "--help"]).exit_code == 0


def test_the_episode_driver_without_the_simulation(
    monkeypatch: pytest.MonkeyPatch, uninstall
) -> None:
    """driver.py's only eager simulation import is SimWorldSpec; ground_truth (mujoco) loads lazily, once an episode runs."""
    uninstall("dimos-simulation", "dimos.simulation.sim_world.world_spec")
    for name in ("driver", "ground_truth"):
        monkeypatch.delitem(sys.modules, f"dimos.navigation.bench.{name}", raising=False)

    with pytest.raises(MissingPackageError) as error:
        get_module_by_name("episode-driver")
    assert str(error.value) == f"module episode-driver {NEEDS_SIMULATION}"


def test_a_run_without_the_viewer(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    pytest.importorskip("dimos.registry.simulation")
    monkeypatch.setitem(sys.modules, "rerun", None)

    result = CliRunner().invoke(app, ["run", "--suite", str(tmp_path)])
    assert result.exit_code == 1
    assert result.output == f"nav-bench run needs {missing_viewer()}\n"


def test_only_the_default_blueprint_needs_unitree(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    pytest.importorskip("dimos.registry.simulation")
    # A headless checkout has no viewer, and that check comes first.
    monkeypatch.setattr(cli, "require_viewer", lambda: None)
    monkeypatch.delitem(all_blueprints, DEFAULT_BLUEPRINT)

    run = ["run", "--suite", str(tmp_path)]
    default = CliRunner().invoke(app, run)
    assert default.exit_code == 1
    assert "dimos-unitree" in default.output and "--blueprint" in default.output

    other = CliRunner().invoke(app, [*run, "--blueprint", "my-robot"])
    assert isinstance(other.exception, IsADirectoryError)
