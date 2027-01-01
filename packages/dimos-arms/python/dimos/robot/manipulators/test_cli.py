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


import pytest
from typer.testing import CliRunner

import dimos.cli.commands.lifecycle as lifecycle
from dimos.cli.dimos import main
from dimos.cli.run_test_support import RunModuleA
from dimos.robot.manipulators.a1z.connection import A1ZConnection
from dimos.robot.manipulators.a750.connection import A750Connection
from dimos.robot.manipulators.piper.connection import PiperConnection
from dimos.robot.manipulators.xarm.connection import XArmConnection


@pytest.mark.parametrize("run_options", [[], ["--daemon"]])
@pytest.mark.parametrize(
    ("module", "dependency", "hint"),
    [
        (A1ZConnection, "a1z.robots.get_robot", "bin/hardware/a1z/setup"),
        (A750Connection, "a750_control", "uv pip install a750-control"),
        (PiperConnection, "piper_sdk", "pip install piper-sdk"),
        (XArmConnection, "xarm.wrapper", "pip install xarm-python-sdk"),
    ],
)
@pytest.mark.parametrize(
    "import_error", [ModuleNotFoundError("SDK missing"), ImportError("undefined symbol: example")]
)
def test_run_reports_unavailable_arm_sdk_before_starting(
    stubbed_run, mocker, run_options, module, dependency, hint, import_error
) -> None:
    # Exercise the arm's check without resolving hardware URDFs during config validation.
    mocker.patch.object(RunModuleA, "check_dependencies", side_effect=module.check_dependencies)
    import_sdk = mocker.patch(f"{module.__module__}.import_module", side_effect=import_error)
    fork_daemon = mocker.patch.object(lifecycle, "fork_daemon")

    result = CliRunner().invoke(main, ["run", "alpha", *run_options])

    assert result.exit_code == 1, result.output
    assert "SDK unavailable" in result.output
    assert str(import_error) in result.output
    assert result.output.count(hint) == 1
    assert "Traceback" not in result.output
    assert stubbed_run == {}
    import_sdk.assert_called_once_with(dependency)
    fork_daemon.assert_not_called()
