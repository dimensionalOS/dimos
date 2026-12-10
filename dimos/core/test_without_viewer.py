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

import subprocess
import sys

from dimos.core.coordination.blueprints import Blueprint
from dimos.core.coordination.module_coordinator import _log_blueprint_graph
from dimos.core.module import Module
from dimos.visualization.rerun.constants import RERUN_BRIDGE_MODULE


def test_a_blueprint_runs_without_the_viewer() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "dimos.core._test_without_viewer"],
        capture_output=True,
        text=True,
        timeout=300,
    )
    assert result.returncode == 0, result.stderr


def test_the_coordinator_finds_the_bridge_by_its_class_name(mocker) -> None:
    bridge = type(RERUN_BRIDGE_MODULE, (Module,), {})
    blueprint = Blueprint.create(bridge)
    coordinator = mocker.Mock()
    mocker.patch("shutil.which", return_value="/usr/bin/dot")

    _log_blueprint_graph(blueprint, coordinator)

    coordinator.get_instance.assert_called_once_with(bridge.name)
    dot_code, module_names = (
        coordinator.get_instance.return_value.log_blueprint_graph.call_args.args
    )
    assert RERUN_BRIDGE_MODULE in dot_code
    assert module_names == [RERUN_BRIDGE_MODULE]
