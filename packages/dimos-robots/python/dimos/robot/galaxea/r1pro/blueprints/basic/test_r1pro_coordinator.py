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

from pathlib import Path
import runpy
import sys

from dimos.core.global_config import global_config


def test_headless_coordinator_loads_without_viewer_teleop(monkeypatch) -> None:
    monkeypatch.setattr(global_config, "viewer", "none")
    monkeypatch.setitem(sys.modules, "dimos.visualization.rerun.bridge", None)
    monkeypatch.setitem(sys.modules, "dimos.visualization.rerun.websocket_server", None)

    definitions = runpy.run_path(str(Path(__file__).with_name("r1pro_coordinator.py")))
    blueprint = definitions["r1pro_coordinator"].solidify()

    assert definitions["R1ProCoordinator"] in [atom.module for atom in blueprint.active_blueprints]
    assert all(port != "tele_cmd_vel" for _, port in blueprint.remapping_map)
