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
from pytest_mock import MockerFixture

pytest.importorskip("dimos.registry.agents", reason="dimos-agents is not installed")
pytest.importorskip("dimos.registry.models", reason="dimos-models is not installed")

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.porcelain.dimos import Dimos


@pytest.mark.parametrize("simulation", ["", "mujoco", "dimsim"])
def test_person_following_reads_the_calibration_that_the_go2_publishes(
    simulation: str, mocker: MockerFixture
) -> None:
    """The Go2 knows its camera only when it runs: Dimos applies its settings after the import."""
    build = mocker.patch.object(ModuleCoordinator, "build")
    app = Dimos(simulation=simulation)
    try:
        app.run("unitree-go2-agentic")
    finally:
        app.stop()

    blueprint = build.call_args.args[0]
    ends = {
        (atom.name, stream.direction)
        for atom in blueprint.active_blueprints
        for stream in atom.streams
        if blueprint.remapping_map.get((atom.name, stream.name), stream.name) == "camera_info"
    }
    assert ends == {("go2connection", "out"), ("personfollowskillcontainer", "in")}
