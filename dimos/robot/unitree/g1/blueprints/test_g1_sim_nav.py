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

from dimos.core.coordination.blueprints import Blueprint, BlueprintAtom
from dimos.core.module import ModuleBase
from dimos.robot.unitree.g1.blueprints._nav import g1_nav_stack
from dimos.robot.unitree.g1.blueprints.g1_sim_nav import g1_sim_nav
from dimos.robot.unitree.g1.blueprints.g1_sim_nav_episode import g1_sim_nav_episode
from dimos.simulation.g1_sim.world import SIM_G1
from dimos.spec.utils import Spec


def _atoms(blueprint: Blueprint) -> dict[str, BlueprintAtom]:
    return {atom.name: atom for atom in blueprint.active_blueprints}


def _remappings(
    blueprint: Blueprint, name: str
) -> dict[tuple[str, str], str | type[ModuleBase] | type[Spec]]:
    return {key: target for key, target in blueprint.remapping_map.items() if key[0] == name}


def test_sim_runs_the_g1_navigation_stack_with_one_worker_per_module() -> None:
    sim, stack = g1_sim_nav.solidify(), g1_nav_stack(SIM_G1).solidify()
    for name, atom in _atoms(stack).items():
        assert (_atoms(sim)[name].module, _atoms(sim)[name].kwargs) == (atom.module, atom.kwargs)
        assert _remappings(sim, name) == _remappings(stack, name)
    assert sim.global_config_overrides["n_workers"] == len(sim.active_blueprints)
    episode = g1_sim_nav_episode.solidify()
    assert episode.global_config_overrides["n_workers"] == len(episode.active_blueprints)
