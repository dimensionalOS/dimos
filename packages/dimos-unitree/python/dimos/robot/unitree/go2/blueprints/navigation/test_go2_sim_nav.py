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

"""The simulator runs the navigation the robot runs, unmodified."""

from pathlib import Path

import pytest

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import Blueprint, BlueprintAtom
from dimos.core.global_config import GlobalConfig
from dimos.core.module import ModuleBase
from dimos.navigation.bench.ground_truth import Difficulty
from dimos.navigation.bench.runner import Episode, RunConfig, _command
from dimos.navigation.bench.suite import Case, Manifest, Rules
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.robot.unitree.go2.blueprints.basic.go2_sim import go2_sim
from dimos.robot.unitree.go2.blueprints.navigation.go2_nav import (
    _go2_nav,
    go2_nav_overrides,
    go2_nav_static,
)
from dimos.robot.unitree.go2.blueprints.navigation.go2_sim_nav import go2_sim_nav
from dimos.robot.unitree.go2.blueprints.navigation.go2_sim_nav_episode import go2_sim_nav_episode
from dimos.robot.unitree.go2.dds.blueprints import go2_nav
from dimos.spec.utils import Spec


def _atoms(blueprint: Blueprint) -> dict[str, BlueprintAtom]:
    return {atom.name: atom for atom in blueprint.active_blueprints}


def _remappings(
    blueprint: Blueprint, name: str
) -> dict[tuple[str, str], str | type[ModuleBase] | type[Spec]]:
    return {key: target for key, target in blueprint.remapping_map.items() if key[0] == name}


def test_sim_composes_the_navigation_the_robot_runs() -> None:
    sim, robot = _atoms(go2_sim_nav.solidify()), _atoms(go2_nav.solidify())
    for name in _atoms(_go2_nav.solidify()):
        assert (sim[name].module, sim[name].kwargs) == (robot[name].module, robot[name].kwargs)
        assert _remappings(go2_sim_nav.solidify(), name) == _remappings(go2_nav.solidify(), name)


def test_teleop_cancel_reaches_the_planner() -> None:
    def goal_topic(module: type[ModuleBase]) -> tuple[str | type[ModuleBase] | type[Spec], type]:
        (atom,) = (a for a in go2_nav.solidify().active_blueprints if a.module is module)
        (stream,) = (s for s in atom.streams if s.name == "goal")
        return go2_nav.solidify().remapping_map.get((atom.name, "goal"), "goal"), stream.type

    assert goal_topic(MLSPlannerNative) == goal_topic(MovementManager)


def test_one_movement_manager() -> None:
    assert [a.module for a in go2_sim_nav.solidify().active_blueprints].count(MovementManager) == 1


def test_viewer_gets_the_navigation_config() -> None:
    pytest.importorskip(
        "dimos.registry.visualization", reason="dimos-visualization is not installed"
    )
    from dimos.visualization.rerun.bridge import RerunBridgeModule

    (bridge,) = (
        a for a in go2_sim_nav.solidify().active_blueprints if a.module is RerunBridgeModule
    )
    assert go2_nav_overrides().keys() <= bridge.kwargs["visual_override"].keys()
    assert go2_nav_static().keys() <= bridge.kwargs["static"].keys()


@pytest.mark.parametrize("blueprint", [go2_sim.solidify(), go2_sim_nav.solidify()])
def test_one_worker_per_module_with_gossip_off(blueprint: Blueprint) -> None:
    # The count includes the two modules of the viewer.
    pytest.importorskip(
        "dimos.registry.visualization", reason="dimos-visualization is not installed"
    )
    overrides = blueprint.global_config_overrides
    assert overrides["n_workers"] == len(blueprint.active_blueprints)
    assert overrides["zenoh_gossip"] is False


def test_an_episode_world_waits_for_the_driver_to_load_its_scene() -> None:
    assert _atoms(go2_sim_nav_episode.solidify())["simgo2world"].kwargs["wait_for_scene"] is True


def test_dimos_run_takes_the_flags_the_bench_runner_passes(tmp_path: Path) -> None:
    # The runner saves the view of each episode.
    pytest.importorskip(
        "dimos.registry.visualization", reason="dimos-visualization is not installed"
    )
    case = Case(
        family="office",
        seed=1,
        params={},
        start=(1.0, 1.0, 0.0),
        goal=(4.0, 1.0, 0.0),
        tag="mined",
        id="mined-s1-aaaaaa",
        split="dev",
        difficulty=Difficulty(0.5, 0, 1.0, 0),
        route_length=3.0,
        scene_digest="",
    )
    config = RunConfig(suite=tmp_path / "suite.json", overrides=("--simgo2world.policy=/p.bin",))
    Manifest("test", Rules(), 0, [case]).save(config.suite)
    command = _command(config, Episode(case, tmp_path / case.id), 0)
    run = command.index("run")
    assert {flag.removeprefix("--").replace("-", "_") for flag in command[1:run:2]} <= set(
        GlobalConfig.model_fields
    )
    assert command[run + 1] == "go2-sim-nav-episode"
    BlueprintConfigParser(go2_sim_nav_episode.solidify()).parse(command[run + 2 :], environ={})
