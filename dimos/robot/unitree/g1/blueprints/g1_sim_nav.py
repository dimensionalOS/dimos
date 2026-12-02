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

"""G1 navigation driving the simulated walking G1 to a clicked goal."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.navigation.global_planner.viz import nav_visual_override, render_path
from dimos.navigation.local_planner.viz import motion_visual_override
from dimos.robot.unitree.g1.blueprints._nav import (
    PLANNER_VIZ_HZ,
    VOXEL_SIZE_M,
    WALL_CLEARANCE_M,
    g1_nav_stack,
)
from dimos.robot.unitree.g1.config import G1_LIDAR_FRAME, G1_TF_MODEL
from dimos.robot.urdf_manager import UrdfManager
from dimos.simulation.g1_sim.world import SIM_G1, SimG1World
from dimos.visualization.vis_module import vis_module

if TYPE_CHECKING:
    from rerun._baseclasses import Archetype
    from rerun.blueprint import Blueprint

    from dimos.msgs.nav_msgs.LineSegments3D import LineSegments3D


def _scene_lines(scene: LineSegments3D) -> Archetype:
    return scene.to_rerun(radii=0.01)


def _rerun_blueprint() -> Blueprint:
    # rerun is heavy, loaded only in the viewer's worker
    import rerun as rr
    import rerun.blueprint as rrb

    return rrb.Blueprint(
        rrb.Spatial3DView(
            origin="world",
            name="G1 sim",
            background=rrb.Background(kind="SolidColor", color=[0, 0, 0]),
            line_grid=rrb.LineGrid3D(plane=rr.components.Plane3D.XY.with_distance(0.5)),
        ),
        rrb.TimePanel(state="hidden"),
        rrb.SelectionPanel(state="hidden"),
    )


def g1_sim_rerun_config() -> dict[str, Any]:
    """The sim's view: the navigation maps, paths and goal, plus the scene's outlines."""
    return {
        "blueprint": _rerun_blueprint,
        "tf_axes": 0.35,
        "visual_override": {
            "world/lidar": None,
            "world/planner_path": render_path,
            **nav_visual_override(PLANNER_VIZ_HZ, VOXEL_SIZE_M, WALL_CLEARANCE_M),
            **motion_visual_override(embodiment=SIM_G1),
            "world/scene": _scene_lines,
        },
    }


g1_sim_nav = autoconnect(
    vis_module(viewer_backend=global_config.viewer, rerun_config=g1_sim_rerun_config()),
    # the world stands in for the Mid-360, Point-LIO, the joint reader and the walking controller
    SimG1World.blueprint().remappings([(SimG1World, "joint_state", "coordinator_joint_state")]),
    UrdfManager.blueprint(model=G1_TF_MODEL, root_frame=G1_LIDAR_FRAME),
    g1_nav_stack(SIM_G1),
    # gossip off: with it on, zenoh's pending-connection bug keeps native modules spawned together from linking
).global_config(zenoh_gossip=False, n_workers=9, robot_model="unitree_g1")
