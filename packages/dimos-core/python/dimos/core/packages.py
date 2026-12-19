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

"""Ownership and direct sibling requirements for the planned Python distributions."""

from collections.abc import Iterator
from contextlib import contextmanager
from importlib.metadata import PackageNotFoundError, version
from importlib.util import find_spec
from pathlib import Path
import shlex

from dimos import DIMOS_PROJECT_ROOT, IS_CHECKOUT

# Every package lists its blueprints and modules in a file of this folder, named after it.
REGISTRY = "dimos.registry"

# Match complete dotted components, most specific first during lookup.
MODULE_OWNERS = {
    "dimos.__init__": "dimos-core",
    "dimos.agents": "dimos-agents",
    "dimos.agents.agent_spec": "dimos-core",
    "dimos.agents.annotation": "dimos-core",
    "dimos.agents.blueprints.demo_agent_camera": "app",
    "dimos.agents.capabilities": "dimos-core",
    "dimos.agents.mcp.constants": "dimos-core",
    "dimos.agents.mcp.tool_stream": "dimos-core",
    "dimos.agents.skill_result": "dimos-core",
    "dimos.agents.skills.test_teleop_skills": "app",
    "dimos.agents.test_annotation": "dimos-core",
    "dimos.agents.test_capabilities": "dimos-core",
    "dimos.agents.test_skill_result": "dimos-core",
    "dimos.cli": "dimos-core",
    "dimos.cloud": "app",
    "dimos.codebase_checks": "app",
    "dimos.constants": "dimos-core",
    "dimos.control": "dimos-control",
    "dimos.control.tasks.cartesian_ik_task": "dimos-manipulation",
    "dimos.control.tasks.eef_twist_task": "dimos-manipulation",
    "dimos.control.tasks.g1_groot_wbc_task": "dimos-unitree",
    "dimos.control.tasks.pose_target_ik": "dimos-manipulation",
    "dimos.control.tasks.teleop_ik_task": "dimos-manipulation",
    "dimos.control.tasks.test_pose_target_ik": "dimos-manipulation",
    "dimos.control.teleop_coordinator": "dimos-manipulation",
    "dimos.core": "dimos-core",
    "dimos.core.test_build_native_modules": "app",
    "dimos.core.test_builtin_native_modules": "app",
    "dimos.e2e_tests": "app",
    "dimos.evals": "app",
    "dimos.experimental": "app",
    "dimos.experimental.isolated_python": "dimos-core",
    "dimos.experimental.memory": "dimos-core",
    "dimos.hardware": "dimos-hardware",
    "dimos.hardware.sensors.camera.spec": "dimos-core",
    "dimos.hardware.sensors.lidar.pointlio.test_wiring": "app",
    "dimos.hosted": "dimos-core",
    "dimos.imitation": "dimos-imitation",
    "dimos.imitation.collection.episode": "dimos-core",
    "dimos.imitation.collection.test_episode": "dimos-core",
    "dimos.manipulation": "dimos-manipulation",
    "dimos.mapping": "dimos-mapping",
    "dimos.mapping.dim_slam.demo_dim_slam_realsense": "app",
    "dimos.mapping.models": "dimos-core",
    "dimos.mapping.occupancy.gradient": "dimos-core",
    "dimos.mapping.occupancy.inflation": "dimos-core",
    "dimos.mapping.occupancy.test_gradient": "dimos-core",
    "dimos.mapping.occupancy.test_inflation": "dimos-core",
    "dimos.mapping.occupancy.test_visualizations": "dimos-core",
    "dimos.mapping.occupancy.visualizations": "dimos-core",
    "dimos.mapping.osm.demo_osm": "app",
    "dimos.mapping.relocalization.test_blueprints": "app",
    "dimos.mapping.utils.distance": "dimos-core",
    "dimos.mapping.voxels.keys": "dimos-core",
    "dimos.memory": "dimos-core",
    "dimos.memory.cli.test_render_store": "app",
    "dimos.memory.semantic_search": "dimos-models",
    "dimos.message_codegen": "app",
    "dimos.messages": "dimos-core",
    "dimos.models": "dimos-models",
    "dimos.models.vl.base": "dimos-core",
    "dimos.models.vl.types": "dimos-core",
    "dimos.msgs": "dimos-core",
    "dimos.navigation": "dimos-navigation",
    "dimos.navigation.base": "dimos-core",
    "dimos.navigation.bench.test_driver": "dimos-unitree",
    "dimos.navigation.bench.test_runner": "dimos-unitree",
    "dimos.navigation.bench.test_scorer": "dimos-unitree",
    "dimos.navigation.go2.replanning_a_star.controllers": "dimos-core",
    "dimos.navigation.go2.replanning_a_star.min_cost_astar_ext": "dimos-astar",
    "dimos.navigation.go2.replanning_a_star.path_distancer": "dimos-core",
    "dimos.navigation.go2.replanning_a_star.spec": "dimos-core",
    "dimos.navigation.spec": "dimos-core",
    "dimos.orchestration": "dimos-orchestration",
    "dimos.perception": "dimos-perception",
    "dimos.perception.detection.detectors": "dimos-models",
    "dimos.perception.detection.detectors.base": "dimos-core",
    "dimos.perception.detection.type": "dimos-core",
    "dimos.perception.experimental.object_tracking_spec": "dimos-core",
    "dimos.perception.experimental.spatial_memory_spec": "dimos-core",
    "dimos.perception.fiducial.blueprints.desk_marker_tf": "app",
    "dimos.perception.fiducial.blueprints.test_desk_marker_tf": "app",
    "dimos.perception.localize.demo_blueprints": "app",
    "dimos.perception.stereo.test_rgbd_mesh": "app",
    "dimos.porcelain": "dimos-core",
    "dimos.protocol": "dimos-core",
    "dimos.robot": "dimos-robots",
    "dimos.robot.all_blueprints": "dimos-core",
    "dimos.robot.assets": "dimos-core",
    "dimos.robot.assets.mjcf": "dimos-simulation",
    "dimos.robot.drone": "dimos-drone",
    "dimos.robot.external_blueprints": "dimos-core",
    "dimos.robot.flowbase.blueprints.flowbase_keyboard_teleop": "app",
    "dimos.robot.flowbase.blueprints.test_flowbase_keyboard_teleop": "app",
    "dimos.robot.get_all_blueprints": "dimos-core",
    "dimos.robot.manipulators": "dimos-arms",
    "dimos.robot.raw_robot_bridge": "dimos-arms",
    "dimos.robot.raw_robot_bridge_constants": "dimos-arms",
    "dimos.robot.roboplan_body_filter": "dimos-manipulation",
    "dimos.robot.test_all_blueprints": "app",
    "dimos.robot.test_all_blueprints_generation": "app",
    "dimos.robot.test_all_blueprints_merge": "dimos-core",
    "dimos.robot.test_blueprints_cross_processes": "app",
    "dimos.robot.test_external_blueprints": "dimos-core",
    "dimos.robot.test_get_all_blueprints": "dimos-core",
    "dimos.robot.test_navigation_blueprints": "dimos-unitree",
    "dimos.robot.test_raw_robot_bridge": "dimos-arms",
    "dimos.robot.unitree": "dimos-unitree",
    "dimos.robot.unitree.go2.dds.msgs.CompressedVideo": "dimos-core",
    "dimos.robot.urdf_manager": "dimos-core",
    "dimos.robot.urdf_manager_point_clearing": "dimos-manipulation",
    "dimos.simulation": "dimos-simulation",
    "dimos.simulation.engines.mujoco_g1_connection": "dimos-unitree",
    "dimos.simulation.engines.test_mujoco_g1_connection": "dimos-unitree",
    "dimos.simulation.go2_sim": "dimos-unitree",
    "dimos.simulation.habitat.blueprints": "app",
    "dimos.simulation.m20_policy_sim": "dimos-robots",
    "dimos.simulation.m20_sim": "dimos-robots",
    "dimos.simulation.sim_world.test_premap": "dimos-unitree",
    "dimos.spec": "dimos-core",
    "dimos.stream": "dimos-agents",
    "dimos.stream.audio.base": "dimos-core",
    "dimos.stream.audio.sounddevice_loader": "dimos-core",
    "dimos.stream.audio.test_base": "dimos-core",
    "dimos.stream.audio.test_sounddevice_loader": "dimos-core",
    "dimos.teleop": "dimos-teleop",
    "dimos.teleop.webxr.controller_types": "dimos-core",
    "dimos.test_conftest": "dimos-core",
    "dimos.test_constants": "dimos-core",
    "dimos.types": "dimos-core",
    "dimos.utils": "dimos-core",
    "dimos.visualization": "dimos-visualization",
    "dimos.visualization.rerun.constants": "dimos-core",
    "dimos.visualization.rerun.init": "dimos-core",
    "dimos.visualization.rerun.renderer": "dimos-core",
    "dimos.visualization.rerun.spec": "dimos-core",
    "dimos.visualization.rerun.test_renderer": "dimos-core",
    "dimos.visualization.vis_module": "dimos-core",
    "dimos.web": "dimos-web",
    "dimos.web.lcm_codec": "dimos-core",
    "experimental.gateway": "app",
}

CAPABILITIES = (
    "dimos-visualization",
    "dimos-web",
    "dimos-hardware",
    "dimos-mapping",
    "dimos-navigation",
    "dimos-perception",
    "dimos-models",
    "dimos-agents",
    "dimos-control",
    "dimos-manipulation",
    "dimos-simulation",
    "dimos-teleop",
    "dimos-imitation",
    "dimos-orchestration",
)
ROBOTS = ("dimos-unitree", "dimos-arms", "dimos-drone", "dimos-robots")

REQUIRES: dict[str, tuple[str, ...]] = {
    "dimos-core": (),
    # The compiled A* search. It holds no Python file and needs no other package.
    "dimos-astar": (),
    **{capability: ("dimos-core",) for capability in CAPABILITIES},
    "dimos-agents": ("dimos-core", "dimos-web"),
    "dimos-navigation": ("dimos-core", "dimos-mapping", "dimos-astar"),
    "dimos-manipulation": ("dimos-core", "dimos-control", "dimos-perception", "dimos-mapping"),
    "dimos-simulation": ("dimos-core", "dimos-control", "dimos-mapping"),
    "dimos-teleop": ("dimos-core", "dimos-control"),
    "dimos-imitation": ("dimos-core", "dimos-control", "dimos-manipulation"),
    # A robot requires what its driver and its default blueprints need. What only a heavier
    # blueprint needs is optional: an agent, teleoperation, the viewer.
    "dimos-drone": ("dimos-core", "dimos-web"),  # core starts the web dashboard of drone-basic
    "dimos-unitree": (
        "dimos-core",
        "dimos-control",
        "dimos-hardware",
        "dimos-mapping",
        "dimos-navigation",
        "dimos-perception",
        "dimos-simulation",
    ),
    "dimos-arms": ("dimos-core", "dimos-control", "dimos-manipulation"),
    "dimos-robots": (
        "dimos-core",
        "dimos-arms",
        "dimos-control",
        "dimos-hardware",
        "dimos-mapping",
        "dimos-navigation",
        "dimos-orchestration",
        "dimos-simulation",
    ),
    "app": ("dimos-core", *CAPABILITIES, *ROBOTS),
}


def owner(module: str) -> str | None:
    """The distribution that owns a module, by the longest prefix in the map."""
    if module == "dimos":
        return MODULE_OWNERS["dimos.__init__"]
    if module.startswith(f"{REGISTRY}."):
        # The file is named after the package without dimos-. The application has no prefix.
        name = module.removeprefix(f"{REGISTRY}.")
        return next(
            (package for package in REQUIRES if package.removeprefix("dimos-") == name), None
        )
    while module:
        if module in MODULE_OWNERS:
            return MODULE_OWNERS[module]
        module = module.rpartition(".")[0]
    return None


def installed_version(distribution: str | None) -> str | None:
    """None when it is not installed. A bare checkout has no distribution at all."""
    try:
        return version(distribution) if distribution else None
    except PackageNotFoundError:
        return None


def missing_package(error: ImportError) -> str | None:
    """The dimos package that is not installed and owns the module an import did not find."""
    package = owner(error.name or "")
    if package is None or installed_version(package) is not None:
        return None
    # Source checkouts can provide the package without distribution metadata.
    if find_spec(f"{REGISTRY}.{package.removeprefix('dimos-')}") is not None:
        return None
    return package


def install_command(package: str) -> str:
    """The command that installs a dimos package into this environment.

    A plain `uv sync` of a checkout installs every package. Only a sync of one package
    leaves others out, so the command adds the missing one and keeps the rest as it is.
    uv finds the checkout from the working directory, so from outside the checkout the
    command names it.
    """
    if not IS_CHECKOUT:
        core_version = installed_version("dimos-core")
        return (
            f"pip install {package}=={core_version}" if core_version else f"pip install {package}"
        )
    if Path.cwd().is_relative_to(DIMOS_PROJECT_ROOT):
        return f"uv sync --package {package} --inexact"
    project = shlex.quote(str(DIMOS_PROJECT_ROOT))
    return f"uv sync --project {project} --package {package} --inexact"


class MissingPackageError(ModuleNotFoundError):
    """An import failed because a dimos package is not installed."""


@contextmanager
def name_missing_package(what: str) -> Iterator[None]:
    """Name the dimos package to install when an import in the block does not find it.

    `what` starts the message: "<what> needs dimos-mapping: pip install dimos-mapping".
    In a checkout the command is the one of `install_command()`.
    Any other failed import passes through unchanged.
    """
    try:
        yield
    except ModuleNotFoundError as error:
        package = missing_package(error)
        if package is None:
            raise
        raise MissingPackageError(
            f"{what} needs {package}: {install_command(package)}", name=error.name
        ) from error
