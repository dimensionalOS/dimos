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


"""``m20`` builds without hardware in each mode: vendor (all of it where the run starts), rust (no vendor bridge, the
drivers placed on AOS and NOS), sim (the same navigation) and sim-bench."""

from dataclasses import replace
import math
import typing

import pytest

from dimos.core.coordination.blueprint_config.fields import (
    module_config_cls,
    validate_module_config,
)
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import Blueprint, BlueprintAtom, autoconnect
from dimos.core.coordination.module_coordinator import stream_name_types, verify_no_name_conflicts
from dimos.core.domain_id import default_domain_id
from dimos.core.global_config import GlobalConfig
from dimos.core.introspection.module.info import extract_rpc_info
from dimos.core.module import ModuleBase
from dimos.hardware.sensors.camera.rockchip_h264.module import RockchipH264CamerasConfig
from dimos.hardware.sensors.imu.yesense.module import YesenseImuConfig
from dimos.hosted.fragment_compiler import compile_fragments, resolve_hosted_assignments
from dimos.hosted.protocol import HostDescriptor
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.embodiment.m20 import M20
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.orchestration.binding import Deployed, bind, resolve
from dimos.orchestration.loader import load_and_check
from dimos.orchestration.orchestrator import Orchestrator
from dimos.perception.fiducial.detector import FiducialDetector
from dimos.robot.deeprobotics.m20.blueprints.m20 import (
    m20,
    m20_dim_slam,
    m20_nav_stack,
    m20_relocalization,
)
from dimos.robot.deeprobotics.m20.connection import M20Connection
from dimos.robot.deeprobotics.m20.constants import MAP_FRAME, NOS_SLAM_CPUS
from dimos.robot.deeprobotics.m20.controller.module import M20Controller
from dimos.robot.deeprobotics.m20.rerun import m20_nav_overrides, m20_nav_static
from dimos.simulation.m20_sim.world import SIM_M20, STEP_LIMIT
from dimos.spec.utils import Spec

_REVISION = "revision-1"
_HOSTS = (
    HostDescriptor(host_id="gos", name="gos", tags={}, revision=_REVISION, active_run_ids=()),
    HostDescriptor(
        host_id="aos", name="aos", tags={"board": "aos"}, revision=_REVISION, active_run_ids=()
    ),
    HostDescriptor(
        host_id="nos", name="nos", tags={"board": "nos"}, revision=_REVISION, active_run_ids=()
    ),
)
_AOS_DRIVERS = {"m20controller", "yesenseimu", "rockchiph264cameras", "m20ctrlmcu"}
# one driver per Airy reads the multicast on NOS, dimSLAM and the dock detector beside them on the same raw sweeps
_NOS_LIDARS = {"front_lidar/airy", "rear_lidar/airy"}
_NOS_DRIVERS = _NOS_LIDARS | {"dimslam", "m20dockdetector"}


# the navigation and relocalization as their defaults set them, which the rust mode keeps
_DEFAULT_NAV = autoconnect(m20_nav_stack(), m20_relocalization())


def _solid() -> Blueprint:
    blueprint = m20.solidify(choices={"M20Mode": "rust"})
    verify_no_name_conflicts(blueprint)
    return blueprint


def _placement(blueprint: Blueprint) -> dict[str, str]:
    return resolve_hosted_assignments(blueprint, _HOSTS, local_host_id="gos", revision=_REVISION)


def test_drivers_on_aos_lidars_and_dimslam_on_nos_and_the_rest_where_the_run_starts() -> None:
    placement = _placement(_solid())
    assert {name for name, host in placement.items() if host == "aos"} == _AOS_DRIVERS
    assert {name for name, host in placement.items() if host == "nos"} == _NOS_DRIVERS
    assert {
        host for name, host in placement.items() if name not in _AOS_DRIVERS | _NOS_DRIVERS
    } == {"gos"}
    assert len(compile_fragments(_solid(), placement, run_id="r", revision=_REVISION)) == 3


def test_the_dock_detector_reads_the_lidars_raw_sweeps() -> None:
    blueprint = _solid()
    assert _readers(blueprint, "lidar") == {"dimslam", "m20dockdetector"}
    assert _readers(blueprint, "dock_pose") == {"m20controller"}
    assert _readers(blueprint, "dock_obstacle") == {"m20controller"}
    assert _readers(blueprint, "charge_manager_config") == {"m20controller"}
    assert _readers(blueprint, "body_height") == {"m20dockdetector"}
    assert "m20dockdetector" in _readers(blueprint, "dock_state")
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    for name in _NOS_LIDARS:
        # the vendor driver's 0.2 m minimum and its rounding: reflective_column_node's points to the bit
        assert atoms[name].kwargs["min_distance"] == 0.2
        assert atoms[name].kwargs["fused_multiply_add"] is True


def test_dimslam_runs_on_nos_reads_the_raw_sweeps_and_the_map_reads_its_deskewed_cloud() -> None:
    blueprint = _solid()
    placement = _placement(blueprint)
    assert placement["dimslam"] == "nos"
    assert _readers(blueprint, "lidar") == {"dimslam", "m20dockdetector"}
    assert _readers(blueprint, "lidar_imu") == {"dimslam"}
    assert _readers(blueprint, "deskewed_cloud") == {
        "raytracingvoxelmap",
        "premapmodule",
        "lidarrelocalization",
    }
    assert _topic(blueprint, "dimslam", "odometry") == "slam_odom"
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    assert atoms["dimslam"].kwargs["cpus"] == list(NOS_SLAM_CPUS)


def test_exactly_two_airys_each_publishing_its_mount() -> None:
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    assert {name for name in atoms if name.endswith("/airy")} == _NOS_LIDARS
    for name in _NOS_LIDARS:
        assert atoms[name].kwargs["mount_parent_frame_id"] == "base_link"


def _topic(blueprint: Blueprint, module: str, stream: str) -> object:
    return blueprint.remapping_map.get((module, stream), stream)


def _readers(blueprint: Blueprint, topic: str) -> set[str]:
    return {
        atom.name
        for atom in blueprint.active_blueprints
        for stream in atom.streams
        if stream.direction == "in" and _topic(blueprint, atom.name, stream.name) == topic
    }


def test_both_lidars_publish_raw_sweeps_onto_one_stream() -> None:
    blueprint = _solid()
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    for lidar in _NOS_LIDARS:
        assert (_topic(blueprint, lidar, "lidar"), _topic(blueprint, lidar, "imu")) == (
            "lidar",
            "lidar_imu",
        )
        assert _topic(blueprint, lidar, "tf") == "tf"
        assert not any(key.startswith("body_filter") for key in atoms[lidar].kwargs)
    assert {atoms[name].kwargs["frame_id"] for name in _NOS_LIDARS} == {"front_lidar", "rear_lidar"}
    # dimSLAM cuts the body: no separate filter
    assert "urdfmanagerpointclearing" not in atoms
    streams = stream_name_types(blueprint)
    assert {("lidar", PointCloud2), ("lidar_imu", Imu), ("tf", TFMessage)} <= streams
    assert not any(name.startswith(("front_lidar", "rear_lidar")) for name, _ in streams)


def test_the_controller_serves_viewers_the_usd_with_no_urdf() -> None:
    blueprint = _solid()
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    assert "urdfmanager" not in atoms
    servers = [
        atom.name
        for atom in blueprint.active_blueprints
        if {"render_file_request", "file_info"} <= {stream.name for stream in atom.streams}
    ]
    assert len(servers) == 1, servers


def test_each_airys_power_cycle_reaches_the_ctrlmcu_on_aos() -> None:
    blueprint = _solid()
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    for lidar in _NOS_LIDARS:
        assert _topic(blueprint, lidar, "lidar_command") == "lidar_command"
        assert atoms[lidar].kwargs["power_cycle_max_attempts"] > 0
    assert _topic(blueprint, "m20ctrlmcu", "lidar_command") == "lidar_command"
    ctrlmcu = atoms["m20ctrlmcu"].kwargs
    assert ctrlmcu["allow_power"] is True
    # the vendor's "both lidars on" (basic_server, entering navigation), and nothing else at startup
    assert ctrlmcu["startup_commands"] == [("lidar_power", 0x0001_0001)]
    assert _placement(blueprint)["m20ctrlmcu"] == "aos"


def test_the_controllers_status_leds_reach_the_ctrlmcu() -> None:
    blueprint = _solid()
    assert (
        _topic(blueprint, "m20controller", "led_status")
        == _topic(blueprint, "m20ctrlmcu", "led_status")
        == "led_status"
    )


def test_the_ray_tracer_subsamples_as_m20() -> None:
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    m20_atoms = {atom.name: atom for atom in _DEFAULT_NAV.solidify().active_blueprints}
    for key in ("pre_trace_subsample", "ray_subsample"):
        assert (
            atoms["raytracingvoxelmap"].kwargs[key] == m20_atoms["raytracingvoxelmap"].kwargs[key]
        )


def test_dimslam_keeps_its_own_lidar_and_imu_frames() -> None:
    """The shared streams carry every frame; dimSLAM keeps the ones m20_dim_slam lists, which the lidars publish."""
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    slam = atoms["dimslam"].kwargs
    expected = m20_dim_slam().blueprints[0].kwargs
    assert (slam["lidars"], slam["imus"]) == (expected["lidars"], expected["imus"])
    lidar_frames = {atoms[name].kwargs["imu_frame_id"] for name in _NOS_LIDARS}
    assert {imu.frame_id for imu in slam["imus"]} <= lidar_frames
    assert {lidar.frame_id for lidar in slam["lidars"]} == lidar_frames


def test_navigation_and_relocalization_match_m20() -> None:
    rust = {atom.name: atom for atom in _solid().active_blueprints}
    default = {atom.name: atom for atom in _DEFAULT_NAV.solidify().active_blueprints}
    shared = {atom.name for atom in m20_nav_stack().solidify().active_blueprints} | {
        atom.name for atom in m20_relocalization().active_blueprints
    }
    # only the per-sweep pacing of two lidars differs (checked in its own test), and the rust mode matches scans
    # against the map frame alone (checked in the test below)
    thinning = {"emit_every", "attempt_after_frames", "attempt_every_sweeps", "odom_frame"}
    for name in shared:
        rust_kwargs = {
            key: value for key, value in rust[name].kwargs.items() if key not in thinning
        }
        default_kwargs = {
            key: value for key, value in default[name].kwargs.items() if key not in thinning
        }
        assert (rust[name].module, rust_kwargs) == (default[name].module, default_kwargs)


def test_the_robot_ray_tracers_match_scans_against_the_map_frame_only() -> None:
    """The sim publishes just world -> base_link, so only the robot modes (SLAM's map frame) pin the frame."""
    for solid in (_RUST, _VENDOR):
        atoms = {atom.name: atom for atom in solid.active_blueprints}
        assert atoms["raytracingvoxelmap"].kwargs["odom_frame"] == MAP_FRAME
    sim = {atom.name: atom for atom in _DEFAULT_NAV.solidify().active_blueprints}
    assert sim["raytracingvoxelmap"].kwargs["odom_frame"] == ""


def test_dimslam_runs_on_nos_a76_cores() -> None:
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    assert atoms["dimslam"].kwargs["cpus"] == list(NOS_SLAM_CPUS)
    assert all(4 <= cpu <= 7 for cpu in NOS_SLAM_CPUS)


def test_every_module_config_m20_rust_builds_validates_as_its_board_will_parse_it() -> None:
    """A Host validates each module's config when it starts the fragment; nothing the blueprint sets may fail there."""
    for atom in _solid().active_blueprints:
        config_type = typing.get_type_hints(atom.module)["config"]
        config_type(**{key: value for key, value in atom.kwargs.items() if key != "instance_name"})


def test_the_controller_walks_on_cmd_vel_and_never_sends_gains() -> None:
    (controller,) = (a for a in _solid().active_blueprints if a.name == "m20controller")
    assert controller.kwargs["policy"] is True
    assert controller.kwargs.get("allow_gains", False) is False
    assert controller.kwargs["command_timeout_s"] == 0.4


def test_a_local_map_per_cloud_and_one_relocalization_per_sweep_of_both_lidars() -> None:
    """Each Airy publishes its own cloud per sweep: the ray tracer emits a local map per cloud (none waits for the next), and the relocalizer waits for both."""
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    m20_atoms = {atom.name: atom for atom in _DEFAULT_NAV.solidify().active_blueprints}
    assert atoms["raytracingvoxelmap"].kwargs["emit_every"] == 1
    lidar_frames = {
        atoms[name].kwargs["frame_id"] for name in ("front_lidar/airy", "rear_lidar/airy")
    }
    assert set(atoms["lidarrelocalization"].kwargs["attempt_after_frames"]) == lidar_frames
    assert atoms["lidarrelocalization"].kwargs["attempt_every_sweeps"] == 10
    assert m20_atoms["lidarrelocalization"].kwargs["attempt_after_frames"] == []


def test_the_cameras_get_the_m20s_devices_mounts_and_focal_length() -> None:
    (atom,) = (a for a in _solid().active_blueprints if a.name == "rockchiph264cameras")
    config = RockchipH264CamerasConfig(
        **{k: v for k, v in atom.kwargs.items() if k != "instance_name"}
    )
    assert (config.front_device, config.rear_device) == ("/dev/video0", "/dev/video2")
    assert (config.front_camera_xyz, config.rear_camera_xyz) == (
        (0.37646, 0.0, 0.03738),
        (-0.37646, 0.0, 0.03738),
    )
    assert (config.front_camera_yaw_rad, config.rear_camera_yaw_rad, config.focal_length_px) == (
        0.0,
        math.pi,
        607.0,
    )
    assert (config.width, config.height, config.fps, config.bitrate_bps, config.deskew) == (
        1920,
        1080,
        30,
        9_000_000,
        False,
    )
    # the 1280-wide focal length, which the driver scales to the stream's width: x1.5 at 1080p
    assert config.focal_length_px * config.width / config.focal_length_width_px == 607.0 * 1.5


def test_the_serial_body_imu_gets_the_m20s_uart_and_mount() -> None:
    (atom,) = (a for a in _solid().active_blueprints if a.name == "yesenseimu")
    config = YesenseImuConfig(**{k: v for k, v in atom.kwargs.items() if k != "instance_name"})
    assert (config.device, config.frame_id, config.imu_xyz) == (
        "/dev/ttyS9",
        "imu_link",
        (0.0632, -0.0268, -0.0435),
    )
    assert config.mount_rpy_rad == (math.pi / 2, 0.0, 0.0)
    # yesense_node's read: one 49-byte frame per 'Y' 'S' sync through syscall 0x1cb, not 256-byte chunks
    assert (config.read_syscall, config.frame_sync_bytes) == (0x1CB, 0x31)


# The robot's connection gates nav velocity, the sim world takes it directly.
_SIM = m20.solidify(choices={"M20Mode": "sim"})
_SIM_BENCH = m20.solidify(choices={"M20Mode": "sim-bench"})
_RUST = m20.solidify(choices={"M20Mode": "rust"})
_VENDOR = m20.solidify(choices={"M20Mode": "vendor"})


def _atoms(blueprint: Blueprint) -> dict[str, BlueprintAtom]:
    return {atom.name: atom for atom in blueprint.active_blueprints}


def _remappings(
    blueprint: Blueprint, name: str
) -> dict[tuple[str, str], str | type[ModuleBase] | type[Spec]]:
    return {key: target for key, target in blueprint.remapping_map.items() if key[0] == name}


def test_sim_composes_the_navigation_the_robot_runs() -> None:
    sim, sim_stack, robot_stack = (
        _atoms(_SIM),
        _atoms(m20_nav_stack(SIM_M20).solidify()),
        _atoms(m20_nav_stack().solidify()),
    )
    assert sim_stack.keys() == robot_stack.keys()
    for name in robot_stack:
        assert (sim[name].module, sim[name].kwargs) == (
            sim_stack[name].module,
            sim_stack[name].kwargs,
        )
        assert _remappings(_SIM, name) == _remappings(m20_nav_stack().solidify(), name)


def test_the_sim_plans_only_steps_its_policy_climbs() -> None:
    assert SIM_M20.steppable == STEP_LIMIT
    assert replace(SIM_M20, steppable=M20.steppable) == M20


def test_the_world_feeds_the_streams_the_vendor_lio_and_the_urdf_manager_read() -> None:
    assert _remappings(_SIM, "simm20world") == {
        ("simm20world", "lidar"): "slam_body_points",
        ("simm20world", "odometry"): "slam_odom",
        ("simm20world", "joint_state"): "coordinator_joint_state",
    }


@pytest.mark.parametrize("blueprint", [_VENDOR, _RUST, _SIM], ids=["vendor", "rust", "sim"])
def test_teleop_cancel_reaches_the_planner(blueprint: Blueprint) -> None:
    def goal_topic(module: type[ModuleBase]) -> tuple[str | type[ModuleBase] | type[Spec], type]:
        (atom,) = (a for a in blueprint.active_blueprints if a.module is module)
        (stream,) = (s for s in atom.streams if s.name == "goal")
        return blueprint.remapping_map.get((atom.name, "goal"), "goal"), stream.type

    assert goal_topic(MLSPlannerNative) == goal_topic(MovementManager)


def test_only_the_controller_takes_velocity_on_the_rust_stack() -> None:
    """The navigation's cmd_vel reaches the M20 controller and nothing else."""
    readers = [
        atom.module
        for atom in _RUST.active_blueprints
        for stream in atom.streams
        if stream.type is Twist
        and stream.direction == "in"
        and _RUST.remapping_map.get((atom.name, stream.name), stream.name) == "cmd_vel"
    ]
    assert readers == [M20Controller]


def test_one_movement_manager() -> None:
    assert [a.module for a in _SIM.active_blueprints].count(MovementManager) == 1


def test_viewer_gets_the_navigation_config() -> None:
    pytest.importorskip(
        "dimos.registry.visualization", reason="dimos-visualization is not installed"
    )
    from dimos.visualization.rerun.bridge import RerunBridgeModule

    (bridge,) = (a for a in _SIM.active_blueprints if a.module is RerunBridgeModule)
    assert m20_nav_overrides().keys() <= bridge.kwargs["visual_override"].keys()
    assert m20_nav_static().keys() <= bridge.kwargs["static"].keys()


@pytest.mark.parametrize("blueprint", [_SIM, _SIM_BENCH], ids=["sim", "sim-bench"])
def test_one_worker_per_module_with_gossip_off(blueprint: Blueprint) -> None:
    # The count includes the two modules of the viewer.
    pytest.importorskip(
        "dimos.registry.visualization", reason="dimos-visualization is not installed"
    )
    overrides = blueprint.global_config_overrides
    assert overrides["n_workers"] == len(blueprint.active_blueprints)
    assert overrides["zenoh_gossip"] is False


def test_every_mode_solidifies_and_vendor_is_the_default() -> None:
    for mode in ("vendor", "rust", "sim", "sim-bench"):
        verify_no_name_conflicts(m20.solidify(choices={"M20Mode": mode}))
    assert _atoms(m20.solidify()).keys() == _atoms(_VENDOR).keys()
    assert M20Connection in {atom.module for atom in _VENDOR.active_blueprints}


def test_sim_bench_is_sim_with_an_episode_driver() -> None:
    assert _atoms(_SIM_BENCH).keys() == _atoms(_SIM).keys() | {"episodedriver"}


def _patrol_file_checked_against(blueprint: Blueprint) -> tuple[str, ...]:
    """The problems the Orchestrator would raise at startup binding its file to `blueprint`'s modules."""
    atoms = blueprint.active_blueprints
    (orchestrator,) = (atom for atom in atoms if atom.module is Orchestrator)
    deployed = Deployed(
        modules=frozenset(atom.name for atom in atoms),
        rpcs={
            f"{atom.name}.{name}": extract_rpc_info(fn)
            for atom in atoms
            for name, fn in atom.module.rpcs.items()
        },
        streams={
            f"{atom.name}.{stream.name}": stream.type for atom in atoms for stream in atom.streams
        },
    )
    definition = resolve(
        load_and_check(orchestrator.kwargs["file"]),
        "",
        deployed.modules,
        orchestrator.kwargs["aliases"],
    )
    return bind(definition, deployed).problems


@pytest.mark.parametrize("blueprint", [_VENDOR, _RUST], ids=["vendor", "rust"])
def test_the_patrol_file_binds_to_either_stacks_modules(blueprint: Blueprint) -> None:
    assert _patrol_file_checked_against(blueprint) == ()


def test_the_patrol_waits_idle_for_a_patrol_request() -> None:
    """Launching m20 starts no activity: the orchestrator sits in Idle until "patrol" arrives."""
    (orchestrator,) = (atom for atom in _solid().active_blueprints if atom.module is Orchestrator)
    nodes = {node.name: node for node in load_and_check(orchestrator.kwargs["file"]).nodes}
    idle = nodes[nodes["Robot"].initial]
    assert idle.name == "Idle" and idle.activity is None and not idle.children
    assert [(t.on, t.if_, t.goto) for t in idle.transitions] == [
        ("Orchestrator.orchestrator_request", "request == 'patrol'", "Mission")
    ]


def test_the_patrol_is_a_choice_on_by_default() -> None:
    """M20Orchestrator=off leaves the patrol out; the default (and on) includes it."""

    def has_orchestrator(choices: dict[str, str]) -> bool:
        return any(
            atom.module is Orchestrator for atom in m20.solidify(choices=choices).active_blueprints
        )

    for mode in ("vendor", "rust"):
        assert has_orchestrator({"M20Mode": mode})
        assert has_orchestrator({"M20Mode": mode, "M20Orchestrator": "on"})
        assert not has_orchestrator({"M20Mode": mode, "M20Orchestrator": "off"})


def test_m20_simulation_uses_the_checkout_domain_and_allows_override() -> None:
    parser = BlueprintConfigParser(m20.solidify(choices={"M20Mode": "sim"}))
    assert parser.parse(environ={}).global_config["domain_id"] == default_domain_id()
    override = parser.parse(["--domain-id", "m20-cell"], environ={})
    assert override.global_config["domain_id"] == "m20-cell"


def test_the_tag_detector_is_a_choice_off_by_default() -> None:
    """M20TagDetector=on puts the front camera's tags into the tag relocalizer. The default leaves the detector out."""
    off = m20.solidify(choices={"M20Mode": "rust"})
    assert not any(atom.module is FiducialDetector for atom in off.active_blueprints)

    on = m20.solidify(choices={"M20Mode": "rust", "M20TagDetector": "on"})
    verify_no_name_conflicts(on)
    detector = next(atom for atom in on.active_blueprints if atom.module is FiducialDetector)
    pinned = {
        key: value
        for key, value in detector.kwargs.items()
        if key in module_config_cls(detector).model_fields
    }
    validate_module_config(detector, pinned, GlobalConfig())
    assert _topic(on, detector.name, "video") == "front_camera"
    assert _readers(on, "detections") == {"fiducialrelocalization"}
    assert detector.name in _readers(on, "map_source")
    assert _readers(on, "relocalization_estimate") == {"premapmodule"}
