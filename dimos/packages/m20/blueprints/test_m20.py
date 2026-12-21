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


"""``m20`` builds without hardware in each mode: real (no vendor bridge, the drivers placed on AOS and NOS, and the
navigation and relocalization m20 ran on the vendor's sensors), and sim (the same navigation on the sim twins)."""

from collections.abc import Iterable
import dataclasses
import math
import threading
from types import SimpleNamespace
import typing
from typing import Any

import numpy as np
import pytest

# The M20 blueprint reads its mounts' frames from its USD.
pytest.importorskip("pxr")

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import (
    Blueprint,
    BlueprintAtom,
    autoconnect,
    config_defaults,
)
from dimos.core.coordination.module_coordinator import stream_name_types, verify_no_name_conflicts
from dimos.core.domain_id import default_domain_id
from dimos.core.introspection.module.info import extract_rpc_info
from dimos.core.module import ModuleBase
from dimos.core.tf_module import TfModule
from dimos.hardware.hardware_module import HardwareModule, Mount
from dimos.hosted.fragment_compiler import compile_fragments, resolve_hosted_assignments
from dimos.hosted.protocol import HostDescriptor
from dimos.mapping.dim_slam.dim_slam import DimSlam
from dimos.mapping.relocalization.module import PremapModule
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.orchestration.binding import Deployed, bind, resolve
from dimos.orchestration.loader import load_and_check
from dimos.orchestration.orchestrator import Orchestrator
from dimos.packages.m20.blueprints.m20 import (
    _SPAWN,
    m20,
    m20_dim_slam,
    m20_nav_stack,
    m20_relocalization,
)
from dimos.packages.m20.modules.airy.module import M20Airy
from dimos.packages.m20.modules.airy.sim import M20AirySim
from dimos.packages.m20.modules.controller.module import M20Controller
from dimos.packages.m20.modules.controller.sim import M20ControllerSim
from dimos.packages.m20.modules.ctrlmcu.module import M20CtrlMcu
from dimos.packages.m20.modules.ctrlmcu.sim import M20CtrlMcuSim
from dimos.packages.m20.modules.rockchip_h264.module import (
    RockchipH264Camera,
    RockchipH264CameraConfig,
)
from dimos.packages.m20.modules.rockchip_h264.sim import RockchipH264CameraSim
from dimos.packages.m20.modules.vendor.connection import M20Connection
from dimos.packages.m20.modules.yesense.module import M20YesenseImu, M20YesenseImuConfig
from dimos.packages.m20.modules.yesense.sim import M20YesenseImuSim
from dimos.packages.m20.utils.constants import constants
from dimos.packages.m20.utils.usd import (
    M20_BODY,
    M20_MOUNTS,
    airy_frame,
    m20_usd,
)
from dimos.packages.sim2.modules.sim_slam.module import SimSlam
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
_AOS_DRIVERS = {
    "m20controller",
    "imu/m20yesenseimu",
    "front_camera/rockchiph264camera",
    "rear_camera/rockchiph264camera",
    "m20ctrlmcu",
}
# one driver per Airy reads the multicast on NOS, dimSLAM and the dock detector beside them on the same raw sweeps
_NOS_LIDARS = {"front_lidar/m20airy", "rear_lidar/m20airy"}
_NOS_DRIVERS = _NOS_LIDARS | {"dimslam", "m20dockdetector"}


# m20 on the vendor's sensors was these with the vendor bridge; the real mode keeps their settings
_VENDOR_NAV = autoconnect(m20_nav_stack(), m20_relocalization())


def _solid() -> Blueprint:
    blueprint = m20.solidify(choices={"M20Mode": "real"})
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
    assert _readers(blueprint, "deskewed_cloud") == {"raytracingvoxelmap", "premapmodule"}
    assert _topic(blueprint, "dimslam", "odometry") == "slam_odom"
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    assert atoms["dimslam"].kwargs["cpus"] == constants.nos_slam_cpus


def test_exactly_two_airys_each_on_its_mount() -> None:
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    assert {name for name in atoms if atoms[name].module is M20Airy} == _NOS_LIDARS
    for name in _NOS_LIDARS:
        assert atoms[name].kwargs["attached_to"] == name.partition("/")[0]
        assert (
            M20Airy.frame_ids_of(atoms[name])["lidar_link"].partition("/")[0]
            == name.partition("/")[0]
        )
    assert {getattr(M20_MOUNTS, f"{side}_lidar").name for side in ("front", "rear")} == {
        name.partition("/")[0] for name in _NOS_LIDARS
    }


def _lidar_frames(atoms: dict[str, BlueprintAtom], role: str = "lidar_link") -> set[str]:
    return {M20Airy.frame_ids_of(atoms[name])[role] for name in _NOS_LIDARS}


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
    assert _lidar_frames(atoms) == {"front_lidar/lidar_link", "rear_lidar/lidar_link"}
    # dimSLAM cuts the body: no separate filter
    assert "urdfmanagerpointclearing" not in atoms
    streams = stream_name_types(blueprint)
    assert {("lidar", PointCloud2), ("lidar_imu", Imu), ("tf", TFMessage)} <= streams
    # every stream of a lidar is shared but the files its USD names, which each serves itself
    assert {name for name, _ in streams if name.startswith(("front_lidar/", "rear_lidar/"))} == {
        f"{mount}/{stream}"
        for mount in ("front_lidar", "rear_lidar")
        for stream in ("hardware_file_request", "hardware_file_response")
    }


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
    m20_atoms = {atom.name: atom for atom in _VENDOR_NAV.solidify().active_blueprints}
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
    frames = _frame_ids(atoms["dimslam"])
    assert {frames[imu.frame] for imu in slam["imus"]} <= _lidar_frames(atoms, "imu_link")
    assert {frames[lidar.frame] for lidar in slam["lidars"]} == _lidar_frames(atoms)


def test_navigation_and_relocalization_match_m20() -> None:
    rust = {atom.name: atom for atom in _solid().active_blueprints}
    vendor = {atom.name: atom for atom in _VENDOR_NAV.solidify().active_blueprints}
    shared = {atom.name for atom in m20_nav_stack().solidify().active_blueprints} | {
        atom.name for atom in m20_relocalization().active_blueprints
    }
    # allowed to differ, each checked elsewhere: two lidars' sweep pacing and the frames their scans arrive in, map-frame-only matching, the USD's body link
    thinning = {
        "emit_every",
        "attempt_after_frames",
        "tf_frames_global",
        "tf_frames_local",
        "attempt_every_sweeps",
        "odom_frame",
        "base_frame",
    }
    for name in shared:
        rust_kwargs = {k: v for k, v in rust[name].kwargs.items() if k not in thinning}
        vendor_kwargs = {k: v for k, v in vendor[name].kwargs.items() if k not in thinning}
        assert (rust[name].module, rust_kwargs) == (vendor[name].module, vendor_kwargs)


def test_the_real_ray_tracer_matches_scans_against_the_map_frame_only() -> None:
    """The sim publishes just world -> base_link, so only the real robot (SLAM's map frame) pins the frame."""
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    assert atoms["raytracingvoxelmap"].kwargs["odom_frame"] == constants.map_frame
    sim = {atom.name: atom for atom in _VENDOR_NAV.solidify().active_blueprints}
    assert sim["raytracingvoxelmap"].kwargs["odom_frame"] == ""


def test_dimslam_runs_on_nos_a76_cores() -> None:
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    assert atoms["dimslam"].kwargs["cpus"] == constants.nos_slam_cpus
    assert all(4 <= cpu <= 7 for cpu in constants.nos_slam_cpus)


def test_every_module_config_m20_rust_builds_validates_as_its_board_will_parse_it() -> None:
    """A Host validates each module's config when it starts the fragment; nothing the blueprint sets may fail there."""
    for atom in _solid().active_blueprints:
        config_type = typing.get_type_hints(atom.module)["config"]
        # as the Host builds it: under its instance name, which mounted hardware checks its mount against
        config_type(**{**atom.kwargs, "instance_name": atom.name})


def test_the_controller_walks_on_cmd_vel_and_never_sends_gains() -> None:
    (controller,) = (a for a in _solid().active_blueprints if a.name == "m20controller")
    assert controller.kwargs["policy"] is True
    assert controller.kwargs.get("allow_gains", False) is False
    assert controller.kwargs["command_timeout_s"] == 0.4


def test_a_local_map_per_cloud_and_one_relocalization_per_sweep_of_both_lidars() -> None:
    """Each Airy publishes its own cloud per sweep: the ray tracer emits a local map per cloud (none waits for the next), and the relocalizer waits for both."""
    atoms = {atom.name: atom for atom in _solid().active_blueprints}
    m20_atoms = {atom.name: atom for atom in _VENDOR_NAV.solidify().active_blueprints}
    assert atoms["raytracingvoxelmap"].kwargs["emit_every"] == 1
    assert set(atoms["premapmodule"].kwargs["attempt_after_frames"]) == _lidar_frames(atoms)
    assert atoms["premapmodule"].kwargs["attempt_every_sweeps"] == 10
    assert m20_atoms["premapmodule"].kwargs["attempt_after_frames"] == []


@pytest.mark.parametrize(
    ("mount", "device"),
    [(M20_MOUNTS.front_camera, "/dev/video0"), (M20_MOUNTS.rear_camera, "/dev/video2")],
)
def test_each_camera_gets_its_device_its_own_mount_topics_and_focal_length(
    mount: Mount, device: str
) -> None:
    blueprint = _solid()
    name = f"{mount.name}/rockchiph264camera"
    (atom,) = (a for a in blueprint.active_blueprints if a.name == name)
    config = RockchipH264CameraConfig(**{**atom.kwargs, "instance_name": atom.name})
    assert config.device == device
    # on its own controller mount, its optical frame under it
    assert config.attached_to == mount.name
    assert RockchipH264Camera.frame_ids_of(atom)["camera_optical"] == f"{mount.name}/camera_optical"
    # onto the topics the robot's consumers read, named after the mount
    remapped = _remappings(blueprint, name)
    assert (remapped[(name, "video")], remapped[(name, "camera_info")]) == (
        mount.name,
        f"{mount.name}_info",
    )
    assert config.focal_length_px == 607.0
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
    (atom,) = (a for a in _solid().active_blueprints if a.name == "imu/m20yesenseimu")
    config = M20YesenseImuConfig(**{**atom.kwargs, "instance_name": atom.name})
    assert config.device == "/dev/ttyS9"
    # on the controller's imu mount, in the frame its twin on that mount has
    assert config.attached_to == M20_MOUNTS.imu.name
    assert M20YesenseImu.frame_ids_of(atom)["imu_link"] == "imu/imu_link"
    assert config.mount_rpy_rad == (math.pi / 2, 0.0, 0.0)
    # yesense_node's read: one 49-byte frame per 'Y' 'S' sync through syscall 0x1cb, not 256-byte chunks
    assert (config.read_syscall, config.frame_sync_bytes) == (0x1CB, 0x31)


_SIM = m20.solidify(choices={"M20Mode": "sim"})
# The M20 USD's top prim: a container, kept off tf.
_TOP = m20_usd().top_frame
_REAL = m20.solidify(choices={"M20Mode": "real"})


def _atoms(blueprint: Blueprint) -> dict[str, BlueprintAtom]:
    return {atom.name: atom for atom in blueprint.active_blueprints}


def _remappings(
    blueprint: Blueprint, name: str
) -> dict[tuple[str, str], str | type[ModuleBase] | type[Spec]]:
    return {key: target for key, target in blueprint.remapping_map.items() if key[0] == name}


def test_sim_composes_the_navigation_the_robot_runs() -> None:
    # The sim's SLAM feeds deskewed_cloud; its planner consumes the current local map.
    stack = m20_nav_stack(lidar="deskewed_cloud", planner_map="local").solidify()
    nav = _atoms(stack)
    sim = _atoms(_SIM)
    assert nav.keys() <= sim.keys()
    for name in nav:
        assert sim[name].module is nav[name].module
        assert _remappings(_SIM, name) == _remappings(stack, name)


def test_each_real_hardware_module_has_one_twin_named_after_it() -> None:
    twins: dict[type[ModuleBase], type[ModuleBase]] = {
        M20Controller: M20ControllerSim,
        M20Airy: M20AirySim,
        M20YesenseImu: M20YesenseImuSim,
        M20CtrlMcu: M20CtrlMcuSim,
        RockchipH264Camera: RockchipH264CameraSim,
    }
    real = [a.module for a in _REAL.active_blueprints]
    sim = [a.module for a in _SIM.active_blueprints]
    for hardware, twin in twins.items():
        assert twin.__name__ == f"{hardware.__name__}Sim"
        # one twin for each real instance
        assert real.count(hardware) == sim.count(twin) > 0
        assert hardware not in sim


def test_the_controllers_twin_takes_and_gives_what_the_controller_does_on_the_same_topics() -> None:
    def topics(blueprint: Blueprint, module: type[ModuleBase]) -> dict[str, tuple[str, type]]:
        (atom,) = (a for a in blueprint.active_blueprints if a.module is module)
        # the sim's topics are the robot's under the spawn point, but for those it shares
        return {
            s.name: (
                str(blueprint.remapping_map.get((atom.name, s.name), s.name)).removeprefix(
                    f"{_SPAWN.name}/"
                ),
                s.type,
            )
            for s in atom.streams
            if s.name in ("cmd_vel", "imu", "joint_state", "joint_command")
        }

    real = topics(_REAL, M20Controller)
    assert len(real) == 4 and topics(_SIM, M20ControllerSim) == real


def test_sim_slam_feeds_what_dim_slam_feeds() -> None:
    blueprint = m20.solidify(choices={"M20Mode": "sim", "M20Slam": "simslam"})
    (slam,) = (a for a in blueprint.active_blueprints if a.module is SimSlam)
    assert blueprint.remapping_map[(slam.name, "odometry")] == "slam_odom"
    assert DimSlam not in [a.module for a in blueprint.active_blueprints]


def test_the_sim_runs_dimslam_by_default_and_simslam_by_choice() -> None:
    def slams(choices: dict[str, str]) -> list[type[ModuleBase]]:
        modules = [a.module for a in m20.solidify(choices=choices).active_blueprints]
        return [module for module in modules if module in (DimSlam, SimSlam)]

    assert slams({"M20Mode": "sim"}) == [DimSlam]
    assert slams({"M20Mode": "sim", "M20Slam": "dimslam"}) == [DimSlam]
    assert slams({"M20Mode": "sim", "M20Slam": "simslam"}) == [SimSlam]
    # the real robot has no such choice: it always runs dimSLAM
    assert slams({"M20Mode": "real"}) == [DimSlam]


def test_the_sims_dimslam_is_the_robots_with_its_frames_under_the_spawn_point() -> None:
    """The real dimSLAM's config on the Airy twins' sweeps and IMU, every frame the real one's under the spawn point."""
    spawn = _SPAWN.name
    atoms = _atoms(_SIM)
    (slam,) = (a for a in atoms.values() if a.module is DimSlam)
    assert slam.name == f"{spawn}/dimslam"
    real = _atoms(_REAL)["dimslam"].kwargs
    # apart: its name, its frames (checked below), core pinning (no RK3588) and the body mask (the twins cast no point on the M20)
    apart = {"cpus", "body_mask", "tf_frames_local", "instance_name"}
    assert {k: v for k, v in slam.kwargs.items() if k not in apart} == {
        k: v for k, v in real.items() if k not in apart
    }
    assert slam.kwargs["cpus"] == [] and not slam.kwargs["body_mask"].enabled
    # each estimates its controller's body link: the real one's M20/base_link, the twin's base_link under the spawn point
    frames, real_frames = _frame_ids(slam), _frame_ids(_atoms(_REAL)["dimslam"])
    assert (frames["odom"], frames["body"]) == (
        f"{spawn}/{real_frames['odom']}",
        f"{spawn}/base_link",
    )
    assert real_frames["body"] == M20_BODY
    # the same local frames but the body, each under the spawn point by its namespace alone
    assert slam.kwargs["tf_frames_local"].items() ^ real["tf_frames_local"].items() == {
        ("body", "base_link"),
        ("body", M20_BODY),
    }
    assert {role: frame for role, frame in frames.items() if role not in ("odom", "body")} == {
        role: f"{spawn}/{frame}"
        for role, frame in real_frames.items()
        if role not in ("odom", "body")
    }
    # the frames its sweeps and IMU samples come in: the Airy twins' lidar_link
    twins = {
        M20AirySim.frame_ids_of(a)["lidar_link"] for a in atoms.values() if a.module is M20AirySim
    }
    assert {frames[lidar.frame] for lidar in slam.kwargs["lidars"]} == twins
    assert {frames[imu.frame] for imu in slam.kwargs["imus"]} <= twins
    # it reads the Airy twins' IMU stream, and publishes where SimSlam would
    airys = [a for a in atoms.values() if a.module is M20AirySim]
    assert {_SIM.remapping_map[(a.name, "imu")] for a in airys} == {
        _SIM.remapping_map[(slam.name, "imu")]
    }
    assert _SIM.remapping_map[(slam.name, "odometry")] == "slam_odom"


def _frame_ids(atom: BlueprintAtom) -> dict[str, str]:
    """``atom``'s tf role -> frame id, its namespace applied, as its module will have them."""
    return DimSlam.frame_ids_of(
        dataclasses.replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
    )


def _sim_tf(slam: str) -> dict[tuple[str, str], str]:
    """Each tf edge the sim with ``slam`` declares, and the module that publishes it."""
    return _tf(m20.solidify(choices={"M20Mode": "sim", "M20Slam": slam}))


def _tf(blueprint: Blueprint) -> dict[tuple[str, str], str]:
    """Each tf edge ``blueprint`` declares, and the module that publishes it."""
    edges: dict[tuple[str, str], str] = {}
    for atom in blueprint.active_blueprints:
        if issubclass(atom.module, HardwareModule):
            declared = atom.module.edge_ids_of(atom)
        elif issubclass(atom.module, TfModule):
            # validated, so a config's default frames and edges are there
            config = typing.get_type_hints(atom.module)["config"].model_validate(atom.kwargs)
            namespace = atom.name.rpartition("/")[0]
            frames = {
                **config.tf_frames_global,
                **{
                    r: f"{namespace}/{f}" if namespace else f
                    for r, f in config.tf_frames_local.items()
                },
            }
            declared = {(frames[parent], frames[child]) for parent, child in config.tf_edges}
        else:
            continue
        for edge in declared:
            assert edge not in edges, f"{edge} has two publishers"
            edges[edge] = atom.module.__name__
    return edges


def _one_path_between_any_two(edges: Iterable[tuple[str, str]]) -> None:
    """The undirected tf graph has no cycle: one path between any two frames it connects."""
    group: dict[str, str] = {}

    def root(frame: str) -> str:
        while group.setdefault(frame, frame) != frame:
            frame = group[frame]
        return frame

    for parent, child in edges:
        a, b = root(parent), root(child)
        assert a != b, f"{parent} -> {child} closes a cycle"
        group[a] = b


def test_simslam_changes_no_tf_dimslam_declares() -> None:
    """SimSlam stands in for dimSLAM: the same edges, map -> base_link published by it instead."""
    dimslam, simslam = _sim_tf("dimslam"), _sim_tf("simslam")
    assert dimslam.keys() == simslam.keys()
    spawn = _SPAWN.name
    slam_edge = (f"{spawn}/map", f"{spawn}/base_link")
    assert (dimslam[slam_edge], simslam[slam_edge]) == ("DimSlam", "SimSlam")
    assert {e: m for e, m in dimslam.items() if e != slam_edge} == {
        e: m for e, m in simslam.items() if e != slam_edge
    }
    # the mount holds map, the SLAM estimates map -> base_link, the controller's twin's tree starts there: one path between any two frames
    assert (spawn, f"{spawn}/map") in dimslam
    assert not any(f"{spawn}/{_TOP}" in edge for edge in dimslam), "the USD's top prim is on tf"
    _one_path_between_any_two(dimslam)


def test_the_real_tree_hangs_the_body_link_from_dimslams_map() -> None:
    edges = set(_tf(_REAL))
    assert (constants.map_frame, M20_BODY) in edges
    # the controller's tree starts at the USD's top prim, so the body link has two parents and one path between any two frames
    assert (_TOP, M20_BODY) in edges
    _one_path_between_any_two(edges)


def test_simslam_gives_dimslams_outputs_on_the_same_topics() -> None:
    def outputs(slam: str, module: type[ModuleBase]) -> set[tuple[str, str, type]]:
        blueprint = m20.solidify(choices={"M20Mode": "sim", "M20Slam": slam})
        (atom,) = (a for a in blueprint.active_blueprints if a.module is module)
        return {
            (s.name, str(blueprint.remapping_map.get((atom.name, s.name), s.name)), s.type)
            for s in atom.streams
            if s.direction == "out"
        }

    assert outputs("simslam", SimSlam) == outputs("dimslam", DimSlam)


class _StandingWorld:
    """A world whose M20 stands 0.4 m up, 2 m along x, turned a quarter."""

    lock = threading.Lock()
    time = 7.0

    def joints(self, robot: str) -> tuple[list[str], Any]:
        return [], np.zeros((0, 3))

    def entity(self, robot: str) -> Any:
        s = math.sin(math.pi / 4)
        return SimpleNamespace(pose=np.array([2.0, 0.0, 0.4, 0.0, 0.0, s, s]), velocity=np.zeros(6))


@pytest.mark.parametrize("slam_frame", [None, _TOP, M20_BODY])
def test_the_body_twin_puts_odom_on_tf_only_with_no_slam_module(
    slam_frame: str | None, monkeypatch: pytest.MonkeyPatch
) -> None:
    body = M20ControllerSim(
        attached_to="main",
        instance_name="main/m20controllersim",
        odom_frame="map",
        slam_frame=slam_frame,
    )
    try:
        sent: list[Any] = []
        monkeypatch.setattr(
            body, "_tf", SimpleNamespace(publish=lambda *t: sent.extend(t), dispose=lambda: None)
        )
        monkeypatch.setattr(body.odom, "publish", lambda odometry: None)
        body._world = _StandingWorld()  # type: ignore[assignment]
        body._publish_pose()
        placed = [t for t in sent if t.child_frame_id == "main/base_link"]
        if slam_frame is None:
            (edge,) = placed
            assert (edge.frame_id, edge.ts) == ("main/map", 7.0)
            assert (edge.frame_id, edge.child_frame_id) in body.tf_edge_ids
        else:
            assert placed == []
        static = {(t.frame_id, t.child_frame_id) for t in body.static_transforms()}
        assert (("main/M20", "main/base_link") in static) == (slam_frame == _TOP)
    finally:
        body.stop()


def test_a_slam_frame_below_the_root_link_is_refused() -> None:
    with pytest.raises(ValueError, match="slam_frame"):
        M20ControllerSim(
            attached_to="main",
            instance_name="main/m20controllersim",
            slam_frame=f"{M20_MOUNTS.imu.frame}",
        )


@pytest.mark.parametrize("blueprint", [_REAL, _SIM], ids=["real", "sim"])
def test_teleop_cancel_reaches_the_planner(blueprint: Blueprint) -> None:
    def goal_topic(module: type[ModuleBase]) -> tuple[str | type[ModuleBase] | type[Spec], type]:
        (atom,) = (a for a in blueprint.active_blueprints if a.module is module)
        (stream,) = (s for s in atom.streams if s.name == "goal")
        return blueprint.remapping_map.get((atom.name, "goal"), "goal"), stream.type

    assert goal_topic(MLSPlannerNative) == goal_topic(MovementManager)


def test_only_the_controller_takes_velocity_on_the_real_robot() -> None:
    """The navigation's cmd_vel reaches the M20 controller and nothing else."""
    readers = [
        atom.module
        for atom in _REAL.active_blueprints
        for stream in atom.streams
        if stream.type is Twist
        and stream.direction == "in"
        and _REAL.remapping_map.get((atom.name, stream.name), stream.name) == "cmd_vel"
    ]
    assert readers == [M20Controller]


def test_one_movement_manager() -> None:
    assert [a.module for a in _SIM.active_blueprints].count(MovementManager) == 1


def test_vendor_is_the_default_mode() -> None:
    assert [a.name for a in m20.solidify().active_blueprints] == [
        a.name for a in m20.solidify(choices={"M20Mode": "vendor"}).active_blueprints
    ]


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


@pytest.mark.parametrize("mode", ["real", "rust", "vendor"])
def test_the_patrol_file_binds_to_the_real_robots_modules(mode: str) -> None:
    assert _patrol_file_checked_against(m20.solidify(choices={"M20Mode": mode})) == ()


def test_the_patrol_waits_idle_for_a_patrol_request() -> None:
    """Launching m20 starts no activity: the orchestrator sits in Idle until "patrol" arrives."""
    (orchestrator,) = (atom for atom in _solid().active_blueprints if atom.module is Orchestrator)
    nodes = {node.name: node for node in load_and_check(orchestrator.kwargs["file"]).nodes}
    initial = nodes["Robot"].initial
    assert initial is not None
    idle = nodes[initial]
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

    assert has_orchestrator({"M20Mode": "real"})
    assert has_orchestrator({"M20Mode": "real", "M20Orchestrator": "on"})
    assert not has_orchestrator({"M20Mode": "real", "M20Orchestrator": "off"})


# Each real sensor and its sim twin, by the controller mount both attach to.
_SENSOR_TWINS = (
    (M20Airy, M20AirySim, M20_MOUNTS.front_lidar),
    (M20Airy, M20AirySim, M20_MOUNTS.rear_lidar),
    (M20YesenseImu, M20YesenseImuSim, M20_MOUNTS.imu),
    (RockchipH264Camera, RockchipH264CameraSim, M20_MOUNTS.front_camera),
    (RockchipH264Camera, RockchipH264CameraSim, M20_MOUNTS.rear_camera),
)


def _on_mount(blueprint: Blueprint, module: type[HardwareModule], mount: str) -> BlueprintAtom:
    (atom,) = (
        a
        for a in blueprint.active_blueprints
        if a.module is module and a.kwargs.get("attached_to") == mount
    )
    return atom


def test_each_real_sensor_is_a_hardware_module_on_its_controller_mount() -> None:
    """Every M20 sensor hangs off the controller's USD: attached to its mount, in that mount's namespace."""
    for real, _, mount in _SENSOR_TWINS:
        assert issubclass(real, HardwareModule)
        atom = _on_mount(_REAL, real, mount.name)
        assert atom.name.rpartition("/")[0] == mount.name
        assert mount.frame in M20Controller.mounts.roles().values()


def test_each_twin_stamps_the_frames_its_real_driver_does() -> None:
    """dimSLAM, the dock detector and the ctrlmcu tell the devices apart by frame, so a twin's frames are its real driver's, under the sim's spawn point."""
    spawn = _SPAWN.name
    for real, twin, mount in _SENSOR_TWINS:
        real_frames = real.frame_ids_of(_on_mount(_REAL, real, mount.name))
        twin_frames = twin.frame_ids_of(_on_mount(_SIM, twin, mount.name))
        assert twin_frames == {role: f"{spawn}/{real_frames[role]}" for role in twin_frames}
    assert {
        M20Airy.frame_ids_of(_on_mount(_REAL, M20Airy, mount.name))["lidar_link"]
        for mount in (M20_MOUNTS.front_lidar, M20_MOUNTS.rear_lidar)
    } == {airy_frame(M20_MOUNTS.front_lidar), airy_frame(M20_MOUNTS.rear_lidar)}


@pytest.mark.self_hosted  # validating the sim config fetches the Office 555 scene (1.1 MB)
def test_m20_simulation_uses_the_checkout_domain_and_allows_override() -> None:
    parser = BlueprintConfigParser(m20.solidify(choices={"M20Mode": "sim"}))
    assert parser.parse(environ={}).global_config["domain_id"] == default_domain_id()
    override = parser.parse(["--domain-id", "m20-cell"], environ={})
    assert override.global_config["domain_id"] == "m20-cell"


def test_vendor_velocity_is_gated_and_relocalizes_seven_sweeps() -> None:
    blueprint = m20.solidify(choices={"M20Mode": "vendor"})
    atoms = {atom.module: atom for atom in blueprint.active_blueprints}
    assert M20Controller not in atoms
    manager = atoms[MovementManager]
    connection = atoms[M20Connection]
    assert blueprint.remapping_map.get((manager.name, "cmd_vel")) == "requested_cmd_vel"
    assert blueprint.remapping_map.get((connection.name, "odometry")) == "slam_odom"
    matcher = atoms[PremapModule].kwargs["relocalize"]
    assert matcher.min_frames == matcher.max_frames == 7
    assert matcher.fitness_threshold == 0.65
