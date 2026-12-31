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


"""The M20: one blueprint for the real robot on either stack and its simulation, picked with ``--choice M20Mode=...``.

``vendor`` (default) runs the M20 on the vendor's stack: ``M20Connection`` sends velocity, posture and dock commands
through basic_server and the drdds-zenoh-bridge on NOS (``deploy/setup.sh`` installs it), and the bridge publishes
the vendor LIO's body clouds and odometry as ``slam_body_points`` and ``slam_odom``, with the odometry's transform on
tf. The voxel map, MLS planning, local planner, follower and continuous relocalization run on those, all on the
machine that starts the run (GOS).

``rust`` runs the M20 on our Rust stack alone, no vendor DrDDS, rl_deploy or yesense_node: dimSLAM, the
voxel map, MLS planning, local planner, follower and continuous relocalization.

Both run the patrol orchestrator (``m20_patrol.toml``: it waits until "patrol" arrives on ``orchestrator_request``,
then patrols the premap's named locations and docks to charge; "stop" ends it; ``--choice M20Orchestrator=off``
leaves it out).

``sim`` drives the simulated walking M20 with the same navigation stack to a clicked goal. ``sim-bench`` is ``sim``
with one nav-bench case driven against it (``dimos nav-bench`` runs it).

In ``rust``, AOS (a ``dimos host`` tagged ``board=aos``) runs the M20 controller (the motor bus, batteries and the
walking policy that takes ``cmd_vel``; it refuses the bus while the vendor's rl_deploy runs), the Yesense body IMU on
its UART, the cameras and the body MCU. NOS (``board=nos``) takes the Airys' multicast on its own lidar NIC and runs
one driver per Airy, dimSLAM and the dock detector beside them. Everything else runs on the machine that starts the
run (GOS): the ray tracer, planners, relocalization and the orchestrator.

Both Airys publish their raw sweeps onto one ``lidar`` stream (their IMUs onto ``lidar_imu``), each in its own frame
(front_lidar, rear_lidar). dimSLAM tells the lidars apart by frame_id, deskews each sweep, cuts the robot's body out
of it and publishes it on ``deskewed_cloud`` in that lidar's frame: the ray tracer traces each from its own lidar's
origin and relocalization places each by tf at its stamp. dimSLAM runs on the rear lidar's IMU alone (two IMUs ran
under real time on the RK3588).
"""

from __future__ import annotations

from pathlib import Path

from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.core.module import Module
from dimos.core.transport import ZenohTransport
from dimos.hardware.sensors.camera.rockchip_h264.module import RockchipH264Cameras
from dimos.hardware.sensors.imu.yesense.module import YesenseImu
from dimos.hardware.sensors.lidar.robosense.module import Airy
from dimos.mapping.dim_slam.dim_slam import DimSlam
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.navigation.bench.driver import EpisodeDriver
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.orchestration.orchestrator import Orchestrator
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_LATEST_WINS, Topic as ZenohTopic
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.blueprints.m20_shared import (
    m20_dim_slam,
    m20_nav_stack,
    m20_relocalization,
)
from dimos.robot.deeprobotics.m20.camera import M20CameraRelay
from dimos.robot.deeprobotics.m20.connection import M20Connection
from dimos.robot.deeprobotics.m20.constants import MAP_FRAME, NOS_SLAM_CPUS
from dimos.robot.deeprobotics.m20.controller.dock_detector import M20DockDetector
from dimos.robot.deeprobotics.m20.controller.module import M20Controller
from dimos.robot.deeprobotics.m20.ctrlmcu.module import M20CtrlMcu
from dimos.robot.deeprobotics.m20.model import M20_MODEL, M20StandingJointState
from dimos.robot.deeprobotics.m20.rerun import m20_sim_rerun_config
from dimos.robot.urdf_manager import UrdfManager
from dimos.simulation.m20_sim.world import SIM_M20, SimM20World
from dimos.visualization.vis_module import vis_module

# The `dimos host` tags of the boards: AOS has the IMU, cameras and motor bus wired to it, NOS the lidars' network.
AOS = {"board": "aos"}
NOS = {"board": "nos"}


def _airy(
    frame: str,
    group: str,
    lidar_ip: str,
    ports: tuple[int, int, int],
    mount_xyz: tuple[float, float, float],
    mount_rpy: tuple[float, float, float],
    **settings: Any,
) -> Blueprint:
    """One of the M20's Airys onto the shared `lidar` and `lidar_imu`, namespaced by its frame, its mount on the global tf."""
    msop_port, difop_port, imu_port = ports
    return (
        Airy.blueprint(
            frame_id=frame,
            # the IMU samples are rotated into the lidar's axes, so they share its frame
            imu_frame_id=frame,
            group=group,
            lidar_ip=lidar_ip,
            msop_port=msop_port,
            difop_port=difop_port,
            imu_port=imu_port,
            mount_parent_frame_id=constants.BASE_FRAME,
            mount_xyz=mount_xyz,
            mount_rpy=mount_rpy,
            # the vendor driver's config.yaml: 0.1 to 60 m, PTP-synced lidar clock (settings may narrow the range)
            **{
                "min_distance": 0.1,
                "max_distance": 60.0,
                "use_lidar_clock": True,
                "cpus": list(constants.NOS_LIDAR_CPUS),
                # reboot an Airy silent for 10 s (on 12-08 the rear one kept its IMU and DIFOP but stopped lasing)
                "no_scan_reboot_s": 10.0,
                "startup_grace_s": 60.0,
                "reboot_backoff_s": 60.0,
                "reboot_max_attempts": 3,
                # a lidar the reboots didn't bring back: its power rail off and on through the ctrlmcu (that lidar alone)
                "power_cycle_max_attempts": 2,
                "power_cycle_backoff_s": 60.0,
                **settings,
            },
        )
        .remappings([(Airy, "imu", "lidar_imu")])
        .namespace(frame, shared={"lidar", "lidar_imu", "lidar_command"})
    )


def _airys(**both: Any) -> MetaBlueprint:
    """Both Airys at their mounts, `both` settings to each."""
    c = constants
    return autoconnect(
        _airy(
            c.FRONT_LIDAR_FRAME,
            c.FRONT_LIDAR_GROUP,
            c.FRONT_LIDAR_IP,
            c.FRONT_LIDAR_PORTS,
            c.FRONT_LIDAR_XYZ_M,
            c.FRONT_LIDAR_RPY,
            **both,
        ),
        _airy(
            c.REAR_LIDAR_FRAME,
            c.REAR_LIDAR_GROUP,
            c.REAR_LIDAR_IP,
            c.REAR_LIDAR_PORTS,
            c.REAR_LIDAR_XYZ_M,
            c.REAR_LIDAR_RPY,
            **both,
        ),
    )


def _patrol(robot: type[Module]) -> ChoiceAtom:
    """The patrol as a choice: it patrols the premap's named locations and docks to charge, idle until "patrol" arrives
    on orchestrator_request. `robot` is the module its file calls M20."""
    return ChoiceAtom(
        name="M20Orchestrator",
        default="on",
        choices={
            "on": Orchestrator.blueprint(
                file=Path(__file__).parent / "m20_patrol.toml", aliases={"M20": robot.name}
            ),
            "off": autoconnect(),
        },
    )


_m20_vendor = (
    autoconnect(
        M20CameraRelay.blueprint(instance_name="M20CameraRelay"),
        # velocity, posture and dock commands through basic_server and the bridge
        M20Connection.blueprint().remappings([(M20Connection, "odometry", "slam_odom")]),
        UrdfManager.blueprint(model=M20_MODEL),
        # the vendor stack reports no joint angles, so the model stands
        M20StandingJointState.blueprint(),
        # the connection gates the navigation's velocity before it reaches the robot
        m20_nav_stack(odom_frame=MAP_FRAME).remappings(
            [(MovementManager, "cmd_vel", "requested_cmd_vel")]
        ),
        # 7 raw scans: a right office match scores ~0.8, the best wrong one ~0.6 (fewer find wrong places, more miss right ones)
        m20_relocalization(scan_window=7),
        _patrol(M20Connection),
    )
    # 5 workers share the 11 Python modules on GOS's 8 cores; the bridge on NOS uses fixed dimos/ keys, so no namespace
    .global_config(n_workers=5, transport="zenoh", domain_id="")
    .transports(
        {
            ("front_camera", CompressedVideo): ZenohTransport.spec(
                ZenohTopic("dimos/front_camera", CompressedVideo, qos=QOS_LATEST_WINS)
            ),
            ("rear_camera", CompressedVideo): ZenohTransport.spec(
                ZenohTopic("dimos/rear_camera", CompressedVideo, qos=QOS_LATEST_WINS)
            ),
        }
    )
)

_m20_rust = autoconnect(
    # the motor bus, batteries and walking policy on AOS; gains reach the motors only once an operator allows them
    M20Controller.blueprint(
        policy=True,
        # the vendor bridge's cmd_vel timeout (it resends at 10 Hz, so rl_deploy's 0.15 s never fires)
        command_timeout_s=0.4,
    )
    .remappings([(M20Controller, "joint_state", "coordinator_joint_state")])
    .hosted(tags=AOS),
    # dock(): the reflector posts' pose, beside the Airy drivers on NOS so their sweeps never leave it
    M20DockDetector.blueprint().hosted(tags=NOS),
    # both Airys' raw sweeps on NOS (its own lidar NIC takes their multicast)
    _airys(
        # the vendor NOS driver's 0.2 m minimum: what reflective_column_node and charge_manager's obstacle check see
        min_distance=0.2,
        # rounded as the vendor driver's build rounds (fused multiply-adds): reflective_column_node's points to the bit
        fused_multiply_add=True,
    ).hosted(tags=NOS),
    # the Yesense body IMU on AOS's 16550 UART, at its mount on the M20
    YesenseImu.blueprint(
        device="/dev/ttyS9",
        # AOS's vendor kernel hands this UART's bytes only to syscall 0x1cb (what yesense_node calls), never read(2)
        read_syscall=0x1CB,
        # one frame per sync as yesense_node reads: a 256 B read waits to fill (5 frames, 25 ms bursts)
        frame_sync_bytes=constants.YESENSE_FRAME_BYTES,
        frame_id=constants.IMU_FRAME,
        imu_xyz=constants.IMU_XYZ_M,
        mount_rpy_rad=constants.IMU_MOUNT_RPY_RAD,
    ).hosted(tags=AOS),
    # AOS's two cameras at full 1080p30, centers from the Deep Robotics docs; bitrate is the 720p 4 Mb/s times the pixel ratio
    RockchipH264Cameras.blueprint(
        width=1920,
        height=1080,
        bitrate_bps=9_000_000,
        front_camera_xyz=(0.37646, 0.0, 0.03738),
        rear_camera_xyz=(-0.37646, 0.0, 0.03738),
    ).hosted(tags=AOS),
    # the body MCU (power, fans, lights) on AOS's /dev/ttyS3 in ctrlmcu_node's place, and the Airys' power cycles
    M20CtrlMcu.blueprint(
        allow_power=True,
        # what basic_server sends on entering navigation (usage mode 1), the mode this stack always drives in
        startup_commands=[("lidar_power", 0x0001_0001)],
    ).hosted(tags=AOS),
    # dimSLAM beside the lidar drivers on NOS (their NIC, its free A76 cores), reading the raw sweeps on lidar / lidar_imu
    m20_dim_slam(cpus=NOS_SLAM_CPUS).remappings([(DimSlam, "imu", "lidar_imu")]).hosted(tags=NOS),
    # dimSLAM's deskewed, body-masked sweeps in each lidar's frame; a local map per cloud, so none waits for the next one
    m20_nav_stack(lidar="deskewed_cloud", emit_every=1, odom_frame=MAP_FRAME),
    # ... and, as Jeff asked, an attempt about once a second: every 10th sweep of the Airys' 10 Hz (a count, not a timer)
    m20_relocalization(
        lidar="deskewed_cloud",
        attempt_after_frames=[constants.FRONT_LIDAR_FRAME, constants.REAR_LIDAR_FRAME],
        attempt_every_sweeps=10,
    ),
    _patrol(M20Controller),
).global_config(
    n_workers=5,
    transport="zenoh",
    # zenoh shared memory off: with it, big messages (sweeps, maps, RPC replies) were dropped silently between boards
    zenoh_shm=False,
)


_m20_sim = autoconnect(
    vis_module(viewer_backend=global_config.viewer, rerun_config=m20_sim_rerun_config()),
    SimM20World.blueprint().remappings(
        [
            (SimM20World, "lidar", "slam_body_points"),
            (SimM20World, "odometry", "slam_odom"),
            # the sim's measured joint angles pose the same URDF the vendor stack shows
            (SimM20World, "joint_state", "coordinator_joint_state"),
        ]
    ),
    # the sim steps the vendor MJCF, so its viewers get the URDF made from it (the Rust stack's controller serves the USD)
    UrdfManager.blueprint(model=M20_MODEL),
    m20_nav_stack(SIM_M20),
    # gossip off: with it on, zenoh's pending-connection bug keeps native modules spawned together from linking
).global_config(zenoh_gossip=False, n_workers=9)

_m20_sim_bench = autoconnect(
    _m20_sim, SimM20World.blueprint(wait_for_scene=True), EpisodeDriver.blueprint()
).global_config(n_workers=10)

m20 = autoconnect(
    ChoiceAtom(
        name="M20Mode",
        default="vendor",
        choices={
            "vendor": _m20_vendor,
            "rust": _m20_rust,
            "sim": _m20_sim,
            "sim-bench": _m20_sim_bench,
        },
    )
)


def vendor_stack() -> MetaBlueprint:
    """Vendor M20 stack with ``M20Orchestrator`` still unresolved.

    Compositions that must stay on vendor streams include this so
    ``--choice M20Orchestrator=off`` still removes the patrol.
    """
    return _m20_vendor
