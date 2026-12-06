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


"""GO2DDS blueprints: the robot-side stack on the Jetson, and the viewer that dials it."""

from functools import partial
import os
from typing import Any

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.core.global_config import global_config
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.mapping.ray_tracing.viz import MAP_REGIONS_ENTITY, render_map_region
from dimos.mapping.relocalization.cloud_relocalizer import MID360_NAV
from dimos.mapping.relocalization.module import PremapModule
from dimos.navigation.global_planner.mls_planner.viz import (
    SURFACE_MAP_ENTITY,
    render_surface_region,
)
from dimos.navigation.global_planner.viz import HEIGHT_RANGE
from dimos.robot.unitree.go2.blueprints.navigation.go2_nav import (
    WALL_CLEARANCE_M,
    _go2_nav,
    go2_nav_overrides,
    go2_nav_static,
)
from dimos.robot.unitree.go2.dds.module import GO2DDS, GO2L1Lidar
from dimos.robot.unitree.go2.nav_3d_config import NAV_VIEWER_TOPICS, voxel_size
from dimos.robot.unitree.keyboard_teleop import KeyboardTeleop
from dimos.visualization.vis_module import vis_module

# The Host daemon on the Jetson is the robot's zenoh router (the Go2 forwards 7447 to it,
# so a viewer dials go22); every process here, GO2DDS included, dials it on loopback.
HOST_ROUTER = "tcp/127.0.0.1:7447"


def host_router() -> str | None:
    """Fail fast when nothing serves HOST_ROUTER; zenoh would only warn and run deaf."""
    from dimos.hosted.machine import local_host

    local = local_host()
    if local is None:
        return "no Host router on this machine: `dimos host start`"
    if local.client_endpoint != HOST_ROUTER:
        return f"the Host router listens on {local.client_endpoint}, not {HOST_ROUTER}"
    return None


JETSON: dict[str, Any] = {"iface": "enP8p1s0"}

go2_dds = (
    GO2DDS.blueprint(**JETSON)
    .global_config(transport="zenoh", zenoh_connect=HOST_ROUTER, robot_model="unitree_go2")
    .requirements(host_router)
)

# The head L1 stays off and Point-LIO owns odom, so GO2DDS publishes no lidar, odometry or
# odom tf edge. Its raw L1 cloud and body IMU move aside so only the MID-360 reaches
# Point-LIO's inputs.
_MID360_KWARGS: dict[str, Any] = {**JETSON, "lidar_on": False, "tf_root": "mid360_link"}
_MID360_REMAPPINGS = [
    (GO2DDS, "odometry", "go2_odometry_unused"),
    (GO2DDS, "lidar", "go2_lidar_unused"),
    (GO2DDS, "lidar_raw", "l1_lidar_raw"),
    (GO2DDS, "lidar_imu", "l1_lidar_imu"),
    (GO2DDS, "imu", "go2_imu"),
]
go2_dds_mid360 = GO2DDS.blueprint(**_MID360_KWARGS).remappings(_MID360_REMAPPINGS)

# The robot-side nav modules. The Mid-360 IP comes from MID360__LIDAR_IP; host_ip is auto-detected.
_go2_nav_stack = autoconnect(
    GO2DDS.blueprint(**_MID360_KWARGS, obstacle_avoidance=False).remappings(_MID360_REMAPPINGS),
    mid360_for_pointlio(),
    _go2_nav,
    PremapModule.blueprint(world_frame="odom", live_cloud="local_map", relocalize=MID360_NAV),
    PointLio.blueprint(),
)

# Headless: go2-dds-mid360-viewer on another machine is the screen.
go2_nav = _go2_nav_stack.global_config(
    transport="zenoh",
    zenoh_connect=HOST_ROUTER,
    n_workers=11,
    robot_model="unitree_go2",
).requirements(host_router)

# go2-nav plus the head L1's deskewed scans on l1_lidar, in Point-LIO's odom. The later
# GO2DDS atom wins and spins the L1 up. go2-nav's remappings still apply.
go2_nav_l1 = autoconnect(
    go2_nav,
    GO2DDS.blueprint(**JETSON, lidar_raw_on=True, tf_root="mid360_link", obstacle_avoidance=False),
    GO2L1Lidar.blueprint(),
).global_config(n_workers=12)

# h264 lands here off `video`; jpeg is redirected onto it, whichever the robot serves
# keyboard driving always; navigation and its odometry are choices (--choice navigation=off, --choice odometry=go2)
go2_dds_choices = (
    autoconnect(
        GO2DDS.blueprint(**JETSON),
        KeyboardTeleop.blueprint(publish_only_when_active=True),
        ChoiceAtom(
            name="navigation",
            default="on",
            choices={
                "off": autoconnect(),
                "on": autoconnect(
                    _go2_nav,
                    ChoiceAtom(
                        name="odometry",
                        default="pointlio",
                        choices={
                            # replaces the GO2DDS above: its odometry and lidar renamed out of Point-LIO's way
                            "pointlio": autoconnect(
                                GO2DDS.blueprint(
                                    **_MID360_KWARGS, obstacle_avoidance=False
                                ).remappings(_MID360_REMAPPINGS),
                                mid360_for_pointlio(),
                                PointLio.blueprint(),
                                PremapModule.blueprint(
                                    world_frame="odom",
                                    live_cloud="local_map",
                                    relocalize=MID360_NAV,
                                ),
                            ),
                            # the Go2's built-in odometry and head L1 lidar, no extra sensor
                            "go2": GO2DDS.blueprint(**JETSON, obstacle_avoidance=False),
                        },
                    ),
                ).global_config(n_workers=11),
            },
        ),
    )
    .global_config(transport="zenoh", zenoh_connect=HOST_ROUTER, robot_model="unitree_go2")
    .requirements(host_router)
)

CAMERA_ENTITY = "world/video"


def _camera_info_to_pinhole(camera_info: Any) -> Any:
    """Log the pinhole onto the camera image's entity instead of camera_info's own.

    Entities are named after topics, so the two land on sibling paths, and a Pinhole only
    projects its own entity and its children, hence a frustum that draws but stays empty.
    No ``optical_frame``: the video's frame_id already anchors it, a second parent is
    rejected.
    """
    return camera_info.to_rerun(image_topic=CAMERA_ENTITY)


def _image_to_camera(image: Any) -> Any:
    """GO2DDS's jpeg `image` onto the h264 `video` entity, so the pane is encoder-blind."""
    return [(CAMERA_ENTITY, image.to_rerun())]


def _rerun_blueprint(hidden: tuple[str, ...] = ()) -> Any:
    """Split layout: camera feed + 3D world, as the WebRTC go2 blueprint has."""
    import rerun as rr
    import rerun.blueprint as rrb

    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial2DView(origin=CAMERA_ENTITY, name="Camera"),
            rrb.Spatial3DView(
                origin="world",
                name="3D",
                background=rrb.Background(kind="SolidColor", color=[0, 0, 0]),
                line_grid=rrb.LineGrid3D(plane=rr.components.Plane3D.XY.with_distance(0.5)),
                # Hidden rather than dropped: still in the entity tree, tickable in the
                # viewer.
                overrides={
                    "world/pointlio_map": rrb.EntityBehavior(visible=False),
                    "world/lidar": rrb.EntityBehavior(visible=False),
                    "world/nodes": rrb.EntityBehavior(visible=False),
                    "world/node_edges": rrb.EntityBehavior(visible=False),
                    **{path: rrb.EntityBehavior(visible=False) for path in hidden},
                },
            ),
            column_shares=[1, 2],
        ),
        rrb.TimePanel(state="hidden"),
        rrb.SelectionPanel(state="hidden"),
    )


def _render_map(msg: Any) -> Any:
    return msg.to_rerun(voxel_size=0.01)


def _rerun_config(
    visual_override: dict[str, Any] | None = None, hidden: tuple[str, ...] = ()
) -> dict[str, Any]:
    """The bridge's own view, plus whatever the layer above it adds."""
    return {
        "blueprint": partial(_rerun_blueprint, hidden),
        "tf_axes": 0.5,
        # The robot box hangs off base_link on its own entity: a static transform
        # under world/tf would override the live one.
        "static": go2_nav_static(),
        "visual_override": {
            "world/camera_info": _camera_info_to_pinhole,
            "world/image": _image_to_camera,
            "world/pointlio_map": _render_map,
            "world/lidar": _render_map,
            **go2_nav_overrides(),
            **(visual_override or {}),
        },
    }


# The viewer half alone, for the machine with the screen. Zenoh keeps the newest sample
# per topic, so the drop sits in front of the wifi instead of rerun's lossless stream
# replaying history. `topics` is one subscription per name: unlisted never crosses the link.
# The router is named, not scouted: behind wifi multicast scouting finds nothing
# (docs/usage/transports/zenoh.md). --robot-ip still adds its endpoint alongside.
GO2_ROUTER = os.environ.get("DIMOS_GO2_ROUTER", "tcp/go22:7447")
# The storey the mesh is cut to, in odom (origin: the lidar at start, ~0.5m above the floor).
VIEW_Z_BAND = (-0.5, 2.3)


def nav_viewer(
    extra_topics: tuple[str, ...] = (),
    visual_override: dict[str, Any] | None = None,
    hidden: tuple[str, ...] = (),
) -> Any:
    return vis_module(
        viewer_backend=global_config.viewer,
        rerun_config={
            **_rerun_config(
                {
                    MAP_REGIONS_ENTITY: partial(
                        render_map_region,
                        voxel_size=voxel_size,
                        height_range=HEIGHT_RANGE,
                    ),
                    SURFACE_MAP_ENTITY: partial(
                        render_surface_region,
                        voxel_size=voxel_size,
                        wall_clearance_m=WALL_CLEARANCE_M,
                        clearance_clamp_m=1.0,
                    ),
                    **(visual_override or {}),
                },
                hidden,
            ),
            "topics": [*NAV_VIEWER_TOPICS, *extra_topics],
        },
    )


VIEWER_GLOBAL_CONFIG = {
    "transport": "zenoh",
    # a client: the router forwards to clients only, never between peers
    "zenoh_mode": "client",
    "zenoh_connect": GO2_ROUTER,
    # the router appears well after the robot's dimos run, keep dialing until it does
    "zenoh_connect_timeout": 120.0,
    # the robot's stack owns the bus-wide `Coordinator` name; this one only watches
    "serve_coordinator_rpc": False,
    "robot_model": "unitree_go2",
}

go2_nav_viewer = autoconnect(nav_viewer()).global_config(n_workers=3, **VIEWER_GLOBAL_CONFIG)
