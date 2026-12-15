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

"""The all-Rust R1 Pro: every device through a native module, no ROS, no HDAS, no ``R1ProConnection``.

- ``R1ProCanFd``: the CAN FD bus (IMUs, battery, joints, wheels, e-stop, diagnostics); its command inputs
  (``cmd_vel`` from the controller app or the viewer, torso, arms, grippers) run through the vendor's command path
  in Rust and reach the bus only with ``transmit`` on; ``wheel_odometry`` stays off tf (Point-LIO owns base_link).
- Mid-360 into Point-LIO, with ``base_link`` hung under Point-LIO's lidar frame (``lio.R1ProLio``).
- Head and wrist cameras: hardware H.264 (``--choice R1ProCameras=h264``, the default) or the NVJPG JPEG modules
  (``jpeg``).
- Wrist D405 depth: off by default. While a wrist's colour streams from its V4L2 node (both camera choices), librealsense
  cannot open that D405's depth (``VIDIOC_S_FMT`` EIO, shadow run 2026-11-26); ``--choice R1ProWristDepth=realsense``
  is for a run without the wrist colour modules.

``--choice R1ProBuild=prebuilt`` runs every native module from the executables ``build_prebuilt.js`` staged beside
this checkout (``<stage>/bin``; ``TEST_PLAN.md`` has the whole flow) instead of building any.

Usage:
    dimos run r1pro-rust
    dimos run r1pro-rust --r1procanfd.transmit false    # shadow: commands computed and logged, not sent
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.coordination.blueprints import (
    Blueprint,
    ChoiceAtom,
    MetaBlueprint,
    autoconnect,
)
from dimos.core.global_config import global_config
from dimos.core.stream import TransportSpec
from dimos.core.transport import ZenohTransport
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.hardware.sensors.camera.v4l2.module import V4L2Camera
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_LATEST_WINS, Topic as ZenohTopic, Zenoh
from dimos.robot.galaxea.r1pro.canfd.module import R1ProCanFd
from dimos.robot.galaxea.r1pro.config import (
    R1PRO_CHASSIS_LIDAR_HOST_IP,
    R1PRO_CHASSIS_LIDAR_IP,
    R1PRO_WRIST_COLOR_V4L2,
    R1PRO_WRIST_FOURCC,
    R1PRO_WRIST_FPS,
    R1PRO_WRIST_FRAMES,
    R1PRO_WRIST_SIZE,
)
from dimos.robot.galaxea.r1pro.head_cameras import (
    HEAD_LEFT_FRAME,
    HEAD_LEFT_V4L2,
    HEAD_RIGHT_FRAME,
    HEAD_RIGHT_V4L2,
    HeadCameraInfo,
    HeadLeftCamera,
    HeadRightCamera,
)
from dimos.robot.galaxea.r1pro.lio import R1ProLio, R1ProLioConfig
from dimos.robot.galaxea.r1pro.rust_stack.h264_camera.module import (
    R1ProH264Camera,
    R1ProHeadH264Camera,
)
from dimos.visualization.rerun.bridge import RerunBridgeModule
from dimos.visualization.rerun.websocket_server import RerunWebSocketServer

# build_prebuilt.js stages <stage>/bin next to <stage>/dimos, the checkout this file is in.
_STAGED_BIN = DIMOS_PROJECT_ROOT.parent / "bin"


def native(bin_dir: Path | None, executable: str, **config: Any) -> dict[str, Any]:
    """``config`` plus, given ``bin_dir``, the prebuilt ``executable`` there in place of a source build."""
    if bin_dir is None:
        return config
    return {
        **config,
        "executable": str(bin_dir / executable),
        "source_dir": None,
        "build_command": None,
    }


def _zenoh(topic: str, msg_type: type, *, latest_wins: bool = False) -> TransportSpec:
    return ZenohTransport.spec(
        ZenohTopic(f"dimos/{topic}", msg_type, qos=QOS_LATEST_WINS if latest_wins else None)
    )


def _visualization() -> Blueprint | MetaBlueprint:
    if global_config.viewer == "none":
        return Blueprint(blueprints=())
    # The viewer's keyboard teleop lands on the bus cmd_vel, like the controller app's.
    return autoconnect(
        # Small rolling buffer, as r1pro-coordinator: every viewer (re)connect replays it all before going live.
        RerunBridgeModule.blueprint(pubsubs=[Zenoh()], memory_limit="256MB"),
        RerunWebSocketServer.blueprint(),
    ).remappings([(RerunWebSocketServer, "tele_cmd_vel", "cmd_vel")])


def _lidar_odometry(bin_dir: Path | None) -> MetaBlueprint:
    lidar_frame = R1ProLioConfig.model_fields["lidar_frame"].default
    return autoconnect(
        mid360_for_pointlio(
            **native(
                bin_dir,
                "mid360_native",
                frame_id=lidar_frame,
                lidar_ip=R1PRO_CHASSIS_LIDAR_IP,
                host_ip=R1PRO_CHASSIS_LIDAR_HOST_IP,
            )
        ),
        PointLio.blueprint(
            **native(bin_dir, "pointlio_native", sensor_frame_id=lidar_frame)
        ).remappings([(PointLio, "odometry", "pointlio_odometry")]),
        R1ProLio.blueprint(),
    ).remappings(
        [
            (R1ProLio, "odometry", "pointlio_odometry"),
            (R1ProLio, "pose", "chassis_odom"),
        ]
    )


def _h264_cameras(bin_dir: Path | None) -> MetaBlueprint:
    heads = [
        R1ProHeadH264Camera.blueprint(
            **native(
                bin_dir,
                "r1pro_h264_camera",
                instance_name=f"head_{side}",
                device=device,
                frame_id=frame,
            )
        )
        for side, device, frame in (
            ("left", HEAD_LEFT_V4L2, HEAD_LEFT_FRAME),
            ("right", HEAD_RIGHT_V4L2, HEAD_RIGHT_FRAME),
        )
    ]
    wrists = [
        R1ProH264Camera.blueprint(
            **native(
                bin_dir,
                "r1pro_h264_camera",
                instance_name=f"wrist_{side}",
                device=device,
                frame_id=R1PRO_WRIST_FRAMES[side],
                width=R1PRO_WRIST_SIZE[0],
                height=R1PRO_WRIST_SIZE[1],
                fourcc=R1PRO_WRIST_FOURCC,
                fps=R1PRO_WRIST_FPS,
            )
        )
        for side, device in R1PRO_WRIST_COLOR_V4L2.items()
    ]
    return autoconnect(*heads, *wrists).remappings(
        [
            (f"{name}", "video", f"{name}_video")
            for name in ("head_left", "head_right", "wrist_left", "wrist_right")
        ]
    )


def _jpeg_cameras(bin_dir: Path | None) -> MetaBlueprint:
    wrists = [
        V4L2Camera.blueprint(
            **native(
                bin_dir,
                "v4l2_camera",
                instance_name=f"wrist_{side}",
                device=device,
                frame_id=R1PRO_WRIST_FRAMES[side],
                width=R1PRO_WRIST_SIZE[0],
                height=R1PRO_WRIST_SIZE[1],
                fps=float(R1PRO_WRIST_FPS),
                hardware=True,
            )
        )
        for side, device in R1PRO_WRIST_COLOR_V4L2.items()
    ]
    return autoconnect(
        HeadLeftCamera.blueprint(**native(bin_dir, "v4l2_camera")),
        HeadRightCamera.blueprint(**native(bin_dir, "v4l2_camera")),
        *wrists,
    ).remappings(
        [
            (HeadLeftCamera, "jpeg_out", "head_left_color"),
            (HeadRightCamera, "jpeg_out", "head_right_color"),
            ("wrist_left", "jpeg_out", "wrist_left_color"),
            ("wrist_right", "jpeg_out", "wrist_right_color"),
        ]
    )


# Every RealSense output but tf, which both wrists share.
_REALSENSE_OUTPUTS = (
    "color_image",
    "depth_image",
    "infrared_left",
    "infrared_right",
    "imu",
    "imu_info",
    "pointcloud",
    "camera_info",
    "depth_camera_info",
    "infrared_left_camera_info",
    "infrared_right_camera_info",
)


def _wrist_depth(bin_dir: Path | None) -> MetaBlueprint:
    """Depth only (colour comes off the V4L2 nodes); pass each D405's serial with --wrist-{left,right}-depth.serial-number."""
    return autoconnect(
        *(
            RealSenseCamera.blueprint(
                **native(
                    bin_dir,
                    "realsense_native",
                    instance_name=f"wrist_{side}_depth",
                    frame_id=R1PRO_WRIST_FRAMES[side],
                    width=R1PRO_WRIST_SIZE[0],
                    height=R1PRO_WRIST_SIZE[1],
                    fps=R1PRO_WRIST_FPS,
                    enable_color=False,
                    align_depth_to_color=False,
                )
            )
            for side in R1PRO_WRIST_COLOR_V4L2
        )
    ).remappings(
        [
            (f"wrist_{side}_depth", port, f"wrist_{side}_{port}")
            for side in R1PRO_WRIST_COLOR_V4L2
            for port in _REALSENSE_OUTPUTS
        ]
    )


_CAMERA_TOPICS: dict[tuple[str, type], TransportSpec] = {
    **{
        (f"{name}_video", CompressedVideo): _zenoh(
            f"{name}_video", CompressedVideo, latest_wins=True
        )
        for name in ("head_left", "head_right", "wrist_left", "wrist_right")
    },
    **{
        (f"{name}_color", CompressedImage): _zenoh(
            f"{name}_color", CompressedImage, latest_wins=True
        )
        for name in ("head_left", "head_right", "wrist_left", "wrist_right")
    },
}


def _devices(bin_dir: Path | None) -> MetaBlueprint:
    return autoconnect(
        R1ProCanFd.blueprint(**native(bin_dir, "r1pro_canfd")).remappings(
            [
                (R1ProCanFd, "chassis_imu", "imu_chassis"),
                (R1ProCanFd, "torso_imu", "imu_torso"),
            ]
        ),
        _lidar_odometry(bin_dir),
        ChoiceAtom(
            name="R1ProCameras",
            default="h264",
            choices={"h264": _h264_cameras(bin_dir), "jpeg": _jpeg_cameras(bin_dir)},
        ),
        ChoiceAtom(
            name="R1ProWristDepth",
            default="off",
            choices={"realsense": _wrist_depth(bin_dir), "off": Blueprint(blueprints=())},
        ),
    )


r1pro_rust = (
    autoconnect(
        _visualization(),
        ChoiceAtom(
            name="R1ProBuild",
            default="source",
            choices={"source": _devices(None), "prebuilt": _devices(_STAGED_BIN)},
        ),
        HeadCameraInfo.blueprint(),
    )
    .remappings(
        [
            (HeadCameraInfo, "left_info", "head_left_info"),
            (HeadCameraInfo, "right_info", "head_right_info"),
        ]
    )
    .transports(
        {
            # The topics r1pro-coordinator used, so existing viewers and consumers find them.
            ("imu_chassis", Imu): _zenoh("r1pro/imu", Imu),
            ("imu_torso", Imu): _zenoh("imu_torso", Imu),
            # What the controller app's drive panel publishes (and finds as this blueprint's cmd_vel input).
            ("cmd_vel", Twist): _zenoh("cmd_vel", Twist),
            **_CAMERA_TOPICS,
        }
    )
    # Python worker processes for the few Python modules here (as r1pro-coordinator); raise it if one starves another.
    .global_config(transport="zenoh", n_workers=4)
)
