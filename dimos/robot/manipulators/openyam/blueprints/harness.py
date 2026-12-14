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

"""One OpenYAM arm driven by the TypeScript agent harness (``dimos agent``), with its cameras.

``openyam-harness`` is the arm's control (the learned tracker on the real arm; a mock arm that
reports each command back with ``--simulation``), ManipulationModule, the head camera (a
RealSense D435i's or D455's colour stream, read as a plain V4L2 camera) and the wrist camera,
``OpenYamRobotUseModule`` (the robot API), McpServer, HarnessRuntime and CellsModule, whose
sandboxes get the robot-use ``robot``, and ``OpenYamLiveView``, a page at
``http://127.0.0.1:7790/`` that shows the agent, cameras, arm and robot API as they run
(``openyam-live-view`` runs it alone, beside a harness started without it). A gateway
conversation with the ``robot-use`` profile drives it through the ``python`` tool;
``experimental/openyam_cell/agent.py`` starts one::

    dimos run openyam-harness --can-port can0          # the real arm
    dimos --simulation run openyam-harness             # a mock arm, the real cameras

Each camera is found by its USB name when the blueprint is loaded; one that is not plugged in
is left out. ManipulationModule publishes the camera mounts with the arm's tf. The head
camera's mount is read from ``head_camera.json`` in the arms' state directory (written by the
camera calibration) and is a rough estimate until then; the wrist camera's lens and mount from
``wrist_camera.json``. The connection applies the arm's joint correction from
``joint_correction.json`` there when it exists (``--openyamconnection.joint-correction off``
turns it off).

Where the height of an object only one camera sees comes from is the robot API's
``height_policy`` (``RobotUseConfig``): ``depth`` (the default) takes it from the depth of
the camera that sees it, ``agent`` makes the agent give it (``locate(..., height=)``),
``none`` keeps the silhouette's guess. Under ``depth`` the harness runs ``DepthPro2``
(Apple's Depth Pro 2 H+, metric; its weights are for non-commercial research only), which
the robot API asks for the depth of each picture it measures from a camera with no depth of
its own: the wrist's always. The blueprint choice ``depth_type`` says where the head's depth
comes from:

- ``camera`` (the default): the RealSense's own, running the head as dimOS's
  ``RealSenseCamera`` (colour, depth aligned to it, and its own frames on tf). It is a native
  module built with Nix (``docs/usage/native_modules.md``) and hangs its frames off
  ``cam_head/camera_link``. The board measures the colour optical frame;
  ``head_camera.json``'s ``"link_to_optical"`` (the device's own extrinsic, recorded once by
  ``calibrate_cameras.py link``) places ``camera_link`` so that the optical frame lands
  there. Without either, the head is a plain colour camera and Depth Pro 2 gives its depth.
- ``model``: Depth Pro 2's, from the head's colour pictures. No Nix or extrinsic needed.

Depth Pro 2 takes about a second a picture and, on the head's 1280x720, about 5 GB of GPU
memory beside SAM 3; the robot API scales any depth to the table around each object.

On the command line::

    dimos run openyam-harness --can-port can0 --openyamrobotusemodule.height-policy agent
    dimos run openyam-harness --can-port can0 --choice depth_type=model
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import shutil
from typing import Any, Literal

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.agents.cells.cells_module import CellsModule
from dimos.agents.harness.runtime.harness_runtime import HarnessRuntime
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.robot_use.robot_use_module import HeightPolicy
from dimos.control.calibration.schema import ARMS_STATE_DIR
from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.realsense.camera import (
    RealSenseCamera,
    RealSenseCameraConfig,
)
from dimos.hardware.sensors.camera.webcam import WebcamConfig
from dimos.models.depth.depth_pro_2 import DepthPro2
from dimos.models.segmentation.sam3 import Sam3Segmentation
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.robot.manipulators.common.blueprints import planner
from dimos.robot.manipulators.openyam.blueprints.basic import _openyam, openyam_control
from dimos.robot.manipulators.openyam.joint_correction import JOINT_CORRECTION_FILENAME
from dimos.robot.manipulators.openyam.live_view import OpenYamLiveView
from dimos.robot.manipulators.openyam.robot_use import OpenYamRobotUseModule
from dimos.utils.logging_config import setup_logger
from dimos.utils.transform_utils import matrix_to_pose

logger = setup_logger()

ROBOT_USE_SETUP = "dimos.agents.robot_use.client:cell_setup"
#: The head camera's measured mount, ``{"xyz": [...], "quat_xyzw": [...]}``: the optical
#: frame in the world (the arm's base frame).
HEAD_CAMERA_FILE: Path = ARMS_STATE_DIR / "openyam" / "head_camera.json"
#: The wrist camera's calibration: its optical frame on the grasp point
#: (``{"xyz", "quat_xyzw"}``) and its lens (``K``, ``D``, ``distortion_model``, ``size``).
#: ``experimental/openyam_cell/calibrate_cameras.py`` writes both files.
WRIST_CAMERA_FILE: Path = ARMS_STATE_DIR / "openyam" / "wrist_camera.json"
#: The arm's joint zero errors (``joint_correction.py``), applied by the connection when
#: the file exists; ``--openyamconnection.joint-correction off`` runs without it. The
#: wrist camera's calibrated mount assumes it.
JOINT_CORRECTION_FILE: Path = ARMS_STATE_DIR / "openyam" / JOINT_CORRECTION_FILENAME
#: The SAM 3 checkpoint (a Hugging Face folder) that gives the agent ``locate`` and ``find``;
#: the harness runs without them when it is missing.
SAM3_CHECKPOINT: Path = ARMS_STATE_DIR.parent / "models" / "sam3"

#: The model's base frame is at joint 1, on top of the base housing; the housing's
#: bottom, which stands on the table, is this far below it (``base_0.obj``).
BASE_HEIGHT_M = 0.076
#: The arm in a world whose origin is on the table under joint 1, so z is height above
#: the table.
_openyam_on_table = _openyam.model_copy(
    update={"base_pose": PoseStamped(position=[0.0, 0.0, BASE_HEIGHT_M])}
)

HEAD_FRAME = "cam_head/camera_optical"
WRIST_FRAME = "cam_wrist/camera_optical"

#: The head camera's colour stream size.
HEAD_WIDTH, HEAD_HEIGHT = 1280, 720
#: Each RealSense's factory colour intrinsics at 1280x720 (fx, fy, cx, cy), by the model
#: number in its USB product name; the lens distortion (small) is left out.
HEAD_INTRINSICS = {
    "435": (909.71, 909.66, 654.33, 375.74),
    "455": (642.49, 641.49, 642.15, 363.14),
}
#: The wrist camera at 640x480; a nominal pinhole until it is calibrated.
WRIST_WIDTH, WRIST_HEIGHT = 640, 480
WRIST_INFO = CameraInfo.from_intrinsics(
    300.0, 300.0, 320.0, 240.0, WRIST_WIDTH, WRIST_HEIGHT, frame_id=WRIST_FRAME
)


def _mount(parent: str, child: str, mount: dict[str, Any]) -> Transform:
    return _edge(parent, child, _matrix(mount))


def _wrist_calibration() -> dict[str, Any] | None:
    if not WRIST_CAMERA_FILE.is_file():
        return None
    calibration: dict[str, Any] = json.loads(WRIST_CAMERA_FILE.read_text())
    return calibration


def wrist_camera_info() -> CameraInfo:
    """The wrist camera's lens: calibrated, or a nominal pinhole."""
    calibration = _wrist_calibration()
    if calibration is None:
        logger.warning("Wrist camera lens not calibrated; using a nominal pinhole")
        return WRIST_INFO
    width, height = calibration["size"]
    return CameraInfo(
        height=int(height),
        width=int(width),
        distortion_model=str(calibration["distortion_model"]),
        D=[float(v) for v in calibration["D"]],
        K=[float(v) for v in np.asarray(calibration["K"], dtype=float).reshape(-1)],
        frame_id=WRIST_FRAME,
    )


def find_v4l2_camera(name: str, *, interface: str | None = None) -> tuple[str, str] | None:
    """The first capture node whose name contains ``name``: its ``/dev/videoN`` and the
    USB device's product name.

    ``interface`` (e.g. ``".3"``) picks a USB interface, for a device with several (a
    RealSense's colour stream is interface 3). None when nothing matches or off Linux.
    """
    root = Path("/sys/class/video4linux")
    if not root.is_dir():
        return None
    for node in sorted(root.iterdir(), key=lambda p: int(p.name.removeprefix("video") or 0)):
        try:
            if name not in (node / "name").read_text():
                continue
            if (node / "index").read_text().strip() != "0":
                continue
            device = os.path.realpath(node / "device")
            if interface is not None and not device.endswith(interface):
                continue
            product = (Path(device).parent / "product").read_text().strip()
        except OSError:
            continue
        return f"/dev/{node.name}", product
    return None


def head_camera_info(product: str) -> CameraInfo:
    """The head camera's calibration, from its RealSense model in ``product``."""
    for model, (fx, fy, cx, cy) in HEAD_INTRINSICS.items():
        if model in product:
            return CameraInfo.from_intrinsics(
                fx, fy, cx, cy, HEAD_WIDTH, HEAD_HEIGHT, frame_id=HEAD_FRAME
            )
    raise ValueError(f"No intrinsics for head camera {product!r}; add them to HEAD_INTRINSICS")


def _look(origin: list[float], forward: list[float], up: list[float]) -> np.ndarray:
    """An optical frame (z forward, x right, y down) at ``origin`` looking along ``forward``."""
    z = np.array(forward, dtype=float)
    z /= np.linalg.norm(z)
    x = np.cross(z, np.array(up, dtype=float))
    x /= np.linalg.norm(x)
    matrix = np.eye(4)
    matrix[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    matrix[:3, 3] = origin
    return matrix


def _edge(parent: str, child: str, matrix: np.ndarray) -> Transform:
    pose = matrix_to_pose(matrix)
    return Transform(
        translation=pose.position, rotation=pose.orientation, frame_id=parent, child_frame_id=child
    )


def head_camera_mount() -> Transform:
    """The head camera's optical frame in the world: measured, or a rough estimate.

    The estimate: 1.0 m above the table and 0.25 m behind the base's centre, looking forward and
    49 degrees down, which puts the base near the bottom of a D455's picture.
    """
    if HEAD_CAMERA_FILE.is_file():
        return _mount("world", HEAD_FRAME, json.loads(HEAD_CAMERA_FILE.read_text()))
    logger.warning("Head camera not calibrated; using a rough estimate of its pose")
    down = math.radians(49.0)
    return _edge(
        "world",
        HEAD_FRAME,
        _look([-0.25, 0.0, 1.0], [math.cos(down), 0.0, -math.sin(down)], [0.0, 0.0, 1.0]),
    )


def wrist_camera_mount() -> Transform:
    """The wrist camera's optical frame on the grasp point: calibrated, or a rough estimate
    (12 cm behind it and 5 cm above, looking along the gripper and 15 degrees toward the
    fingers)."""
    calibration = _wrist_calibration()
    if calibration is not None:
        return _mount("gripper_tip", WRIST_FRAME, calibration)
    tilt = math.radians(15.0)
    return _edge(
        "gripper_tip",
        WRIST_FRAME,
        _look([-0.12, 0.0, 0.05], [math.cos(tilt), 0.0, -math.sin(tilt)], [0.0, 0.0, 1.0]),
    )


def _camera(instance: str, device: str, width: int, height: int, info: CameraInfo) -> Any:
    return WebcamModule.blueprint(
        instance_name=instance,
        hardware=WebcamConfig(
            camera_index=device,
            width=width,
            height=height,
            fps=15.0,
            camera_info=info,
            frame_id_prefix=instance,
        ),
        transform=None,
    )


#: ``RealSenseCamera``'s frames for the head (``frame_id_prefix`` ``cam_head``): the camera
#: link its imagers hang off, and the colour optical frame its pictures are in.
HEAD_LINK = "cam_head/camera_link"
HEAD_COLOR_OPTICAL = "cam_head/camera_color_optical_frame"


def _matrix(mount: dict[str, Any]) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(mount["quat_xyzw"]).as_matrix()
    matrix[:3, 3] = mount["xyz"]
    return matrix


def head_link_mount() -> Transform | None:
    """The head RealSense's ``camera_link`` in the world: the measured colour optical frame
    less the device's ``link_to_optical`` extrinsic (``head_camera.json``). None before the
    head is calibrated or ``calibrate_cameras.py link`` recorded the extrinsic."""
    if not HEAD_CAMERA_FILE.is_file():
        return None
    calibration = json.loads(HEAD_CAMERA_FILE.read_text())
    if "link_to_optical" not in calibration:
        return None
    world_link = _matrix(calibration) @ np.linalg.inv(_matrix(calibration["link_to_optical"]))
    return _edge("world", HEAD_LINK, world_link)


def native_ready(config: RealSenseCameraConfig) -> bool:
    """Whether a native module can start here: its binary is built (or shipped), or Nix is
    there to build it."""
    try:
        _, executable = config.resolve_paths()
    except FileNotFoundError:
        return False
    built = Path(executable).is_file()
    return built or (config.build_command is not None and shutil.which("nix") is not None)


def head_depth_camera() -> Any:
    """The head RealSense as ``RealSenseCamera``: colour, aligned depth and its frames."""
    return RealSenseCamera.blueprint(
        instance_name="cam_head",
        frame_id_prefix="cam_head",
        frame_id="camera_link",
        width=HEAD_WIDTH,
        height=HEAD_HEIGHT,
        fps=15,
        align_depth_to_color=True,
        enable_pointcloud=False,
        enable_imu=False,
    )


#: Where the head camera's depth comes from: the RealSense, or a depth model on its colour.
DepthType = Literal["camera", "model"]


def _head_remaps(stream: str, topic: str) -> list[tuple[Any, str, Any]]:
    return [("cam_head", stream, f"cam_head_{topic}")]


def _head(
    device: str,
    info: CameraInfo,
    height_policy: HeightPolicy,
    head_device: str | None,
) -> tuple[dict[DepthType, Any], list[Transform]]:
    """The head camera for each ``depth_type`` (with the RealSense's own depth, or colour
    only for a depth model), and its mounts.

    Both mounts go on tf (the V4L2 head's optical frame, and ``RealSenseCamera``'s
    ``camera_link`` when it can run) whichever is chosen."""
    remaps = _head_remaps("color_image", "image") + _head_remaps("camera_info", "camera_info")
    colour = _camera("cam_head", device, HEAD_WIDTH, HEAD_HEIGHT, info).remappings(
        remaps + _head_remaps("tf", "tf")
    )
    mounts = [head_camera_mount()]
    if height_policy != "depth":
        return {"camera": colour, "model": colour}, mounts
    no_depth = _head_depth_unavailable(height_policy, head_device)
    link = head_link_mount() if no_depth is None else None
    if link is not None:
        camera = head_depth_camera().remappings(remaps + _head_remaps("depth_image", "depth"))
        mounts.append(link)
    else:
        logger.warning(
            "The head cannot stream the RealSense's depth; Depth Pro 2 estimates it instead",
            reason=no_depth,
        )
        camera = colour
    return {"camera": camera, "model": colour}, mounts


def _head_depth_unavailable(height_policy: str, head_device: str | None) -> str | None:
    """Why the head cannot stream the RealSense's own depth, or None when it can."""
    if height_policy != "depth":
        return f"the height policy is {height_policy!r}"
    if head_device is not None:
        return "the head is given as a V4L2 device"
    if not native_ready(RealSenseCameraConfig()):
        return "RealSenseCamera is not built and there is no Nix to build it"
    if head_link_mount() is None:
        return (
            f"{HEAD_CAMERA_FILE} has no link_to_optical (stop the harness and run "
            "experimental/openyam_cell/calibrate_cameras.py link)"
        )
    return None


def openyam_harness_stack(
    head_device: str | None = None,
    wrist_device: str | None = None,
    live_view: bool = True,
    height_policy: HeightPolicy = "depth",
    depth_type: DepthType = "camera",
) -> MetaBlueprint:
    """The arm, planner, cameras, robot API, McpServer, harness runtime and live view.

    Args:
        head_device: The head camera's ``/dev/videoN``; None finds the RealSense's colour
            node. Its intrinsics come from the RealSense found either way. Given, the head is
            read as a plain colour camera.
        wrist_device: The wrist camera's; None finds the "USB CAMERA 4K".
        live_view: Serve the live view page (``OpenYamLiveView``).
        height_policy: Where a single camera's object height comes from (``depth``,
            ``agent`` or ``none``); ``depth`` streams the head's depth.
        depth_type: The default of the ``depth_type`` choice: the head's depth from its
            RealSense (``camera``) or from Depth Pro 2 (``model``).
    """
    head = find_v4l2_camera("RealSense", interface=".3")
    wrist = find_v4l2_camera("USB  CAMERA  4K")
    cameras: list[Any] = []
    remaps: list[tuple[Any, str, Any]] = []
    on_table = np.eye(4)
    on_table[2, 3] = BASE_HEIGHT_M
    mounts = [_edge("world", "base", on_table)]
    present: list[str] = []
    head_path = head_device or (head[0] if head else None)
    head_options: dict[DepthType, Any] = {}
    if head_path is not None and head is not None:
        head_options, head_mounts = _head(
            head_path, head_camera_info(head[1]), height_policy, head_device
        )
        mounts += head_mounts
        present.append("cam_head")
    else:
        logger.warning("Camera not found; leaving it out", camera="cam_head")
    found = [
        (
            "cam_wrist",
            wrist_device or (wrist[0] if wrist else None),
            WRIST_WIDTH,
            WRIST_HEIGHT,
            wrist_camera_info(),
            wrist_camera_mount,
        ),
    ]
    for instance, device, width, height, info, mount in found:
        if device is None or info is None:
            logger.warning("Camera not found; leaving it out", camera=instance)
            continue
        remaps += [
            (instance, "color_image", f"{instance}_image"),
            (instance, "camera_info", f"{instance}_camera_info"),
            (instance, "tf", f"{instance}_tf"),
        ]
        cameras.append(_camera(instance, device, width, height, info))
        mounts.append(mount())
        present.append(instance)
    if head_options:
        options: dict[str, Blueprint | MetaBlueprint] = dict(head_options.items())
        cameras.append(ChoiceAtom("depth_type", options, depth_type))
    # The depth model the robot API asks for each measured picture of a camera without depth
    # of its own: the wrist's, and the head's unless it streams the RealSense's.
    depth_model = [DepthPro2.blueprint()] if present and height_policy == "depth" else []
    if JOINT_CORRECTION_FILE.is_file():
        joint_correction = str(JOINT_CORRECTION_FILE)
    else:
        joint_correction = "off"
        logger.warning("No joint correction; the arm runs on its raw encoder angles")
    segmentation: list[Any] = []
    if (SAM3_CHECKPOINT / "config.json").is_file():
        segmentation.append(Sam3Segmentation.blueprint(model_path=str(SAM3_CHECKPOINT)))
    else:
        logger.warning("No SAM 3 checkpoint; locate and find are off", path=str(SAM3_CHECKPOINT))
    return autoconnect(
        planner(
            model=_openyam_on_table,
            gripper_tasks={"manipulator": "arm_gripper"},
            static_transforms=mounts,
        ),
        openyam_control(joint_correction=joint_correction),
        *cameras,
        *depth_model,
        *segmentation,
        OpenYamRobotUseModule.blueprint(
            cameras=present,
            # The head RealSense's stream, when depth_type=camera can run it.
            depth_cameras=["cam_head"] if "cam_head" in present else [],
            height_policy=height_policy,
        ).remappings([(OpenYamRobotUseModule, "joint_state", "coordinator_joint_state")]),
        McpServer.blueprint(),
        HarnessRuntime.blueprint(),
        CellsModule.blueprint(setup=ROBOT_USE_SETUP),
        *([openyam_live_view_blueprint(present)] if live_view else []),
    ).remappings(remaps)


def openyam_live_view_blueprint(cameras: list[str] | None = None) -> Any:
    """The live view (``http://127.0.0.1:7790/``): the agent, cameras, arm and robot API."""
    return OpenYamLiveView.blueprint(
        base_xyz=[0.0, 0.0, BASE_HEIGHT_M],
        **({} if cameras is None else {"cameras": cameras}),
    )


openyam_harness = autoconnect(openyam_harness_stack())
