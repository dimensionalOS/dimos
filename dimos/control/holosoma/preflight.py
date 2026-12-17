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


"""Check the installed G1 GlobalMocap native runtime without creating any devices."""

import argparse
import hashlib
from importlib.metadata import version
from pathlib import Path
import platform
from time import perf_counter
from xml.etree import ElementTree

import cv2
from holosoma_inference.tracking.reference import ReferenceMotion
import numpy as np
from pydantic import BaseModel

from dimos.control.holosoma.models import MODEL_DIR, model_path, setup_models
from dimos.control.holosoma.policy import (
    CONTROL_RATE,
    JOINT_NAMES,
    RootState,
    SparseReference,
    Tracker,
    finite,
)
from dimos.control.holosoma.stand import StandRamp
from dimos.hardware.end_effectors.unitree.dex1.model import DEX1_USD, FINGER_NAMES
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.perception.fiducial.rgbd import DepthFiducials
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.dex1_body_sim import g1_dex1_usd
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.manip_config import G1_MANIPULATION_MODEL


class Preflight(BaseModel):
    machine: str
    native_version: str
    opencv_version: str
    urdf_mesh_files: int
    sha256: str
    joints: tuple[str, ...]
    observation_dim: int
    modes: tuple[str, ...]
    rate_hz: float
    posture_steps: int
    samples: int
    first_ms: float
    p99_ms: float
    max_target_error_rad: float
    max_predicted_torque_nm: float


def check_robot_description() -> int:
    """Resolve both installed descriptions before any hardware workers start."""
    model = G1_MANIPULATION_MODEL.load()
    meshes = {
        Path(element.attrib["filename"])
        for element in ElementTree.fromstring(model.xml).iter("mesh")
    }
    if not meshes or any(
        not path.is_absolute() or not path.is_file() or path.stat().st_size == 0 for path in meshes
    ):
        raise ValueError("Missing G1 description meshes. Check the DimOS data cache")
    if {j.name for j in g1_dex1_usd().joints} != set(JOINT_NAMES):
        raise ValueError("G1 USD joint set disagrees with the tracker")
    if {j.name for j in DEX1_USD.joints} != {f"{name}_joint" for name in FINGER_NAMES}:
        raise ValueError("Dex1 USD joint set disagrees with the hand driver")
    return len(meshes)


def check_camera_runtime() -> None:
    """Run the actual detector before a hardware session.

    An ARM wheel can import successfully yet use unsupported instructions
    when it reaches the first RGB-D frame. This fixture needs no devices.
    """
    mount = Registration(
        frame_id="workspace",
        optical_frame="sensor",
        origin_m=(0, 0, 1),
        rotation_xyzw=(1, 0, 0, 0),
        depth_bias_m=0,
    )
    info = CameraIntrinsics(width=640, height=480, fx=600, fy=600, cx=319.5, cy=239.5).info(
        mount.optical_frame
    )
    rgb = np.full((480, 640, 3), 255, dtype=np.uint8)
    codes = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    rgb[216:264, 296:344, :] = cv2.aruco.generateImageMarker(codes, 8, 48)[:, :, None]
    depth = np.full((480, 640), 1000, dtype=np.uint16)
    detector = DepthFiducials(info, mount.transform(), 0.08)
    marks = detector.measure(
        Image.from_numpy(rgb, ImageFormat.RGB, info.frame_id, 1.0),
        Image.from_numpy(depth, ImageFormat.DEPTH16, info.frame_id, 1.0),
    )
    if set(marks) != {8} or np.linalg.norm(marks[8].position_m) > 0.002:
        raise ValueError("Check the installed OpenCV ArUco and depth projection support")


def preflight(directory: Path = MODEL_DIR) -> Preflight:
    """Check the real binary, checkpoint, FK and dense and sparse observation contracts.

    The stationary input is a deterministic fixture, with no physical feedback.
    Inference-only timings exclude setup and the separate on-device preview.
    """
    check_camera_runtime()
    setup_models(directory, variants=["global_mocap"], check=True)
    meshes = check_robot_description()
    path = model_path("global_mocap", directory)
    tracker = Tracker(path, "global_mocap")
    order = tuple(name.partition("/")[2] + "_joint" for name in G1_JOINT_NAMES)
    if order != JOINT_NAMES or tracker.contract.anchor_body != "pelvis":
        raise ValueError("G1 hardware order or pelvis anchor mismatch")
    if "five_point" not in tracker.native.sparse_modes:
        raise ValueError("Install the pinned Holosoma library with sparse keypoint support")
    index = [tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
    q = np.asarray(tracker.contract.default_joint_pos)[index]
    stand = StandRamp(q)
    root = RootState(np.array([0.0, 0.0, 0.79]), np.zeros(3))
    quat = np.array([1.0, 0.0, 0.0, 0.0])
    points = KeypointKinematics().world(q, root.position, quat)
    window = len(tracker.native.lookahead_offsets)
    sparse = SparseReference(
        "five_point",
        np.tile(points.positions, (window, 1, 1)),
        np.tile(points.orientations, (window, 1, 1)),
    )
    hold = ReferenceMotion(
        joint_pos=q[None],
        joint_vel=np.zeros((1, 29)),
        anchor_quat_w=quat[None],
        anchor_pos_w=root.position[None],
        fps=CONTROL_RATE,
    )
    elapsed = []
    error = torque = 0.0
    for target in (None, sparse):
        tracker.reset()
        for i in range(int(CONTROL_RATE)):
            start = perf_counter()
            tracker.set_reference(hold, 0, sparse=target)
            cmd = tracker.step(
                q,
                np.zeros(29),
                quat,
                np.zeros(3),
                elapsed_seconds=i / CONTROL_RATE,
                root=root,
                keypoints=points,
            )
            elapsed.append(1000 * (perf_counter() - start))
            finite(
                np.asarray(tracker.native.last_observation),
                (tracker.contract.observation_dim,),
                "native observation",
            )
            if np.any(cmd.kp <= 0) or np.any(cmd.kd <= 0):
                raise ValueError("Expected finite positive G1 PD gains")
            error = max(error, float(np.max(np.abs(cmd.q - q))))
            torque = max(
                torque, float(np.max(np.abs(cmd.kp * (cmd.q - q) + cmd.kd * cmd.dq + cmd.tau)))
            )
    with path.open("rb") as stream:
        checksum = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(block)
    return Preflight(
        machine=platform.machine(),
        native_version=version("holosoma-inference"),
        opencv_version=cv2.__version__,
        urdf_mesh_files=meshes,
        sha256=checksum.hexdigest(),
        joints=JOINT_NAMES,
        observation_dim=tracker.contract.observation_dim,
        modes=tuple(tracker.native.sparse_modes),
        rate_hz=CONTROL_RATE,
        posture_steps=stand.steps,
        samples=len(elapsed),
        first_ms=elapsed[0],
        p99_ms=float(np.percentile(elapsed[1:], 99)),
        max_target_error_rad=error,
        max_predicted_torque_nm=torque,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=MODEL_DIR)
    args = parser.parse_args()
    result = preflight(args.directory)
    print(result.model_dump_json(indent=2))
    if result.p99_ms >= 1000 / result.rate_hz:
        raise SystemExit("Native prediction exceeds the control period on this machine")


if __name__ == "__main__":
    main()
