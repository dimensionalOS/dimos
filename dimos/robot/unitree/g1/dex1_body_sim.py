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

"""G1 body variant with vendor wrist inertias and mounts for Dex1 hardware."""

import json
from pathlib import Path
from typing import Self

import numpy as np
from pydantic import Field, model_validator
from scipy.spatial.transform import Rotation

from dimos.hardware.hardware_module import Mounts
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.body_sim import G1_TORSO, G1BodySim, G1BodySimConfig
from dimos.robot.unitree.sim_assets import g1_usd
from dimos.sim2.camera import SimCameraConfig
from dimos.simulation.scene_assets.fiducial import PrintedTag
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

# Keep the original colliding housing and its mass distribution in the G1 model.
_WRIST_CAMERA_HOUSING_M = (0.035, 0.0, 0.045)


def wrist_camera_config() -> SimCameraConfig:
    """Approximate both optical centers from Unitree G1 Advanced service CAD.

    The lens ring is 90 mm forward, 61.982 mm above each wrist_yaw link and
    tilted 35 degrees down. The aperture center approximates the entrance
    pupil. Image roll and intrinsics remain nominal pending calibration.
    """
    camera = SimCameraConfig(mass_kg=0.02, size_m=(0.025, 0.025, 0.02))
    pxr = load_pxr()
    layer = layer_from(pxr, camera.usd.usd, "G1 wrist camera", None)
    stage = pxr.Usd.Stage.Open(layer)
    optical = pxr.UsdGeom.Xform.Get(stage, "/" + camera.tf_frames_local["camera_optical"])
    # The standard optical convention is +Z forward, +X right, +Y down.
    convention = optical.GetOrderedXformOps()
    offset = optical.AddTranslateOp()
    offset.Set(pxr.Gf.Vec3d(0.090, 0, 0.061982) - pxr.Gf.Vec3d(*_WRIST_CAMERA_HOUSING_M))
    pitch = optical.AddRotateYOp()
    pitch.Set(35.0)
    optical.SetXformOpOrder([offset, pitch, *convention])
    camera.usd = UsdModel.from_layer(layer.ExportToString())
    return camera


def wrist_path(side: str) -> str:
    return G1_TORSO + "".join(
        f"/{side}_{joint}_link"
        for joint in (
            "shoulder_pitch",
            "shoulder_roll",
            "shoulder_yaw",
            "elbow",
            "wrist_roll",
            "wrist_pitch",
            "wrist_yaw",
        )
    )


def g1_dex1_usd() -> UsdModel:
    """Derive the tool variant without changing Jeff's shared body asset."""
    model = g1_usd()
    pxr = load_pxr()
    layer = layer_from(pxr, model.usd, "G1 Dex1 variant", model.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    data = json.loads(Path(__file__).with_name("assets").joinpath("dex1_wrists.json").read_text())
    for side in ("left", "right"):
        path = f"/{wrist_path(side)}"
        wrist = stage.GetPrimAtPath(path)
        if not wrist:
            raise ValueError(f"G1 USD has no wrist at {path}")
        for child in wrist.GetChildren():
            if "rubber_hand" in child.GetName():
                child.SetActive(False)
        inertial = data["wrists"][side]
        entries = {k: float(v) for k, v in inertial["inertia"].items()}
        tensor = np.array(
            [
                [entries["ixx"], entries["ixy"], entries["ixz"]],
                [entries["ixy"], entries["iyy"], entries["iyz"]],
                [entries["ixz"], entries["iyz"], entries["izz"]],
            ]
        )
        diagonal, axes = np.linalg.eigh(tensor)
        if np.linalg.det(axes) < 0:
            axes[:, 0] *= -1
        x, y, z, w = Rotation.from_matrix(axes).as_quat()
        mass = pxr.UsdPhysics.MassAPI(wrist)
        mass.GetMassAttr().Set(float(inertial["mass"]["value"]))
        mass.GetCenterOfMassAttr().Set(pxr.Gf.Vec3f(*map(float, inertial["origin"]["xyz"].split())))
        mass.GetDiagonalInertiaAttr().Set(pxr.Gf.Vec3f(*map(float, diagonal)))
        mass.GetPrincipalAxesAttr().Set(
            pxr.Gf.Quatf(float(w), pxr.Gf.Vec3f(float(x), float(y), float(z)))
        )
        mount = pxr.UsdGeom.Xform.Define(stage, f"{path}/dex1_mount")
        mount.AddTranslateOp().Set((0.0415, 0, 0))
        camera = pxr.UsdGeom.Xform.Define(stage, f"{path}/wrist_camera_mount")
        camera.AddTranslateOp().Set(_WRIST_CAMERA_HOUSING_M)
    return UsdModel.from_layer(layer.ExportToString(), source_path=model.source_path)


class G1Dex1BodySimConfig(G1BodySimConfig):
    usd: UsdModel = Field(default_factory=g1_dex1_usd)
    torso_marker: PrintedTag | None = None

    @model_validator(mode="after")
    def mount_marker(self) -> Self:
        if self.torso_marker is None:
            return self
        pxr = load_pxr()
        layer = layer_from(pxr, self.usd.usd, "G1 tracking marker", self.usd.asset_root)
        stage = pxr.Usd.Stage.Open(layer)
        parent = stage.GetPrimAtPath("/" + G1_TORSO)
        if not parent:
            raise ValueError("Missing G1 torso for the tracking marker")
        if not parent.GetChild(f"aruco_{self.torso_marker.marker_id}"):
            self.torso_marker.attach(parent)
            self.usd = UsdModel.from_layer(layer.ExportToString(), self.usd.source_path)
        return self


class G1Dex1BodySim(G1BodySim):
    config: G1Dex1BodySimConfig
    mounts = Mounts(
        *G1BodySim.mounts,
        left_hand=f"{wrist_path('left')}/dex1_mount",
        right_hand=f"{wrist_path('right')}/dex1_mount",
        left_wrist_camera=f"{wrist_path('left')}/wrist_camera_mount",
        right_wrist_camera=f"{wrist_path('right')}/wrist_camera_mount",
    )
