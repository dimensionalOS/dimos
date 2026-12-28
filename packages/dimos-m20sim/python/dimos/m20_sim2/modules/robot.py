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

"""The M20's body in sim2: the robot's own USD (dimos-robots' m20.usda), with the mounts its sensors ride on. m20.usda has a frame for each Airy and camera on its body link; the Yesense IMU's is added here, where the real blueprint puts it (``constants.IMU_XYZ_M``, unturned: the twin's samples are in the body's axes, as yesense_node turns the real one's). The legs start in the walking policy's standing pose (the vendor SDK's stand), the body at its standing height, which is where the world holds it until the policy first commands it."""

from __future__ import annotations

from collections.abc import Mapping
from functools import cache, cached_property
from importlib.resources import files
import math
from pathlib import Path
import threading
from typing import Any

from pydantic import Field, model_validator

from dimos.core.core import rpc
from dimos.hardware.hardware_module import HardwareModuleConfig, Mounts
from dimos.hardware.sensors.camera.spec import OPTICAL_ROTATION
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.camera import M20CameraRelayConfig
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.simulation.m20_sim.world import STAND_HEIGHT as M20_STAND_HEIGHT
from dimos.utils.data import get_data
from dimos.utils.usd_utils.lfs import pull_usd_assets
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

# The real M20's USD, which its controller serves.
M20_USD = Path(str(files("dimos.robot.deeprobotics.m20") / "assets" / "m20.usda"))
# The material its textured look adds (visuals.usda in the archive).
M20_LOOK = "M20Look"
# Its top prim and body link (the controller's base_link).
M20_TOP = "M20"
M20_BODY = f"{M20_TOP}/{constants.BASE_FRAME}"

# The devices' frames on the body link: m20.usda's, and the Yesense's, added below.
MOUNT_NAMES = ("front_lidar", "rear_lidar", "front_camera", "rear_camera", "imu")
# Each camera's optical frame (z forward, x right, y down) on its camera frame (x forward, z up), added below, named as the real camera driver's config names it.
CAMERA_OPTICAL = {
    camera: M20CameraRelayConfig.model_fields[f"{camera}_optical_frame_id"].default
    for camera in ("front_camera", "rear_camera")
}

M20_MOUNTS = Mounts(
    **{name: f"{M20_BODY}/{name}" for name in MOUNT_NAMES},
    **{optical: f"{M20_BODY}/{camera}/{optical}" for camera, optical in CAMERA_OPTICAL.items()},
)


# pxr crashed (a NULL layer) when two of a worker's threads built the USD at once: built once, under a lock.
_BUILDING = threading.Lock()


def m20_sim_usd(visuals: str | None, settle_m: float) -> UsdModel:
    """m20.usda with the IMU's mount added on its body link, the body ``settle_m`` above its standing height and its leg drives aimed at the standing pose; ``visuals`` (a dataset reference) adds its textured look."""
    with _BUILDING:
        return _m20_sim_usd(visuals, settle_m)


def _textured_look(visuals: str) -> Path:
    try:
        return get_data(visuals)
    except FileNotFoundError as error:
        raise FileNotFoundError(
            f"The M20's textured look ({visuals}), which its camera renderer draws, is not available: {error}"
            " Turn the cameras off (RobotCameras=off) to run without it."
        ) from error


@cache
def _m20_sim_usd(visuals: str | None, settle_m: float) -> UsdModel:
    pxr = load_pxr()
    text = M20_USD.read_text()
    if visuals is not None:
        # The M20 of the AIC loop scene (UV'd meshes and one Plastic017B material): its opinions win over m20.usda's untextured meshes, and its relative files resolve from the archive.
        root = _textured_look(visuals)
        layer = layer_from(pxr, (root / "visuals.usda").read_text(), "the M20's look", root)
        pxr.UsdUtils.StitchLayers(layer, layer_from(pxr, text, "the M20", root))
    else:
        # Its meshes are Git LFS files: fetched before a stage opens them.
        root = M20_USD.parent
        pull_usd_assets([text], root=root)
        layer = layer_from(pxr, text, "the M20", root)
    stage = pxr.Usd.Stage.Open(layer)
    imu = pxr.UsdGeom.Xform.Define(stage, f"/{M20_BODY}/imu")
    imu.AddTranslateOp(pxr.UsdGeom.XformOp.PrecisionDouble).Set(pxr.Gf.Vec3d(*constants.IMU_XYZ_M))
    for camera, optical in CAMERA_OPTICAL.items():
        frame = pxr.UsdGeom.Xform.Define(stage, f"/{M20_BODY}/{camera}/{optical}")
        # The camera-to-optical rotation every dimos camera uses (x right, y down, z forward).
        q = OPTICAL_ROTATION
        frame.AddOrientOp().Set(pxr.Gf.Quatf(q.w, q.x, q.y, q.z))
    # The body link starts at its standing height (the vendor MJCF's home keyframe) plus settle_m over the robot's origin (m20.usda authors it 1 m up, from the vendor MJCF's free body), so a robot set on a floor stands on it rather than dropping 0.4 m.
    body = stage.GetPrimAtPath(f"/{M20_BODY}")
    body.GetAttribute("xformOp:transform").Set(
        pxr.Gf.Matrix4d().SetTranslate(pxr.Gf.Vec3d(0.0, 0.0, M20_STAND_HEIGHT + settle_m))
    )
    # Its visual meshes carry MjcMeshCollisionAPI, which makes MuJoCo collide them: the wheels' tilted mesh hulls touched the ground beside their cylinders and turned the M20 12 deg/s standing still.
    for prim in stage.Traverse():
        if prim.IsA(pxr.UsdGeom.Mesh):
            pxr.UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
    joints = {prim.GetName(): prim for prim in stage.Traverse() if prim.IsA(pxr.UsdPhysics.Joint)}
    for joint, radians in constants.STAND_JOINT_POSITIONS.items():
        drive = pxr.UsdPhysics.DriveAPI(joints[joint], "angular")
        drive.GetTargetPositionAttr().Set(math.degrees(radians))
    return UsdModel.from_layer(str(layer.ExportToString()), root / M20_USD.name).with_hashes()


class M20BodyConfig(SimHardwareConfig):
    # Its textured look, for a camera renderer to draw; off, physics needs no download.
    textured: bool = False
    # The look's dataset (meshes with UVs, the material and its textures); not published to the data bucket yet, so point it at a new reference or a local copy (a path under data/) to draw it.
    visuals: str = "356cec356e7a16925d02ab2a2b1fb515/m20_visuals"
    # How far above its standing height the body starts, so it settles onto the floor instead of starting inside it.
    settle_m: float = Field(default=0.02, ge=0.0)
    usd: UsdModel = Field(
        default_factory=lambda: m20_sim_usd(None, M20BodyConfig.model_fields["settle_m"].default)
    )

    @model_validator(mode="before")
    @classmethod
    def _usd_from_settings(cls, data: Any) -> Any:
        # usd is a field of the base config, filled before the fields below it, so a usd built from them is set here.
        if (
            isinstance(data, dict)
            and "usd" not in data
            and ({"textured", "visuals", "settle_m"} & data.keys())
        ):
            defaults = cls.model_fields
            textured = data.get("textured", defaults["textured"].default)
            visuals = data.get("visuals", defaults["visuals"].default)
            settle_m = data.get("settle_m", defaults["settle_m"].default)
            return {**data, "usd": m20_sim_usd(visuals if textured else None, settle_m)}
        return data

    # On tf (under the robot's namespace) the body link is base_link, as the controller calls it on the robot.
    tf_frames_local: dict[str, str] = {constants.BASE_FRAME: M20_BODY}


class M20Body(SimHardwareModule):
    """The M20's body on a scene's spawn point: a free body the world moves, held standing until its policy first commands it. It publishes what the real controller does: its links on its body link, at their joint angles. Where the body is (map -> base_link) is SLAM's to publish, as on the robot, so its top prim -> body link edge (the world's true pose of it) is left off tf."""

    config: M20BodyConfig
    mounts = M20_MOUNTS

    @classmethod
    def _body_edge(cls, frames: Mapping[str, str]) -> tuple[str, str]:
        return frames[M20_TOP], frames[constants.BASE_FRAME]

    @classmethod
    def hardware_edge_ids(
        cls, config: HardwareModuleConfig, frames: Mapping[str, str], namespace: str
    ) -> set[tuple[str, str]]:
        return super().hardware_edge_ids(config, frames, namespace) - {cls._body_edge(frames)}

    @cached_property
    def tf_dropped_edge_ids(self) -> frozenset[tuple[str, str]]:
        return super().tf_dropped_edge_ids | {self._body_edge(self.tf_frames)}

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        return SimulatedRobot(self.namespace, self.config.usd, held_until_commanded=True)
