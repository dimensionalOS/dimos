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

"""Launch the workbench on the ordinary Sim2 camera and physics workers."""

from __future__ import annotations

from pathlib import Path
import uuid

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.hardware.hardware_module import Mounts
from dimos.sim2.module import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.scene import SimScene, scene_usd, skeleton_scene
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.module import SimCameraModule
from dimos.sim2.sensors.camera.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.utils.usd_utils.pxr import load_pxr


class Workshop(SimScene):
    mounts = Mounts(main="world/spawn", review="world/review")


def lens(path: Path) -> CameraConfig:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(path))
    settings = stage.GetPrimAtPath("/world/preview")
    width, height = settings.GetAttribute("resolution").Get()
    (target,) = settings.GetRelationship("camera").GetTargets()
    camera = pxr.UsdGeom.Camera.Get(stage, target)
    focal = camera.GetFocalLengthAttr().Get()
    fx = focal * width / camera.GetHorizontalApertureAttr().Get()
    fy = focal * height / camera.GetVerticalApertureAttr().Get()
    return CameraConfig(
        "camera",
        width=width,
        height=height,
        fx=fx,
        fy=fy,
        cx=width / 2 + camera.GetHorizontalApertureOffsetAttr().Get() * fx / focal,
        cy=height / 2 - camera.GetVerticalApertureOffsetAttr().Get() * fy / focal,
    )


def preview(path: Path) -> MetaBlueprint:
    camera = SimCameraModule.attach(Workshop.mounts.review, sensor=lens(path)).remappings(
        [(SimCameraModule, "color_image", "color_image")]
    )
    return autoconnect(
        Workshop.blueprint(usd=skeleton_scene(scene_usd(path)), instance_name="scene"),
        SimModule.blueprint(backend=MujocoBackend),
        camera,
        CameraRenderModule.blueprint(
            renderer=MujocoRenderer, cameras=tuple(a.name for a in camera.active_blueprints)
        ),
    ).global_config(
        viewer="none",
        transport="zenoh",
        n_workers=4,
        zenoh_domain="preview-" + uuid.uuid4().hex,
    )
