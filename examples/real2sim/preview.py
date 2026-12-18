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

"""Extract the authored preview camera intrinsics and mount pose from a packaged USDZ."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from dimos.simulation.scenes.filament_camera import PinholeCamera
from dimos.simulation.scenes.usd_scene import scene_usd
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


def review_camera(
    path: Path,
) -> tuple[PinholeCamera, tuple[float, float, float], tuple[tuple[float, float, float], ...]]:
    """Read /world/preview intrinsics and /world/review pose from a USD or USDZ stage."""
    pxr = load_pxr()
    model = scene_usd(path.resolve())
    stage = pxr.Usd.Stage.Open(layer_from(pxr, model.usd, "preview camera", model.asset_root))
    settings = stage.GetPrimAtPath("/world/preview")
    width, height = settings.GetAttribute("resolution").Get()
    (target,) = settings.GetRelationship("camera").GetTargets()
    camera = pxr.UsdGeom.Camera.Get(stage, target)
    focal = camera.GetFocalLengthAttr().Get()
    fx = focal * width / camera.GetHorizontalApertureAttr().Get()
    fy = focal * height / camera.GetVerticalApertureAttr().Get()
    pinhole = PinholeCamera(
        width=int(width),
        height=int(height),
        fx=float(fx),
        fy=float(fy),
        cx=float(width / 2 + camera.GetHorizontalApertureOffsetAttr().Get() * fx / focal),
        cy=float(height / 2 - camera.GetVerticalApertureOffsetAttr().Get() * fy / focal),
    )
    mount = stage.GetPrimAtPath("/world/review")
    world_matrix = np.array(
        pxr.UsdGeom.Xformable(mount).ComputeLocalToWorldTransform(pxr.Usd.TimeCode.Default()),
        dtype=float,
    ).T
    center = (float(world_matrix[0, 3]), float(world_matrix[1, 3]), float(world_matrix[2, 3]))
    camera_from_world = tuple(
        (float(row[0]), float(row[1]), float(row[2])) for row in world_matrix[:3, :3].T
    )
    return pinhole, center, camera_from_world
