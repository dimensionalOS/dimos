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


"""Visual-only ArUco squares for simulated calibration targets and tracked links."""

from typing import TYPE_CHECKING

import numpy as np
from pydantic import Field

from dimos.perception.fiducial.rgbd import TagMount
from dimos.utils.usd_utils.pxr import Prim, load_pxr

if TYPE_CHECKING:
    import cv2
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")


class PrintedTag(TagMount):
    """4x4_50 tag. Size is measured across the black border, excluding the white margin."""

    size_m: float = Field(gt=0, le=1)

    def attach(self, parent: Prim) -> None:
        """Author ordinary USD visuals. Occlusion and projection belong to the camera."""
        pxr = load_pxr()
        stage = parent.GetStage()
        path = parent.GetPath().AppendChild(f"aruco_{self.marker_id}")
        if stage.GetPrimAtPath(path):
            raise ValueError(f"Marker {path} is already present")
        if self.marker_id >= 50:
            raise ValueError("Choose a marker from DICT_4X4_50")
        mount = pxr.UsdGeom.Xform.Define(stage, path)
        mount.AddTranslateOp().Set(pxr.Gf.Vec3d(*self.offset_m))
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        cells = cv2.aruco.generateImageMarker(dictionary, self.marker_id, 6)
        cell = self.size_m / 6

        def patch(
            name: str, x: float, y: float, z: float, width: float, height: float, shade: float
        ) -> None:
            tile = pxr.UsdGeom.Cube.Define(stage, path.AppendChild(name))
            tile.CreateSizeAttr(1.0)
            tile.AddTranslateOp().Set(pxr.Gf.Vec3d(x, y, z))
            tile.AddScaleOp().Set(pxr.Gf.Vec3f(width, height, 0.001))
            tile.CreateDisplayColorAttr([pxr.Gf.Vec3f(shade, shade, shade)])

        side = self.size_m + 1.5 * cell
        patch("paper", 0, 0, -0.0015, side, side, 0.97)
        # One visual per contiguous run, with the printed face exactly at the mount.
        for row, line in enumerate(cells):
            edges = np.flatnonzero(np.diff(np.r_[False, line == 0, False])).reshape(-1, 2)
            for x0, x1 in edges:
                patch(
                    f"ink_{row}_{x0}",
                    (float(x0 + x1) / 2 - 3) * cell,
                    (2.5 - row) * cell,
                    -0.0005,
                    float(x1 - x0) * cell,
                    cell,
                    0.006,
                )
