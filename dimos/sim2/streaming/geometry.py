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

"""Static collision in a fixed, metric, Z-up coordinate system."""

from collections.abc import Iterable
from dataclasses import dataclass
import time
from typing import Protocol

import mujoco as mj
import numpy as np
from numpy.typing import NDArray

Vertices = NDArray[np.float64]
XY = tuple[float, float]
Centers = tuple[XY, ...]
PREFIX = "stream/"


class CollisionSource(Protocol):
    """Spatial index of immutable world-space convex pieces.

    Return every piece intersecting the closed XY bounds. A triangle represents
    a surface, >=4 non-coplanar points represent a solid convex hull. Return
    whole pieces with the same stable ID and vertices in every overlapping
    query. Raise on missing coverage. Only the single compiler calls query.
    """

    def query(
        self, xmin: float, ymin: float, xmax: float, ymax: float
    ) -> Iterable[tuple[str, Vertices]]: ...


@dataclass(frozen=True)
class Window:
    centers: Centers
    model: mj.MjModel
    pieces: dict[str, Vertices]
    build_s: float


def _solid(points: Vertices, depth: float) -> Vertices:
    if len(points) != 3:
        return points
    normal = np.cross(points[1] - points[0], points[2] - points[0])
    length = float(np.linalg.norm(normal))
    if length < 1e-10:
        raise ValueError("Degenerate surface triangle")
    # Keep the authored walkable face exact. Extrude steep faces behind
    # their winding instead of producing zero-volume vertical prisms.
    delta = (
        normal * (depth / length) if abs(normal[2]) < 0.1 * length else np.array([0.0, 0.0, depth])
    )
    return np.vstack((points, points - delta))


class Compiler:
    """Copy the base scene, adding only rigid geometry to the world body."""

    def __init__(
        self,
        spec: mj.MjSpec,
        source: CollisionSource,
        origin: tuple[float, float, float],
        half_extent: float,
        max_pieces: int,
        thickness: float,
    ) -> None:
        self.base = spec.copy()
        self.source = source
        self.origin = np.array(origin)
        self.half_extent = half_extent
        self.max_pieces = max_pieces
        self.thickness = thickness

    def build(self, centers: Centers) -> Window:
        start = time.monotonic()
        spec = self.base.copy()
        pieces: dict[str, Vertices] = {}
        h = self.half_extent
        for cx, cy in centers:
            x, y = cx + self.origin[0], cy + self.origin[1]
            for key, vertices in self.source.query(x - h, y - h, x + h, y + h):
                points = np.array(vertices, dtype=np.float64, copy=True)
                if (
                    not key
                    or "\x00" in key
                    or points.ndim != 2
                    or points.shape[1] != 3
                    or len(points) < 3
                    or not np.isfinite(points).all()
                ):
                    raise ValueError(f"Invalid collision piece {key!r}")
                if key in pieces and not np.array_equal(points, pieces[key]):
                    raise ValueError(f"Inconsistent source ID {key!r}")
                points.flags.writeable = False
                pieces[key] = points
                if len(pieces) > self.max_pieces:
                    raise MemoryError("Collision window exceeds piece budget")
        for key in sorted(pieces):
            name = PREFIX + key
            hull = _solid(pieces[key], self.thickness)
            # MjMesh stores float vertices. Keep them close to zero even
            # when the map origin is many kilometres from this window.
            anchor = hull.mean(axis=0)
            spec.add_mesh(name=name, uservert=(hull - anchor).ravel())
            spec.worldbody.add_geom(
                name=name,
                type=mj.mjtGeom.mjGEOM_MESH,
                meshname=name,
                pos=anchor - self.origin,
                contype=1,
                conaffinity=1,
                group=3,
            )
        model = spec.compile()
        return Window(centers, model, pieces, time.monotonic() - start)
