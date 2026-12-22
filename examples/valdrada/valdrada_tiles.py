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

"""Valdrada CTL1 near tiles as collision primitives in a common ENU frame.

Pass either client/public (the flat compile) or a directory prepared with
prepare_terrain.mjs (the lifted surfaces used by Valdrada's terrain=p1 mode).
Only the latter includes measured relief. Read immutable, trusted datasets.
No material, MJCF, robot, route or controller is required here.
"""

from __future__ import annotations

from collections import OrderedDict
from collections.abc import Iterator
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
import threading
from typing import Final

import numpy as np
from numpy.typing import NDArray
from scipy.interpolate import CubicSpline

Points = NDArray[np.float64]
TileKey = tuple[int, int]
Bounds = tuple[float, float, float, float]
_TILE: Final = 512
# Physical layers of the compiled city and the terrain pass. Road paint,
# warning strips, lane coloration and secondary draw layers are not floors.
_SURFACES = (
    "sidewalk",
    "asphalt",
    "gutter",
    "curb",
    "brick",
    "plaza",
    "path",
    "gravel",
    "apron",
    "grass",
    "grassU",
    "terrP1",
    "terrWall",
    "terrRock",
    "rwall",
)

# Upstream FURN IDs. Boxes approximate ground-level obstructions using the
# record's orientation. Dimensions are local x, local z and height, in metres.
_FURNITURE = {
    1: ("tree", 0.36, 0.36, 3.0),
    2: ("lamp", 0.19, 0.19, 6.0),
    3: ("lamp", 0.19, 0.19, 5.0),
    4: ("hydrant", 0.48, 0.33, 0.85),
    5: ("mast", 0.30, 0.30, 5.0),
    6: ("signal", 0.18, 0.18, 3.0),
    7: ("sign", 0.11, 0.11, 2.8),
    8: ("bin", 0.61, 0.61, 1.0),
    9: ("mailbox", 0.59, 0.66, 1.25),
    10: ("shelter", 1.524, 4.267, 2.718),
    11: ("subway", 1.95, 4.40, 1.10),
    12: ("kiosk", 0.29, 0.45, 2.8),
    13: ("newsstand", 1.5, 3.8, 2.8),
    15: ("bench", 1.80, 0.55, 0.82),
    17: ("rack", 0.76, 0.10, 0.89),
    19: ("planter", 0.85, 0.85, 0.65),
    32: ("meter", 0.14, 0.14, 1.3),
    34: ("post", 0.09, 0.09, 2.8),
    35: ("bollard", 0.15, 0.15, 0.91),
}
_BUILDING = struct.Struct("<IHhff28x")
_PROP = struct.Struct("<B3xffff")


@dataclass(frozen=True)
class _Batch:
    kind: str
    vertices: Points
    indices: NDArray[np.int64]
    bounds: Points

    @classmethod
    def create(cls, kind: str, vertices: Points, indices: NDArray[np.int64]) -> _Batch:
        xy = vertices[:, :, :2]
        bounds = np.vstack((xy.min(axis=1).T, xy.max(axis=1).T))
        if not np.isfinite(vertices).all():
            raise ValueError(f"Nonfinite {kind} collision geometry")
        vertices.setflags(write=False)
        return cls(kind, vertices, indices, bounds)

    def query(self, key: str, rect: Bounds) -> Iterator[tuple[str, Points]]:
        x0, y0, x1, y1 = rect
        left, bottom, right, top = self.bounds
        for i in np.flatnonzero((left <= x1) & (bottom <= y1) & (right >= x0) & (top >= y0)):
            yield f"{key}/{self.kind}/{self.indices[i]}", self.vertices[i]


def _slabs(ring: Points, bottom: float, top: float) -> Points:
    lower = np.column_stack((ring, np.full(len(ring), bottom)))
    upper = np.column_stack((ring, np.full(len(ring), top)))
    return np.vstack((lower, upper))


def _buildings(rows: bytes, vertices: bytes, origin: Points) -> Iterator[Points]:
    coords = np.frombuffer(vertices, "<f4").reshape(-1, 2).astype(float)
    coords += origin
    coords[:, 1] *= -1
    for start, count, _, base, height in _BUILDING.iter_unpack(rows):
        if start + count > len(coords):
            raise ValueError("Invalid building footprint")
        if height <= 0 or count < 3:
            continue
        ring = coords[start : start + count]
        following = np.roll(ring, -1, axis=0)
        # Extrude inward 12 cm per facade. A convex hull over the entire
        # footprint would create invisible walls across concave entrance bays.
        area = np.sum(ring[:, 0] * following[:, 1] - ring[:, 1] * following[:, 0])
        if not area:
            continue
        for p, q in zip(ring, following, strict=True):
            dx, dy = q - p
            length = math.hypot(dx, dy)
            if length < 0.01:
                continue
            shift = math.copysign(0.12, area) * np.array([-dy, dx]) / length
            yield _slabs(np.array([p, q, q + shift, p + shift]), base - 0.25, base + height)


def _obstacles(sections: dict[str, bytes], origin: Points) -> Iterator[_Batch]:
    walls = list(_buildings(sections.get("bldg", b""), sections.get("bldgXZ", b""), origin))
    if walls:
        yield _Batch.create("facade", np.stack(walls), np.arange(len(walls)))
    if sections.get("market"):
        records_lk = np.frombuffer(sections["market"], "<f4").reshape(-1, 10)
        stalls = []
        for record in records_lk:
            corners = record[:8].reshape(4, 2) * [1.0, -1.0]
            stalls.append(_slabs(corners, float(record[8]), float(record[9])))
        yield _Batch.create("market", np.stack(stalls), np.arange(len(stalls)))
    props: dict[str, list[tuple[int, Points]]] = {}
    for i, (kind, x, height, z, yaw) in enumerate(_PROP.iter_unpack(sections.get("furn", b""))):
        if kind not in _FURNITURE:
            continue
        name, width, depth, h = _FURNITURE[kind]
        c, s = math.cos(yaw), math.sin(yaw)
        box = 0.5 * np.array([[-width, -depth], [width, -depth], [width, depth], [-width, depth]])
        ring = box @ np.array([[c, s], [s, -c]]) + [x + origin[0], -z - origin[1]]
        props.setdefault(name, []).append((i, _slabs(ring, height - 0.06, height + h)))
    for name in sorted(props):
        records = props[name]
        yield _Batch.create(
            name, np.stack([p for _, p in records]), np.array([i for i, _ in records])
        )


def _decode(path: Path, tile: TileKey) -> tuple[_Batch, ...]:
    raw = path.read_bytes()
    if len(raw) < 8:
        raise ValueError("Truncated CTL1 header")
    magic, size = struct.unpack_from("<II", raw)
    if magic != 0x43544C31 or size > len(raw) - 8:
        raise ValueError("Invalid CTL1 header")
    header = json.loads(raw[8 : 8 + size])
    origin = np.array(header["origin"], dtype=float)
    if not np.array_equal(origin, np.array(tile) * _TILE):
        raise ValueError("Tile origin does not match key")
    base = (8 + size + 3) & ~3
    sections: dict[str, bytes] = {}
    for sec in header["sections"]:
        name = sec["name"]
        if name not in _SURFACES and name not in ("furn", "bldg", "bldgXZ", "market"):
            continue
        typ, stride = ("Uint8Array", 1) if name in ("bldg", "furn") else ("Float32Array", 4)
        start = base + sec["offset"]
        length = sec["length"] * stride
        if (
            sec["type"] != typ
            or name in sections
            or start < base
            or length < 0
            or start + length > len(raw)
            or length != sec["bytes"]
        ):
            raise ValueError(f"Invalid CTL1 section {name}")
        sections[name] = raw[start : start + length]
    batches = []
    for kind in _SURFACES:
        if not sections.get(kind):
            continue
        tri = np.frombuffer(sections[kind], "<f4").reshape(-1, 3, 3).astype(float)
        # Client (east, up, south) -> ENU, leaving origin subtraction to the caller.
        tri[:, :, [0, 2]] += origin
        tri = tri[:, :, [0, 2, 1]]
        tri[:, :, 1] *= -1
        normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        indices = np.flatnonzero(np.linalg.norm(normal, axis=1) > 1.0e-7)
        down = normal[:, 2] < 0
        tri[down] = tri[down, ::-1]
        if len(indices):
            batches.append(_Batch.create(kind, tri[indices], indices))
    batches.extend(_obstacles(sections, origin))
    return tuple(batches)


class City:
    """Bounded near-tile reader. Queries include the one-tile overhang halo.

    ENU metres use Valdrada's geodetic anchor (40.7831, -73.9712). Source
    record keys and coordinates are independent of the query. A dataset can
    be a spatial subset. Missing tiles contribute no synthetic ground.
    """

    def __init__(self, public_path: Path, *, capacity: int = 12):
        if capacity < 1:
            raise ValueError("Tile cache must be positive")
        self.directory = Path(public_path) / "tiles"
        if not self.directory.is_dir():
            raise FileNotFoundError(self.directory)
        self.capacity = capacity
        self._cache: OrderedDict[TileKey, tuple[_Batch, ...]] = OrderedDict()
        self._lock = threading.Lock()

    def _tile(self, key: TileKey) -> tuple[_Batch, ...]:
        with self._lock:
            if key not in self._cache:
                path = self.directory / f"t_{key[0]}_{key[1]}.bin"
                if not path.is_file():
                    return ()
                self._cache[key] = _decode(path, key)
                if len(self._cache) > self.capacity:
                    self._cache.popitem(last=False)
            self._cache.move_to_end(key)
            return self._cache[key]

    def query(
        self, xmin: float, ymin: float, xmax: float, ymax: float
    ) -> Iterator[tuple[str, Points]]:
        """Yield AABB candidates as triangles (N=3) and solid convex boxes (N=8)."""
        rect = xmin, ymin, xmax, ymax
        if not all(math.isfinite(x) for x in rect) or xmin > xmax or ymin > ymax:
            raise ValueError("Expected finite ordered rectangle")
        tx0, tx1 = math.floor(xmin / _TILE), math.floor(xmax / _TILE)
        tz0, tz1 = math.floor(-ymax / _TILE), math.floor(-ymin / _TILE)
        for tx in range(tx0 - 1, tx1 + 2):
            for tz in range(tz0 - 1, tz1 + 2):
                batches = self._tile((tx, tz))
                if not batches and tx0 <= tx <= tx1 and tz0 <= tz <= tz1:
                    raise FileNotFoundError(f"No usable near tile at {tx}_{tz}")
                for batch in batches:
                    yield from batch.query(f"{tx}_{tz}", rect)

    def height_at(self, east: float, north: float) -> float:
        """Highest nonvertical street surface, for choosing a spawn on a known route.

        Use only where surface layers are unambiguous. Does not select a
        particular deck at a multilevel crossing or test obstacle clearance.
        """
        top = -math.inf
        for key, points in self.query(east, north, east, north):
            if len(points) != 3 or key.split("/")[1] in ("curb", "terrWall", "terrRock", "rwall"):
                continue
            origin = points[0]
            x, y = east - origin[0], north - origin[1]
            ux, uy, uz = points[1] - origin
            vx, vy, vz = points[2] - origin
            det = ux * vy - uy * vx
            if abs(det) < 1e-10:
                continue
            a, b = (x * vy - y * vx) / det, (ux * y - uy * x) / det
            if a >= -1e-8 and b >= -1e-8 and a + b <= 1 + 1e-8:
                top = max(top, float(origin[2] + a * uz + b * vz))
        if not math.isfinite(top):
            raise ValueError(f"No terrain below {east:g}, {north:g}")
        return top

    def route(
        self, start_xy: tuple[float, float], end_xy: tuple[float, float], steps: int = 57
    ) -> Points:
        """Return steps+1 terrain samples on a surveyed straight leg. No path planning."""
        if steps < 1:
            raise ValueError("A route must include at least one step")
        return np.array(
            [(x, y, self.height_at(x, y)) for x, y in np.linspace(start_xy, end_xy, steps + 1)]
        )


def harlem_route(city: City) -> Points:
    """Example surveyed path along West 125th Street, from the plaza toward Lenox.

    Each knot is forward and right in metres from the start. Gentle turns
    pass the vending tables, roll cages, produce stall and lamp. Recompute
    the spawn and waypoint heights from actual tile surfaces each time.
    """
    knots = np.array(
        [
            (0, 0.0),
            (9, 0.0),
            (17, 0.2),
            (25, 0.9),
            (33, 1.45),
            (39, 1.45),
            (45, 1.25),
            (54, 0.5),
            (64, -0.3),
            (73, -0.8),
            (76, -0.6),
            (83, 1.0),
            (85, 1.0),
            (89, 0.73),
            (92, 0.81),
            (94, 1.28),
            (98, 2.65),
            (102, 3.0),
            (105, 2.92),
            (109, 2.08),
            (115, 0.7),
            (126, 0.1),
            (143, 0.1),
            (153, 0.4),
            (161, 1.14),
            (170, 0.75),
            (180, 0.2),
            (199, 0.15),
            (207, 0.4),
            (214, 0.82),
            (220, 0.85),
            (228, 0.75),
        ]
    )
    along = np.arange(229)
    right = CubicSpline(knots[:, 0], knots[:, 1], bc_type="clamped")(along)
    east = 1958.97252 + 0.8746 * along - 0.4848 * right
    north = 2874.07054 - 0.4848 * along - 0.8746 * right
    return np.array([(x, y, city.height_at(x, y)) for x, y in zip(east, north, strict=True)])
