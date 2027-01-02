# Copyright 2026-2027 Dimensional Inc.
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

"""Where a scene's cars drive and park and its people walk, as data in the scene's USD: a ``traffic`` scope of Scope/Xform prims (no Gprims, so physics, lidars and cameras never see it), each applying a codeless dimos API schema (named in its apiSchemas, no plugin needed) with ``dimos:traffic:*`` attributes. Any engine reads it with ``TrafficMap.from_usd``; README.md lists every attribute."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.sim2.traffic.constants import (
    ATTRACTOR_RADIUS,
    JUNCTION_CLEARANCE,
    JUNCTION_GREEN,
    LANE_SPEED,
    LANE_WANDER,
    WALKWAY_WANDER,
    XYZ,
)

VERSION = 1
NS = "dimos:traffic:"
SCOPE = "traffic"


@dataclass
class Lane:
    """A lane cars drive along ``centerline`` (in the travel direction), ``width`` wide at each point, at ``speed``; a car may sit up to ``wander`` m off its centre."""

    name: str
    centerline: NDArray[np.float64]  # (n, 3)
    width: NDArray[np.float64]  # (n,)
    speed: float = LANE_SPEED
    wander: float = LANE_WANDER
    next: list[str] = field(default_factory=list)
    opposite: str | None = None
    source: str = "measured"


@dataclass
class Walkway:
    """A path people walk either way along: ``centerline``, ``width`` at each point, and up to ``wander`` m off its centre."""

    name: str
    centerline: NDArray[np.float64]
    width: NDArray[np.float64]
    wander: float = WALKWAY_WANDER
    next: list[str] = field(default_factory=list)
    closed: bool = False
    source: str = "measured"


@dataclass
class WalkArea:
    """A ground polygon of one kind (sidewalk, crosswalk, road, grass) and what crossing it costs each agent kind (inf: never)."""

    name: str
    outline: NDArray[np.float64]  # (n, 3)
    area: str
    cost: dict[str, float] = field(default_factory=dict)


@dataclass
class Crosswalk:
    name: str
    outline: NDArray[np.float64]
    lanes: list[str] = field(default_factory=list)
    source: str = "measured"


@dataclass
class Junction:
    """An intersection: signalled by ``phases`` (green ``green`` s, then ``clearance`` s all red), else an all-way stop."""

    name: str
    outline: NDArray[np.float64]  # (n, 3), out to its stop lines
    lanes: list[str] = field(default_factory=list)  # the connectors crossing it
    phases: list[list[str]] = field(default_factory=list)  # each the connectors moving together
    green: float = JUNCTION_GREEN
    clearance: float = JUNCTION_CLEARANCE


@dataclass
class Walk:
    """A look's walk cycle, from its model's root prim (``dimos:walk:*``)."""

    parts: list[str]  # rigid child prims of the model, each hinged about +Y
    parents: list[str]  # each part's parent part, "torso" the body itself
    pivots: NDArray[np.float64]  # each hinge in the model frame
    angles: NDArray[np.float64]  # (frames, parts) radians over one looping cycle; standing is 0
    stride: float  # m covered in one cycle
    seconds: float  # one cycle at its own pace

    def at(self, phase: float) -> NDArray[np.float64]:
        """The parts' angles at ``phase`` (cycles; looping), between frames linearly."""
        u = (phase % 1.0) * len(self.angles)
        k = int(u) % len(self.angles)
        angles: NDArray[np.float64] = (1 - (u - int(u))) * self.angles[k] + (
            u - int(u)
        ) * self.angles[(k + 1) % len(self.angles)]
        return angles


def _walk(model: Any) -> Walk | None:
    """The walk cycle a look's model carries, if any."""
    names = model.GetAttribute("dimos:walk:parts") if model else None
    if not names or names.Get() is None:
        return None

    def get(name: str) -> Any:
        return model.GetAttribute(f"dimos:walk:{name}").Get()

    parts = [str(p) for p in names.Get()]
    return Walk(
        parts,
        [str(p) for p in get("parents")],
        np.array(get("pivots"), dtype=np.float64).reshape(-1, XYZ),
        np.array(get("angles"), dtype=np.float64).reshape(-1, len(parts)),
        float(get("stride")),
        float(get("seconds")),
    )


@dataclass
class Look:
    """How agents of a ``kind`` may look: a model written as a class prim an engine's agent body inherits."""

    name: str
    kind: str  # vehicle or pedestrian
    asset: str  # relative to the traffic layer
    scale: float = 1.0
    path: str = ""  # where a scene composes it (filled when read)
    walk: Walk | None = None  # its model's walk cycle (filled when read)


@dataclass
class ParkingSpot:
    """A spot a car parks in: its centre and heading (rad), size (length, width), style, the lane it is entered from and the car model already in it."""

    name: str
    center: NDArray[np.float64]  # (3,)
    heading: float
    size: tuple[float, float] = (6.0, 2.4)
    style: str = "parallel"
    lane: str | None = None
    occupant: str | None = None


@dataclass
class Attractor:
    """A place people stop at, facing ``heading``: ``action`` (sit, stand, enter) for ``dwell`` (min, max) s, within ``radius`` m of a walkway."""

    name: str
    position: NDArray[np.float64]
    heading: float
    action: str = "stand"
    dwell: tuple[float, float] = (5.0, 30.0)
    radius: float = ATTRACTOR_RADIUS


@dataclass
class Flow:
    """How busy the traffic is and how its agents behave."""

    people_per_100m: float = 4.0
    cars_per_km: float = 12.0
    jog_share: float = 0.1
    group_share: float = 0.3
    group_size: tuple[int, int] = (2, 3)
    walk_speed: tuple[float, float] = (1.1, 1.5)
    jog_speed: tuple[float, float] = (2.4, 3.2)
    stop_every: tuple[float, float] = (20.0, 90.0)  # s between stops, min and max
    stop_for: tuple[float, float] = (2.0, 15.0)
    attractor_share: float = 0.3  # of stops, how many go to a nearby attractor
    park_share: float = 0.3  # of cars, how many park in a free spot
    park_for: tuple[float, float] = (20.0, 90.0)
    # how a car can move: its hardest braking (m/s^2), its steering lock (deg) and its wheelbase as a share of its length
    car_brake: float = 7.0
    max_steer: float = 35.0
    wheelbase_share: float = 0.6
    # the sideways acceleration a car's turning keeps under (m/s^2): a city driver's, well short of the tyres' grip
    car_lateral_accel: float = 3.0
    # how fast a walker can change its velocity (m/s^2): a person turns round over a step or two, never at once
    walk_accel: float = 2.0
    # how long a walker takes to face a new way (s): about a step, so a jostle or sidestep never swings its body
    walk_turn_time: float = 0.5


@dataclass
class TrafficMap:
    lanes: list[Lane] = field(default_factory=list)
    walkways: list[Walkway] = field(default_factory=list)
    areas: list[WalkArea] = field(default_factory=list)
    crosswalks: list[Crosswalk] = field(default_factory=list)
    spots: list[ParkingSpot] = field(default_factory=list)
    attractors: list[Attractor] = field(default_factory=list)
    obstacles: NDArray[np.float64] = field(default_factory=lambda: np.zeros((0, 3)))  # x, y, radius
    flow: Flow = field(default_factory=Flow)
    doc: str = ""
    junctions: list[Junction] = field(default_factory=list)
    looks: list[Look] = field(default_factory=list)

    def lane(self, name: str) -> Lane:
        return next(lane for lane in self.lanes if lane.name == name)

    # -------------------------------------------------------------- writing

    def write_usd(self, path: Path | str, default_prim: str = SCOPE) -> None:
        """Write this map as its own layer (a ``traffic`` scope a scene references)."""
        from pxr import Gf, Sdf, Usd, Vt

        stage = Usd.Stage.CreateNew(str(path))
        stage.SetMetadata("metersPerUnit", 1.0)
        stage.SetMetadata("upAxis", "Z")
        root = stage.DefinePrim(f"/{default_prim}", "Scope")
        stage.SetDefaultPrim(root)
        if self.doc:
            root.SetMetadata("documentation", self.doc)
        _apply(root, "DimosTrafficFlowAPI")
        _set(root, "version", Sdf.ValueTypeNames.Int, VERSION)
        for key, value in vars(self.flow).items():
            if isinstance(value, tuple):
                _set(root, key, Sdf.ValueTypeNames.Float2, Gf.Vec2f(*value))
            else:
                _set(root, key, Sdf.ValueTypeNames.Float, float(value))
        base = root.GetPath()

        def group(name: str) -> Sdf.Path:
            stage.DefinePrim(base.AppendChild(name), "Scope")
            return base.AppendChild(name)

        lanes = group("lanes")
        for lane in self.lanes:
            prim = stage.DefinePrim(lanes.AppendChild(lane.name), "Scope")
            _apply(prim, "DimosTrafficLaneAPI")
            _curve(prim, lane.centerline, lane.width)
            _set(prim, "agents", Sdf.ValueTypeNames.Token, "vehicle")
            _set(prim, "speed", Sdf.ValueTypeNames.Float, lane.speed)
            _set(prim, "wander", Sdf.ValueTypeNames.Float, lane.wander)
            _set(prim, "source", Sdf.ValueTypeNames.Token, lane.source)
            _rel(prim, "next", [lanes.AppendChild(n) for n in lane.next])
            if lane.opposite:
                _rel(prim, "opposite", [lanes.AppendChild(lane.opposite)])
        walkways = group("walkways")
        for way in self.walkways:
            prim = stage.DefinePrim(walkways.AppendChild(way.name), "Scope")
            _apply(prim, "DimosWalkwayAPI")
            _curve(prim, way.centerline, way.width)
            _set(prim, "agents", Sdf.ValueTypeNames.Token, "pedestrian")
            _set(prim, "wander", Sdf.ValueTypeNames.Float, way.wander)
            _set(prim, "closed", Sdf.ValueTypeNames.Bool, bool(way.closed))
            _set(prim, "source", Sdf.ValueTypeNames.Token, way.source)
            _rel(prim, "next", [walkways.AppendChild(n) for n in way.next])
        areas = group("areas")
        for area in self.areas:
            prim = stage.DefinePrim(areas.AppendChild(area.name), "Scope")
            _apply(prim, "DimosWalkAreaAPI")
            _set(
                prim,
                "outline",
                Sdf.ValueTypeNames.Point3fArray,
                Vt.Vec3fArray.FromNumpy(area.outline.astype(np.float32)),
            )
            _set(prim, "area", Sdf.ValueTypeNames.Token, area.area)
            for kind, cost in area.cost.items():
                _set(prim, f"cost:{kind}", Sdf.ValueTypeNames.Float, float(cost))
        crosswalks = group("crosswalks")
        for walk in self.crosswalks:
            prim = stage.DefinePrim(crosswalks.AppendChild(walk.name), "Scope")
            _apply(prim, "DimosCrosswalkAPI")
            _set(
                prim,
                "outline",
                Sdf.ValueTypeNames.Point3fArray,
                Vt.Vec3fArray.FromNumpy(walk.outline.astype(np.float32)),
            )
            _set(prim, "source", Sdf.ValueTypeNames.Token, walk.source)
            _rel(prim, "lanes", [lanes.AppendChild(n) for n in walk.lanes])
        junctions = group("junctions")
        for junction in self.junctions:
            prim = stage.DefinePrim(junctions.AppendChild(junction.name), "Scope")
            _apply(prim, "DimosTrafficJunctionAPI")
            _set(
                prim,
                "outline",
                Sdf.ValueTypeNames.Point3fArray,
                Vt.Vec3fArray.FromNumpy(junction.outline.astype(np.float32)),
            )
            _rel(prim, "lanes", [lanes.AppendChild(n) for n in junction.lanes])
            _set(prim, "phases", Sdf.ValueTypeNames.Int, len(junction.phases))
            for k, phase in enumerate(junction.phases):
                _rel(prim, f"phase{k}", [lanes.AppendChild(n) for n in phase])
            _set(prim, "green", Sdf.ValueTypeNames.Float, junction.green)
            _set(prim, "clearance", Sdf.ValueTypeNames.Float, junction.clearance)
        looks = group("looks")
        for look in self.looks:
            prim = stage.CreateClassPrim(looks.AppendChild(look.name))
            _apply(prim, "DimosTrafficLookAPI")
            _set(prim, "agents", Sdf.ValueTypeNames.Token, look.kind)
            body = stage.DefinePrim(prim.GetPath().AppendChild("model"), "Xform")
            body.GetReferences().AddReference(look.asset)
            from pxr import UsdGeom

            UsdGeom.Xformable(body).AddScaleOp().Set(Gf.Vec3f(look.scale, look.scale, look.scale))
        spots = group("parking")
        for spot in self.spots:
            prim = stage.DefinePrim(spots.AppendChild(spot.name), "Xform")
            _apply(prim, "DimosParkingSpotAPI")
            _pose(prim, spot.center, spot.heading)
            _set(prim, "size", Sdf.ValueTypeNames.Float2, Gf.Vec2f(*spot.size))
            _set(prim, "style", Sdf.ValueTypeNames.Token, spot.style)
            if spot.lane:
                _rel(prim, "lane", [lanes.AppendChild(spot.lane)])
            if spot.occupant:
                # a path, not a rel: the layer is referenced under the scene, where a rel to a prim outside it is dropped
                _set(prim, "occupant", Sdf.ValueTypeNames.String, spot.occupant)
        attractors = group("attractors")
        for place in self.attractors:
            prim = stage.DefinePrim(attractors.AppendChild(place.name), "Xform")
            _apply(prim, "DimosAttractorAPI")
            _pose(prim, place.position, place.heading)
            _set(prim, "action", Sdf.ValueTypeNames.Token, place.action)
            _set(prim, "dwell", Sdf.ValueTypeNames.Float2, Gf.Vec2f(*place.dwell))
            _set(prim, "radius", Sdf.ValueTypeNames.Float, place.radius)
        prim = stage.DefinePrim(base.AppendChild("obstacles"), "Scope")
        _apply(prim, "DimosTrafficObstaclesAPI")
        xyz = np.c_[self.obstacles[:, :2], np.zeros(len(self.obstacles))].astype(np.float32)
        _set(prim, "points", Sdf.ValueTypeNames.Point3fArray, Vt.Vec3fArray.FromNumpy(xyz))
        _set(
            prim,
            "radius",
            Sdf.ValueTypeNames.FloatArray,
            Vt.FloatArray.FromNumpy(self.obstacles[:, 2].astype(np.float32)),
        )
        stage.GetRootLayer().Save()

    # -------------------------------------------------------------- reading

    @classmethod
    def from_usd(cls, usd: Path | str | Any) -> TrafficMap:
        """The traffic map of a scene (a path or an open stage): every prim applying a traffic schema, wherever it sits; an empty map for a scene without one. Positions are in the stage's world frame. A scene whose default prim has a `traffic` child is opened with only that child composed (not its ground, walls and objects)."""
        from pxr import Usd, UsdGeom

        stage = usd if isinstance(usd, Usd.Stage) else _open_traffic(Path(usd))
        cache = UsdGeom.XformCache()
        out = cls()
        name_of: dict[str, str] = {}

        def world(prim: Any, pts: NDArray[np.float64]) -> NDArray[np.float64]:
            m = np.array(
                cache.GetLocalToWorldTransform(prim), dtype=np.float64
            )  # row-vector convention
            placed: NDArray[np.float64] = np.c_[pts, np.ones(len(pts))] @ m[:, :XYZ]
            return placed

        def heading(prim: Any) -> tuple[NDArray[np.float64], float]:
            m = np.array(cache.GetLocalToWorldTransform(prim), dtype=np.float64)
            return m[3, :3].copy(), float(np.arctan2(m[0, 1], m[0, 0]))

        found = []
        # class prims too (looks are abstract: inherited by an engine's agent bodies, never drawn where written)
        for prim in stage.TraverseAll():
            listed = prim.GetMetadata("apiSchemas")
            schemas = set(prim.GetAppliedSchemas()) | set(
                listed.ApplyOperations([]) if listed else []
            )
            if any(s.startswith("DimosTraffic") or s in _OTHER for s in schemas):
                found.append((prim, schemas))
                name_of[str(prim.GetPath())] = prim.GetName()
        for prim, schemas in found:

            def get(key: str, default: Any = None, prim: Any = prim) -> Any:
                return _get(prim, key, default)

            def rel(key: str, prim: Any = prim) -> list[str]:
                return [name_of.get(str(t), str(t)) for t in _targets(prim, key)]

            if "DimosTrafficFlowAPI" in schemas:
                flow = Flow()
                for key, value in vars(flow).items():
                    got = get(key)
                    if got is not None:
                        setattr(
                            flow,
                            key,
                            tuple(type(value[0])(v) for v in got)
                            if isinstance(value, tuple)
                            else float(got),
                        )
                out.flow = flow
                out.doc = prim.GetMetadata("documentation") or ""
            if "DimosTrafficLaneAPI" in schemas:
                line = world(prim, np.array(get("centerline"), dtype=np.float64))
                out.lanes.append(
                    Lane(
                        prim.GetName(),
                        line,
                        np.array(get("width"), dtype=np.float64),
                        float(get("speed", LANE_SPEED)),
                        float(get("wander", LANE_WANDER)),
                        rel("next"),
                        next(iter(rel("opposite")), None),
                        str(get("source", "measured")),
                    )
                )
            if "DimosWalkwayAPI" in schemas:
                line = world(prim, np.array(get("centerline"), dtype=np.float64))
                out.walkways.append(
                    Walkway(
                        prim.GetName(),
                        line,
                        np.array(get("width"), dtype=np.float64),
                        float(get("wander", WALKWAY_WANDER)),
                        rel("next"),
                        bool(get("closed", False)),
                        str(get("source", "measured")),
                    )
                )
            if "DimosWalkAreaAPI" in schemas:
                cost = {
                    a.GetName().split(":")[-1]: float(a.Get())
                    for a in prim.GetAttributes()
                    if a.GetName().startswith(NS + "cost:")
                }
                out.areas.append(
                    WalkArea(
                        prim.GetName(),
                        world(prim, np.array(get("outline"), dtype=np.float64)),
                        str(get("area")),
                        cost,
                    )
                )
            if "DimosCrosswalkAPI" in schemas:
                out.crosswalks.append(
                    Crosswalk(
                        prim.GetName(),
                        world(prim, np.array(get("outline"), dtype=np.float64)),
                        rel("lanes"),
                        str(get("source", "measured")),
                    )
                )
            if "DimosTrafficLookAPI" in schemas:
                model = prim.GetChild("model")
                refs = model.GetMetadata("references") if model else None
                asset = next(
                    (str(r.assetPath) for r in (refs.ApplyOperations([]) if refs else [])), ""
                )
                scale_op = model.GetAttribute("xformOp:scale") if model else None
                scale = float(scale_op.Get()[0]) if scale_op and scale_op.Get() is not None else 1.0
                out.looks.append(
                    Look(
                        prim.GetName(),
                        str(get("agents")),
                        asset,
                        scale,
                        str(prim.GetPath()),
                        _walk(model),
                    )
                )
            if "DimosTrafficJunctionAPI" in schemas:
                out.junctions.append(
                    Junction(
                        prim.GetName(),
                        world(prim, np.array(get("outline"), dtype=np.float64)),
                        rel("lanes"),
                        [rel(f"phase{k}") for k in range(int(get("phases", 0)))],
                        float(get("green", JUNCTION_GREEN)),
                        float(get("clearance", JUNCTION_CLEARANCE)),
                    )
                )
            if "DimosParkingSpotAPI" in schemas:
                center, yaw = heading(prim)
                occupant = get("occupant")
                out.spots.append(
                    ParkingSpot(
                        prim.GetName(),
                        center,
                        yaw,
                        _pair(get("size", ParkingSpot.size)),
                        str(get("style", "parallel")),
                        next(iter(rel("lane")), None),
                        str(occupant) if occupant else None,
                    )
                )
            if "DimosAttractorAPI" in schemas:
                position, yaw = heading(prim)
                out.attractors.append(
                    Attractor(
                        prim.GetName(),
                        position,
                        yaw,
                        str(get("action", "stand")),
                        _pair(get("dwell", Attractor.dwell)),
                        float(get("radius", ATTRACTOR_RADIUS)),
                    )
                )
            if "DimosTrafficObstaclesAPI" in schemas:
                pts = world(prim, np.array(get("points"), dtype=np.float64).reshape(-1, XYZ))
                radius = np.array(get("radius"), dtype=np.float64)
                out.obstacles = np.vstack([out.obstacles, np.c_[pts[:, :2], radius]])
        return out


def _open_traffic(path: Path) -> Any:
    """``path`` as a stage composing only its default prim's `traffic` child (and the prims above it), wherever a sublayer or reference puts it; the whole stage when that composes nothing (the traffic sits elsewhere)."""
    from pxr import Sdf, Usd

    layer = Sdf.Layer.FindOrOpen(str(path))
    root = layer.defaultPrim if layer is not None else ""
    if root:
        stage = Usd.Stage.OpenMasked(layer, Usd.StagePopulationMask([Sdf.Path(f"/{root}/{SCOPE}")]))
        if stage.GetPrimAtPath(f"/{root}/{SCOPE}"):
            return stage
    return Usd.Stage.Open(str(path))


_OTHER = {
    "DimosWalkwayAPI",
    "DimosWalkAreaAPI",
    "DimosCrosswalkAPI",
    "DimosParkingSpotAPI",
    "DimosAttractorAPI",
}


def _apply(prim: Any, schema: str) -> None:
    # Codeless schemas: listed by name, so the scene needs no plugin to be read (protocols/schema registers them for HasAPI).
    from pxr import Sdf

    items = prim.GetMetadata("apiSchemas") or Sdf.TokenListOp()
    prim.SetMetadata(
        "apiSchemas", Sdf.TokenListOp.Create(prependedItems=[*items.prependedItems, schema])
    )


def _set(prim: Any, key: str, kind: Any, value: Any) -> None:
    prim.CreateAttribute(NS + key, kind, custom=False).Set(value)


def _get(prim: Any, key: str, default: Any = None) -> Any:
    attr = prim.GetAttribute(NS + key)
    if not attr or not attr.HasAuthoredValue():
        return default
    return attr.Get()


def _rel(prim: Any, key: str, targets: list[Any]) -> None:
    if targets:
        prim.CreateRelationship(NS + key, custom=False).SetTargets(targets)


def _targets(prim: Any, key: str) -> list[Any]:
    rel = prim.GetRelationship(NS + key)
    return list(rel.GetTargets()) if rel else []


def _curve(prim: Any, points: NDArray[np.float64], width: NDArray[np.float64]) -> None:
    from pxr import Sdf, Vt

    _set(
        prim,
        "centerline",
        Sdf.ValueTypeNames.Point3fArray,
        Vt.Vec3fArray.FromNumpy(np.asarray(points, np.float32)),
    )
    _set(
        prim,
        "width",
        Sdf.ValueTypeNames.FloatArray,
        Vt.FloatArray.FromNumpy(np.asarray(width, np.float32)),
    )


def _pose(prim: Any, center: NDArray[np.float64], yaw: float) -> None:
    from pxr import Gf, UsdGeom

    xform = UsdGeom.Xformable(prim)
    xform.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    xform.AddRotateZOp().Set(float(np.degrees(yaw)))


def _pair(values: Any) -> tuple[float, float]:
    first, second = (float(v) for v in values)
    return first, second


def polyline_arclength(points: NDArray[np.float64]) -> NDArray[np.float64]:
    arclength: NDArray[np.float64] = np.r_[
        0.0, np.cumsum(np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1))
    ]
    return arclength
