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

"""A kitchen/living room with movable totes and sorting objects."""

from collections.abc import AsyncIterator
from dataclasses import asdict
from functools import cached_property
import hashlib
import json
from pathlib import Path
from typing import Annotated, Any, Literal, Self

import numpy as np
from numpy.typing import NDArray
from pydantic import Field, FiniteFloat, model_validator
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation

from dimos.control.calibration.contact import LoadDynamics
from dimos.core.stream import Out
from dimos.perception.fiducial.registration import Registration
from dimos.robot.assets.model import UsdModel
from dimos.sim2.contacts import CONTACT_STATE, ContactSnapshot
from dimos.sim2.projection import DeviceState
from dimos.sim2.scene import SimScene, SimSceneConfig, SpawnMounts, layer_file, scene_usd
from dimos.simulation.scene_assets.fiducial import PrintedTag
from dimos.simulation.scenes.kitchen_living.observations import (
    KitchenFrame,
    KitchenObject,
    NearbyBody,
)
from dimos.simulation.scenes.kitchen_living.optics import TAG_SIZE_M, rim_tags
from dimos.simulation.scenes.kitchen_living.table import (
    PICKUP_XY,
    RIMMED_TOTES,
    SAGE_XY,
    SMALL_SIZE,
    TableFixture,
)
from dimos.simulation.scenes.procedural import Box
from dimos.utils.data import LfsPath
from dimos.utils.usd_utils.frames import usd_frame_pose
from dimos.utils.usd_utils.pxr import Prim, Stage, layer_from, load_pxr

SCENE = LfsPath("3de0e5e83260bcdfa75431b7493e6e5b/kitchen_living_usd/apartment.usda")
STATION = Path(__file__).with_name("station.usda")
ToteScale = tuple[
    Annotated[float, Field(ge=0.5, le=1, allow_inf_nan=False)],
    Annotated[float, Field(ge=0.5, le=1, allow_inf_nan=False)],
    Annotated[float, Field(ge=0.5, le=1, allow_inf_nan=False)],
]
TOTES = tuple(RIMMED_TOTES)
ORIGINAL_TOTE_SCALE: ToteScale = (1.0, 1.0, 1.0)
_SCALE_ATTRIBUTE = "dimos:toteScale"


def _preserved_profiles(prim: Prim, points: NDArray[np.float64]) -> NDArray[np.bool_]:
    """Keep the authored rim and stacking-foot sections, including baked visuals."""
    path = str(prim.GetPath())
    if "/rim/" in path or "/foot/" in path:
        return np.ones(len(points), dtype=bool)
    selected = np.zeros(len(points), dtype=bool)
    if "/BakedVisuals/" not in path and path != "/apartment/tote_sand/visual":
        return selected
    pxr = load_pxr()
    mesh = pxr.UsdGeom.Mesh(prim)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
    if not np.all(counts == 3):
        raise ValueError("Authored tote visuals must retain their triangular topology")
    faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    edges = np.vstack((faces[:, :2], faces[:, 1:], faces[:, [2, 0]]))
    graph = coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])), shape=(len(points),) * 2)
    count, labels = connected_components(graph.tocsr(), directed=False)
    for label in range(count):
        mask = labels == label
        low, high = points[mask].min(axis=0), points[mask].max(axis=0)
        rim = low[2] >= 0.188 - 1e-6
        foot = high[2] <= 0.012 + 1e-6 and np.all(high[:2] - low[:2] > [0.34, 0.24])
        if rim or foot:
            selected |= mask
    return selected


def scaled_totes(usd: UsdModel, scale: ToteScale) -> UsdModel:
    """Resize the four authored hollow totes while retaining a graspable rim.

    This is an explicitly approximate geometry variant, not a measured product.
    Collision and visual geometry agree; the robot and fixtures do not scale.
    Preserve the 15 mm rim width and original total mass to isolate geometry.
    COM and inertia use the original mass distribution scaled to the new size,
    an approximation rather than identified dynamics for a manufactured tote.
    """
    if scale == ORIGINAL_TOTE_SCALE:
        return usd
    pxr = load_pxr()
    layer = layer_from(pxr, usd.usd, "scaled kitchen totes", usd.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    root = stage.GetDefaultPrim()
    authored_scale = root.GetAttribute(_SCALE_ATTRIBUTE)
    if authored_scale:
        if tuple(authored_scale.Get()) != scale:
            raise ValueError("Changing tote size requires the original unscaled scene")
        return usd
    root.CreateAttribute(_SCALE_ATTRIBUTE, pxr.Sdf.ValueTypeNames.Double3).Set(pxr.Gf.Vec3d(*scale))
    factors = np.asarray(scale)
    geometry = pxr.Usd.Stage.CreateInMemory()
    point_references: list[tuple[Prim, str]] = []
    names = ("tote_sand",) if root.GetAttribute("dimos:stationTemplate").Get() else TOTES
    for name in names:
        body = stage.GetPrimAtPath(f"/apartment/{name}")
        if not body or not body.HasAPI(pxr.UsdPhysics.MassAPI):
            raise ValueError(f"Kitchen scene has no authored rigid tote {name}")
        mass = pxr.UsdPhysics.MassAPI(body)
        dimensions = body.GetAttribute("dimos:asset:dimensions")
        if dimensions:
            dimensions.Set(pxr.Gf.Vec3f(*(factors * [0.4, 0.3, 0.2])))
        stack_pitch = body.GetAttribute("dimos:asset:stackPitch")
        if stack_pitch:
            stack_pitch.Set(0.188 * scale[2])
        axes = mass.GetPrincipalAxesAttr().Get()
        if mass.GetPrincipalAxesAttr().HasAuthoredValueOpinion() and not np.allclose(
            [axes.GetReal(), *axes.GetImaginary()], [1, 0, 0, 0]
        ):
            raise ValueError("Tote scaling requires the authored body-aligned inertia")
        inertia = np.asarray(mass.GetDiagonalInertiaAttr().Get(), dtype=float)
        second_moment = (inertia.sum() / 2 - inertia) * factors**2
        mass.CreatePrincipalAxesAttr(pxr.Gf.Quatf(1, 0, 0, 0))
        mass.GetCenterOfMassAttr().Set(
            pxr.Gf.Vec3f(*(np.asarray(mass.GetCenterOfMassAttr().Get()) * factors))
        )
        mass.GetDiagonalInertiaAttr().Set(pxr.Gf.Vec3f(*(second_moment.sum() - second_moment)))
        # Author the scale on each geometric leaf. Keeping a scale on the rigid
        # root loses nested primitive translations in the current USD importer.
        # Explicit leaf transforms describe the same geometry to USD and MuJoCo.
        cache = pxr.UsdGeom.XformCache()
        scaling = pxr.Gf.Matrix4d(1)
        scaling.SetScale(pxr.Gf.Vec3d(*scale))
        geometries = [prim for prim in pxr.Usd.PrimRange(body) if prim.IsA(pxr.UsdGeom.Gprim)]
        original = [cache.ComputeRelativeTransform(prim, body)[0] for prim in geometries]
        transforms = [
            matrix
            * scaling
            * cache.ComputeRelativeTransform(prim.GetParent(), body)[0].GetInverse()
            for prim, matrix in zip(geometries, original, strict=True)
        ]
        for prim, matrix, transform in zip(geometries, original, transforms, strict=True):
            if prim.IsA(pxr.UsdGeom.Mesh):
                points = np.asarray(pxr.UsdGeom.Mesh(prim).GetPointsAttr().Get(), dtype=float)
                body_points = np.column_stack((points, np.ones(len(points)))) @ np.asarray(matrix)
                profile = _preserved_profiles(prim, body_points[:, :3])
                if profile.any():
                    resized = body_points.copy()
                    resized[:, :3] *= factors
                    # Preserve the corner profiles and rim section by moving
                    # each quadrant inward, rather than thinning its walls.
                    inset = np.array([0.2, 0.15]) * (1 - factors[:2])
                    resized[profile, :2] = (
                        body_points[profile, :2] - np.sign(body_points[profile, :2]) * inset
                    )
                    local = resized @ np.linalg.inv(np.asarray(matrix * scaling))
                    path = f"/geometry/mesh_{len(point_references)}"
                    mesh = pxr.UsdGeom.Mesh.Define(geometry, path)
                    mesh.CreatePointsAttr(
                        pxr.Vt.Vec3fArray.FromNumpy(local[:, :3].astype(np.float32))
                    )
                    mesh.CreateExtentAttr(
                        [
                            pxr.Gf.Vec3f(*local[:, :3].min(axis=0)),
                            pxr.Gf.Vec3f(*local[:, :3].max(axis=0)),
                        ]
                    )
                    for attribute in ("points", "extent"):
                        spec = layer.GetAttributeAtPath(prim.GetPath().AppendProperty(attribute))
                        if spec is not None:
                            spec.owner.RemoveProperty(spec)
                    point_references.append((prim, path))
            pxr.UsdGeom.Xformable(prim).MakeMatrixXform().Set(transform)
        if name == "tote_stack_upper":
            position = body.GetAttribute("xformOp:translate")
            xyz = position.Get()
            position.Set(pxr.Gf.Vec3d(xyz[0], xyz[1], xyz[2] - 0.188 * (1 - scale[2])))
    if point_references:
        file = layer_file(geometry.GetRootLayer().ExportToString(), called="kitchen-tote-geometry")
        for prim, path in point_references:
            prim.GetReferences().AddReference(str(file), path)
    return UsdModel.from_layer(layer.ExportToString(), usd.source_path).with_hashes()


def retain_station(stage: Stage) -> None:
    """Select the same authored physical parts for cooking and for explicit room overrides."""
    root = stage.GetDefaultPrim()
    for rel in root.GetRelationships():
        if rel.GetName().startswith("dimos:frame:"):
            root.RemoveProperty(rel.GetName())
    # Remove the baked apartment as well as collisions. Leaving the original
    # imagery would show a different workspace than the physics engine sees.
    for path, children in (
        (
            "",
            {
                "spawns",
                "Materials",
                "PhysicsMaterials",
                "Lighting",
                "Architecture",
                "Furniture",
                "tote_sand",
            },
        ),
        ("/Architecture", {"floor"}),
        ("/Furniture", {"SortingTable"}),
    ):
        for child in list(stage.GetPrimAtPath("/apartment" + path).GetChildren()):
            if child.GetName() not in children:
                stage.RemovePrim(child.GetPath())


def _restore_room(stage: Stage) -> None:
    """Keep the original apartment's walls and stationary living room furniture.

    The interaction fixture normally crops these away. Use the same authored
    solids for range returns and collisions, without baking the original
    sorting table, kitchen worktop or any movable object into the survey.
    """
    pxr = load_pxr()
    source = pxr.Usd.Stage.Open(str(SCENE), load=pxr.Usd.Stage.LoadNone)
    roots = (
        "Architecture",
        "Furniture/Sofa",
        "Furniture/LoungeChair",
        "Furniture/Credenza",
        "Furniture/CoffeeTable",
    )
    layer = stage.GetRootLayer()
    for name in roots:
        prim = source.GetPrimAtPath("/apartment/" + name)
        if not prim:
            raise ValueError(f"Room fixture requires {name} in the source apartment")
        for box in pxr.Usd.PrimRange(prim):
            if not box.HasAPI(pxr.UsdPhysics.CollisionAPI):
                continue
            if not box.IsA(pxr.UsdGeom.Cube):
                raise ValueError(f"Room shape is not a box: {box.GetPath()}")
            path = box.GetPath()
            parent = path.GetParentPath()
            if stage.GetPrimAtPath(path):
                continue
            # The compact station has its own floor and physics materials.
            # Preserve the hierarchy of nested components such as the sofa.
            for ancestor in parent.GetPrefixes():
                if not stage.GetPrimAtPath(ancestor):
                    target = pxr.UsdGeom.Xform.Define(stage, ancestor)
                    original = pxr.UsdGeom.Xformable(source.GetPrimAtPath(ancestor))
                    if original:
                        target.MakeMatrixXform().Set(original.GetLocalTransformation())
            if not pxr.Sdf.CopySpec(source.GetRootLayer(), path, layer, path):
                raise ValueError(f"Cannot copy room collision {path}")
            shape = pxr.UsdGeom.Cube.Define(stage, parent.AppendChild(f"{box.GetName()}_visual"))
            shape.CreateSizeAttr(pxr.UsdGeom.Cube(box).GetSizeAttr().Get())
            shape.MakeMatrixXform().Set(pxr.UsdGeom.Xformable(box).GetLocalTransformation())
            color = (0.74, 0.73, 0.68) if name == "Architecture" else (0.36, 0.31, 0.25)
            shape.CreateDisplayColorAttr([pxr.Gf.Vec3f(*color)])


def measured_table(
    usd: UsdModel,
    layout: TableFixture,
    *,
    retain_room: bool = False,
    static_boxes: tuple[Box, ...] = (),
) -> UsdModel:
    """Replace the authored furniture with a reviewed table, one tote and a floor.

    Use the existing contact and mass assumptions. A common rigid translation
    puts the initial tote at the task origin without warping the measurements.
    The room's unused spawn frames remain for the declared sim2 mounts.
    """
    pxr = load_pxr()
    layer = layer_from(pxr, usd.usd, "measured table", usd.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    root = stage.GetDefaultPrim()
    signature = hashlib.sha256(layout.model_dump_json().encode()).hexdigest()
    if retain_room:
        signature += "-room"
    if static_boxes:
        if retain_room:
            raise ValueError("Cannot mix surveyed geometry and the reference apartment")
        signature += hashlib.sha256(
            json.dumps([asdict(b) for b in static_boxes], sort_keys=True, allow_nan=False).encode()
        ).hexdigest()
    marker = root.GetAttribute("dimos:tableFixture")
    if marker:
        if marker.Get() != signature:
            raise ValueError("Use the original room for a different table fixture")
        return usd
    root.CreateAttribute("dimos:tableFixture", pxr.Sdf.ValueTypeNames.String).Set(signature)
    retain_station(stage)
    if retain_room:
        _restore_room(stage)

    # Keep only referenced artwork. Unused kitchen textures cost more
    # to stream than the entire tabletop scene.
    bound = {
        target
        for prim in stage.Traverse()
        for target in prim.GetRelationship("material:binding").GetTargets()
        if target
    }
    for shader in list(stage.GetPrimAtPath("/apartment/Materials").GetChildren()):
        if shader.GetPath() not in bound:
            stage.RemovePrim(shader.GetPath())

    def box(
        path: str,
        center: tuple[float, float, float],
        size: tuple[float, float, float],
        color: tuple[float, float, float],
    ) -> None:
        prim = stage.GetPrimAtPath("/apartment/" + path)
        if not prim:
            raise ValueError(f"Missing template for {path}")
        prim.GetAttribute("xformOp:translate").Set(pxr.Gf.Vec3d(*center))
        collision = prim.GetChild("collision")
        collision.GetAttribute("xformOp:scale").Set(pxr.Gf.Vec3f(*size))
        visual = pxr.UsdGeom.Cube.Define(stage, str(prim.GetPath()) + "/visual")
        visual.CreateSizeAttr(1.0)
        visual.AddScaleOp().Set(pxr.Gf.Vec3f(*size))
        visual.CreateDisplayColorAttr([pxr.Gf.Vec3f(*color)])

    length, width, height = layout.table_m
    cx, cy, _ = layout.top_center
    prefix = "Furniture/SortingTable/"
    min_x, max_x = cx - length / 2, cx + length / 2
    min_y, max_y = cy - width / 2, cy + width / 2
    if layout.delivery:
        destination = layout.delivery.surface
        min_x, max_x = min(min_x, destination.x[0]), max(max_x, destination.x[1])
        max_y = max(max_y, destination.y[1])
        source = pxr.Sdf.Path("/apartment/Furniture/SortingTable")
        if not pxr.Sdf.CopySpec(
            layer, source, layer, pxr.Sdf.Path("/apartment/Furniture/Delivery")
        ):
            raise ValueError("Unable to compose delivery table")
    # Author measured static geometry in the task frame. Use exactly the
    # same transform and extents for rendering, ray casts and collision.
    for i, solid in enumerate(static_boxes):
        if (
            solid.kind == "floor"
            or min(solid.half) <= 0
            or abs(solid.center[2] - solid.half[2]) > 0.005
        ):
            raise ValueError("Survey boxes must have positive size and rest on the floor")
        path = f"Architecture/{solid.kind}_{i}"
        source = pxr.Sdf.Path("/apartment/" + prefix + "top")
        target = pxr.Sdf.Path("/apartment/" + path)
        if not pxr.Sdf.CopySpec(layer, source, layer, target):
            raise ValueError(f"Cannot compose {path}")
        box(
            path,
            solid.center,
            (2 * solid.half[0], 2 * solid.half[1], 2 * solid.half[2]),
            (0.64, 0.65, 0.66),
        )
        if solid.yaw:
            pxr.UsdGeom.Xformable(stage.GetPrimAtPath(target)).AddRotateZOp().Set(
                float(np.rad2deg(solid.yaw))
            )
        extent = solid.reach()
        min_x, max_x = (
            min(min_x, solid.center[0] - extent[0]),
            max(max_x, solid.center[0] + extent[0]),
        )
        min_y, max_y = (
            min(min_y, solid.center[1] - extent[1]),
            max(max_y, solid.center[1] + extent[1]),
        )
    floor = stage.GetPrimAtPath("/apartment/Architecture/floor")
    box(
        "Architecture/floor",
        tuple(floor.GetAttribute("xformOp:translate").Get())
        if retain_room
        else ((min_x + max_x) / 2, (min_y + max_y) / 2, -0.055),
        tuple(floor.GetChild("collision").GetAttribute("xformOp:scale").Get())
        if retain_room
        else (max_x - min_x + 5, max_y - min_y + 5, 0.11),
        (0.22, 0.25, 0.27),
    )
    # Each exclusion reuses the table's static collision and contact
    # material. Copy the template before creating its visible cube.
    for index, obstacle in enumerate(layout.obstacles):
        path = prefix + f"obstacle_{index}_{obstacle.landmark.replace('-', '_')}"
        source = pxr.Sdf.Path("/apartment/" + prefix + "top")
        if not pxr.Sdf.CopySpec(layer, source, layer, pxr.Sdf.Path("/apartment/" + path)):
            raise ValueError(f"Unable to build table exclusion for {obstacle.landmark}")
        center = (*obstacle.xy, height + obstacle.size_m[2] / 2)
        box(path, center, obstacle.size_m, (0.88, 0.24, 0.07))
    tables = [(prefix, layout.surface)]
    if layout.delivery:
        tables.append(("Furniture/Delivery/", layout.delivery.surface))
    for path, surface in tables:
        x, y = sum(surface.x) / 2, sum(surface.y) / 2
        a, b = surface.x[1] - surface.x[0], surface.y[1] - surface.y[0]
        thickness = 0.045
        box(
            path + "top",
            (x, y, surface.height - thickness / 2),
            (a, b, thickness),
            (0.64, 0.42, 0.23),
        )
        for index, (dx, dy) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
            leg_height = surface.height - thickness
            position = (x + dx * (a / 2 - 0.09), y + dy * (b / 2 - 0.09), leg_height / 2)
            box(path + f"leg_{index}", position, (0.055, 0.055, leg_height), (0.11, 0.12, 0.14))
    tote = stage.GetPrimAtPath("/apartment/tote_sand")
    tote.GetAttribute("xformOp:translate").Set(pxr.Gf.Vec3d(*PICKUP_XY, height + 0.003))
    pxr.UsdGeom.Xformable(tote).AddRotateZOp().Set(float(np.degrees(layout.yaw_rad)))
    return UsdModel.from_layer(layer.ExportToString(), usd.source_path).with_hashes()


class KitchenLivingConfig(SimSceneConfig):
    # Change only the physical start. Neither the map nor odometry receives this pose.
    spawn_xy_yaw: tuple[FiniteFloat, FiniteFloat, FiniteFloat] | None = None
    retain_room: bool = False
    static_boxes: tuple[Box, ...] = ()
    overhead: Registration | None = None
    load_dynamics: LoadDynamics | None = None
    load_markers: tuple[PrintedTag, ...] | Literal["kit"] = ()
    usd: UsdModel = Field(default_factory=lambda: scene_usd(SCENE))
    main_spawn: Literal["default", "tote_approach", "sage_approach", "tin_approach"] = "default"
    tote_scale: ToteScale = ORIGINAL_TOTE_SCALE
    table_fixture: Path | None = None

    @model_validator(mode="before")
    @classmethod
    def select_geometry(cls, data: Any) -> Any:
        if isinstance(data, dict) and data.get("table_fixture") is not None and "usd" not in data:
            return {**data, "usd": scene_usd(STATION)}
        return data

    @cached_property
    def layout(self) -> TableFixture | None:
        if self.table_fixture is None:
            return None
        return TableFixture.model_validate_json(self.table_fixture.read_bytes())

    @model_validator(mode="after")
    def place_main_spawn(self) -> Self:
        if self.static_boxes and not self.layout:
            raise ValueError("Surveyed geometry requires a measured table frame")
        if self.layout is not None:
            if self.main_spawn != "tote_approach":
                raise ValueError("A reviewed table needs the tote approach spawn")
            length, width, height = self.layout.tote_m
            scale = (
                (0.75, 2 / 3, 0.75)
                if self.layout.tote_m == SMALL_SIZE
                else (length / 0.4, width / 0.3, height / 0.2)
            )
            if not all(0.5 <= ratio <= 1 for ratio in scale):
                raise ValueError("Measured tote is outside the hollow tote model's scale range")
            if "tote_scale" in self.model_fields_set and not np.allclose(
                self.tote_scale, scale, atol=1e-6, rtol=0
            ):
                raise ValueError("Tote scale conflicts with the reviewed outside dimensions")
            self.tote_scale = scale
        if self.load_markers == "kit":
            if self.layout is None or self.layout.tote_m[0] < 0.28:
                raise ValueError("The two 80 mm markers need a surveyed load at least 28 cm long")
            self.load_markers = tuple(
                PrintedTag(**tag.model_dump(), size_m=TAG_SIZE_M)
                for tag in rim_tags(self.layout.tote_m[2])
            )
        self.usd = scaled_totes(self.usd, self.tote_scale)
        if self.layout is not None:
            self.usd = measured_table(
                self.usd, self.layout, retain_room=self.retain_room, static_boxes=self.static_boxes
            )
        pxr = load_pxr()
        layer = layer_from(pxr, self.usd.usd, "kitchen-living table approach", self.usd.asset_root)
        stage = pxr.Usd.Stage.Open(layer)
        if self.load_dynamics is not None:
            if self.layout is None or not self.layout.delivery:
                raise ValueError("Measured load dynamics require an isolated delivery station")
            load = stage.GetPrimAtPath("/apartment/tote_sand")
            mass = load.GetAttribute("physics:mass")
            inertia = load.GetAttribute("physics:diagonalInertia")
            inertia.Set(inertia.Get() * (self.load_dynamics.mass_kg / mass.Get()))
            mass.Set(self.load_dynamics.mass_kg)
            resin = stage.GetPrimAtPath("/apartment/PhysicsMaterials/polypropylene")
            for name in ("physics:staticFriction", "physics:dynamicFriction"):
                resin.GetAttribute(name).Set(self.load_dynamics.sliding_coefficient)
        if self.overhead is not None:
            if self.overhead.frame_id != "workspace":
                raise ValueError("The overhead camera must be registered to the workspace")
            mount = pxr.UsdGeom.Xform.Define(stage, "/apartment/overhead")
            x, y, z, w = self.overhead.rotation_xyzw
            pose = pxr.Gf.Matrix4d(1)
            pose.SetRotate(pxr.Gf.Quatd(w, x, y, z))
            pose.SetTranslateOnly(pxr.Gf.Vec3d(*self.overhead.origin_m))
            mount.MakeMatrixXform().Set(pose)
        elif not stage.GetPrimAtPath("/apartment/overhead"):
            mount = pxr.UsdGeom.Xform.Define(stage, "/apartment/overhead")
            mount.AddTranslateOp().Set(pxr.Gf.Vec3d(-0.48, 1.30, 3.0))
            mount.AddRotateXOp().Set(180.0)
        if self.main_spawn != "default" or self.spawn_xy_yaw is not None:
            spawn = stage.GetPrimAtPath("/apartment/spawns/main")
            if self.load_markers:
                tote = stage.GetPrimAtPath("/apartment/tote_sand")
                if self.layout is None or not self.layout.delivery:
                    raise ValueError("Load markers require a surveyed delivery")
                for tag in self.load_markers:
                    if not tote.GetChild(f"aruco_{tag.marker_id}"):
                        tag.attach(tote)
            if not spawn:
                raise ValueError("Apartment scene has no main spawn")
            transform = pxr.Gf.Matrix4d(1)
            if self.spawn_xy_yaw is not None:
                x, y, yaw = self.spawn_xy_yaw
                transform.SetRotate(pxr.Gf.Rotation(pxr.Gf.Vec3d(0, 0, 1), float(np.rad2deg(yaw))))
                transform.SetTranslateOnly(pxr.Gf.Vec3d(x, y, 0))
            elif self.main_spawn == "tin_approach":
                transform.SetRotate(pxr.Gf.Rotation(pxr.Gf.Vec3d(0, 0, 1), -90))
                transform.SetTranslateOnly(pxr.Gf.Vec3d(-1.30, 0.72, 0))
            elif self.main_spawn == "sage_approach":
                x, y = SAGE_XY
                transform.SetTranslateOnly(pxr.Gf.Vec3d(x - 0.59, y, 0))
            else:
                transform.SetRotate(pxr.Gf.Rotation(pxr.Gf.Vec3d(0, 0, 1), 180))
                transform.SetTranslateOnly(pxr.Gf.Vec3d(0.12, 0.08, 0))
            pxr.UsdGeom.Xformable(spawn).MakeMatrixXform().Set(transform)
        self.usd = UsdModel.from_layer(layer.ExportToString(), self.usd.source_path)
        return self


def body_bounds(usd: UsdModel) -> tuple[dict[str, float], dict[str, tuple[float, float, float]]]:
    """Conservative obstacle radii and centered upright cylinder collision sizes, in metres."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd.usd, "kitchen movable objects", usd.asset_root))
    time = pxr.Usd.TimeCode.Default()
    tokens = pxr.UsdGeom.Tokens
    cache = pxr.UsdGeom.BBoxCache(
        time, [tokens.default_, tokens.proxy, tokens.render, tokens.guide]
    )
    radii: dict[str, float] = {}
    cylinders: dict[str, tuple[float, float, float]] = {}
    for body in stage.GetDefaultPrim().GetChildren():
        if not body.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            continue
        box = cache.ComputeWorldBound(body).ComputeAlignedRange()
        transform = pxr.UsdGeom.Xformable(body).ComputeLocalToWorldTransform(time)
        origin = np.asarray(transform.ExtractTranslation())
        extent = np.maximum(origin - np.asarray(box.GetMin()), np.asarray(box.GetMax()) - origin)
        radius = float(np.linalg.norm(extent))
        if box.IsEmpty() or not np.isfinite(radius) or radius <= 0:
            raise ValueError(f"No usable bounds for {body.GetName()}")
        name = body.GetName()
        radii[name] = radius
        if name in ("tin_1", "tin_2"):
            collision = body.GetChild("collision")
            if (
                not collision
                or not collision.IsA(pxr.UsdGeom.Cylinder)
                or not collision.HasAPI(pxr.UsdPhysics.CollisionAPI)
            ):
                raise ValueError(f"{name} requires a cylindrical collision shape")
            shape = pxr.UsdGeom.Cylinder(collision)
            matrix = pxr.UsdGeom.Xformable(collision).ComputeLocalToWorldTransform(time)
            local = np.asarray(matrix) @ np.linalg.inv(np.asarray(transform))
            if (
                shape.GetAxisAttr().Get() != "Z"
                or not np.allclose(local, np.eye(4), atol=1e-7)
                or not np.allclose(
                    np.asarray(transform)[:3, :3].T @ np.asarray(transform)[:3, :3],
                    np.eye(3),
                    atol=1e-7,
                )
            ):
                raise ValueError(f"{name} requires a centered, unscaled upright cylinder")
            diameter = 2 * float(shape.GetRadiusAttr().Get())
            cylinders[name] = (diameter, diameter, float(shape.GetHeightAttr().Get()))
    return radii, cylinders


def neighbors(
    world: DeviceState, radii: dict[str, float], exclude: str
) -> tuple[NearbyBody, ...] | None:
    """Read the other dynamic roots from the same locked mirror as the contact.

    Body streams are deltas. A stationary body retains its last position.
    """
    result = []
    for name, radius in radii.items():
        if name == exclude:
            continue
        body = world.entity(name)
        if body is None or body.pose is None:
            return None
        x, y, z = body.pose[:3]
        result.append(NearbyBody(name=name, position=(x, y, z), radius_m=radius))
    return tuple(result)


class KitchenLiving(SimScene):
    """Apartment with floor spawns and four independent, stackable totes."""

    config: KitchenLivingConfig
    # Both templates carry the same spawn schema. Only the full apartment needs the archive.
    mounts = SpawnMounts(STATION, "apartment/spawns/main", overhead="apartment/overhead")
    object_contacts: Out[KitchenFrame]

    @cached_property
    def _main_pose(self) -> tuple[float, float, float, float, float, float, float]:
        usd = self.config.usd
        matrix = usd_frame_pose(usd.usd, self.mounts.main.frame, usd.asset_root)
        x, y, z = matrix[:3, 3]
        qx, qy, qz, qw = Rotation.from_matrix(matrix[:3, :3]).as_quat()
        return x, y, z, qx, qy, qz, qw

    async def main(self) -> AsyncIterator[None]:
        async for _ in super().main():
            if self.object_contacts.transport is not None:
                self.observe_contacts(self._world)
            yield

    def observe_contacts(self, world: DeviceState) -> None:
        """Publish synchronised contacts for this scene from a live or stepped world."""
        self._radii, self._sizes = body_bounds(self.config.usd)
        sx, sy, sz = self.config.tote_scale
        for name in TOTES:
            if name in self._radii:
                self._sizes[name] = (0.4 * sx, 0.3 * sy, 0.2 * sz)
        self._main_pose  # noqa: B018 - Cache the USD transform before the first callback.
        world.on_frame(self._publish_objects)

    def _publish_objects(self, world: DeviceState) -> None:
        # Only explicitly requested object measurements have this metadata.
        # Reusing the mirror keeps pose and forces on exactly the same solve.
        with world.lock:
            observed = [
                (
                    world.entities[index].path,
                    payload,
                    neighbors(world, self._radii, world.entities[index].path),
                )
                for index, key, payload in world.received
                if key == CONTACT_STATE
                and index in world.entities
                and world.entities[index].path in self._sizes
            ]
        if not observed or {name for name, _, _ in observed} != self._sizes.keys():
            return
        objects = []
        for name, payload, nearby in observed:
            snapshot = ContactSnapshot.model_validate(payload)
            if snapshot.entity != name:
                return
            objects.append(
                KitchenObject(
                    main_pose=self._main_pose,
                    frame_id="apartment",
                    body_path=f"/apartment/{name}",
                    size=self._sizes[name],
                    snapshot=snapshot,
                    neighbors=nearby,
                    table_fixture=self.config.layout,
                )
            )
        self.object_contacts.publish(KitchenFrame(objects=tuple(objects)))
