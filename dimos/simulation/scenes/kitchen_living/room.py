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
from functools import cached_property
from typing import Annotated, Literal, Self

import numpy as np
from numpy.typing import NDArray
from pydantic import Field, model_validator
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation

from dimos.core.stream import Out
from dimos.robot.assets.model import UsdModel
from dimos.sim2.contacts import CONTACT_STATE, ContactSnapshot
from dimos.sim2.scene import SimScene, SimSceneConfig, SpawnMounts, layer_file, scene_usd
from dimos.sim2.sim import WorldMirror
from dimos.simulation.scenes.kitchen_living.observations import KitchenObject
from dimos.utils.data import LfsPath
from dimos.utils.usd_utils.frames import usd_frame_pose
from dimos.utils.usd_utils.pxr import Prim, layer_from, load_pxr

SCENE = LfsPath("kitchen_living_usd/apartment.usda")
ToteScale = tuple[
    Annotated[float, Field(ge=0.5, le=1, allow_inf_nan=False)],
    Annotated[float, Field(ge=0.5, le=1, allow_inf_nan=False)],
    Annotated[float, Field(ge=0.5, le=1, allow_inf_nan=False)],
]
TOTES = ("tote_sand", "tote_sage", "tote_stack_lower", "tote_stack_upper")
ORIGINAL_TOTE_SCALE: ToteScale = (1.0, 1.0, 1.0)
_SCALE_ATTRIBUTE = "dimos:toteScale"


def _preserved_profiles(prim: Prim, points: NDArray[np.float64]) -> NDArray[np.bool_]:
    """Keep the authored rim and stacking-foot sections, including baked visuals."""
    path = str(prim.GetPath())
    if "/rim/" in path or "/foot/" in path:
        return np.ones(len(points), dtype=bool)
    selected = np.zeros(len(points), dtype=bool)
    if "/BakedVisuals/" not in path:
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
    for name in TOTES:
        body = stage.GetPrimAtPath(f"/apartment/{name}")
        if not body or not body.HasAPI(pxr.UsdPhysics.MassAPI):
            raise ValueError(f"Kitchen scene has no authored rigid tote {name}")
        mass = pxr.UsdPhysics.MassAPI(body)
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


class KitchenLivingConfig(SimSceneConfig):
    usd: UsdModel = Field(default_factory=lambda: scene_usd(SCENE))
    main_spawn: Literal["default", "tote_approach"] = "default"
    tote_scale: ToteScale = ORIGINAL_TOTE_SCALE

    @model_validator(mode="after")
    def place_main_spawn(self) -> Self:
        self.usd = scaled_totes(self.usd, self.tote_scale)
        if self.main_spawn == "tote_approach":
            pxr = load_pxr()
            layer = layer_from(
                pxr, self.usd.usd, "kitchen-living tote approach", self.usd.asset_root
            )
            stage = pxr.Usd.Stage.Open(layer)
            spawn = stage.GetPrimAtPath("/apartment/spawns/main")
            if not spawn:
                raise ValueError("Apartment scene has no main spawn")
            transform = pxr.Gf.Matrix4d(1)
            transform.SetRotate(pxr.Gf.Rotation(pxr.Gf.Vec3d(0, 0, 1), 180))
            transform.SetTranslateOnly(pxr.Gf.Vec3d(0.12, 0.08, 0))
            pxr.UsdGeom.Xformable(spawn).MakeMatrixXform().Set(transform)
            self.usd = UsdModel.from_layer(layer.ExportToString(), self.usd.source_path)
        return self


class KitchenLiving(SimScene):
    """Apartment with floor spawns and four independent, stackable totes."""

    config: KitchenLivingConfig
    mounts = SpawnMounts(SCENE)
    object_contacts: Out[KitchenObject]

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
                self._world.on_frame(self._publish_objects)
            yield

    def _publish_objects(self, world: WorldMirror) -> None:
        # Only explicitly requested object measurements have this metadata.
        # Reusing the mirror keeps pose and forces on exactly the same solve.
        with world.lock:
            observed = [
                (world.entities[index].path, payload)
                for index, key, payload in world.received
                if key == CONTACT_STATE
                and index in world.entities
                and world.entities[index].path in TOTES
            ]
        for name, payload in observed:
            snapshot = ContactSnapshot.model_validate(payload)
            if snapshot.entity != name:
                continue
            sx, sy, sz = self.config.tote_scale
            self.object_contacts.publish(
                KitchenObject(
                    main_pose=self._main_pose,
                    frame_id="apartment",
                    body_path=f"/apartment/{name}",
                    size=(0.4 * sx, 0.3 * sy, 0.2 * sz),
                    snapshot=snapshot,
                )
            )
