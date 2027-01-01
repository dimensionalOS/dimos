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

"""Build editable, named OpenUSD objects in a metric Z-up workspace.

All dimensions are metres. These helpers write ordinary geometry and named
physics prims. The consumer only needs the published USD and its textures.
"""

from __future__ import annotations

from collections.abc import Sequence
from itertools import pairwise
from math import cos, degrees, pi, sin
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from dimos.real2sim.scenes.usd_scene import register_spawn_schema
from dimos.utils.usd_utils.frames import SPAWN_API
from dimos.utils.usd_utils.pxr import Prim, Stage

if TYPE_CHECKING:
    from pxr import UsdGeom, UsdShade

Vec = tuple[float, float, float]


def new_stage() -> Stage:
    """Start an in-memory Z-up stage in metres, with /world as its default prim."""
    from pxr import Usd, UsdGeom

    register_spawn_schema()
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/world").GetPrim())
    return stage


def transform(stage: Stage, path: str, xyz: Vec = (0, 0, 0), yaw: float = 0) -> Prim:
    """Place an editable group in its parent frame. Yaw is in radians about local Z."""
    from pxr import Gf, UsdGeom

    prim = UsdGeom.Xform.Define(stage, path)
    prim.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    if yaw:
        prim.AddRotateZOp().Set(degrees(yaw))
    return prim.GetPrim()


def spawn(
    stage: Stage, path: str, xyz: Vec, size: Vec, *, yaw: float = 0, offset: Vec = (0, 0, 0)
) -> Prim:
    """Add a Sim2 mount with a guide volume centered at offset in the mount frame."""
    from pxr import Gf, UsdGeom

    prim = transform(stage, path, xyz, yaw)
    prim.AddAppliedSchema(SPAWN_API)
    guide = UsdGeom.Cube.Define(stage, path + "/volume")
    guide.CreatePurposeAttr(UsdGeom.Tokens.guide)
    guide.CreateSizeAttr(1.0)
    guide.AddTranslateOp().Set(Gf.Vec3d(*offset))
    guide.AddScaleOp().Set(Gf.Vec3f(*size))
    return prim


def body(
    prim: Prim,
    mass_kg: float,
    center_z: float,
    inertia: Vec,
    *,
    center_xy: tuple[float, float] = (0, 0),
    principal_axes: tuple[float, float, float, float] = (1, 0, 0, 0),
) -> None:
    """Make one free body with local COM (m), principal moments (kg m²) and WXYZ axes."""
    from pxr import Gf, UsdPhysics

    UsdPhysics.RigidBodyAPI.Apply(prim)
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(mass_kg)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(*center_xy, center_z))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    mass.CreatePrincipalAxesAttr(Gf.Quatf(*principal_axes))


def bind_friction(prim: Prim, material_path: str, dynamic_friction: float) -> None:
    """Bind a named physics material to a contact or to a group of contacts."""
    from pxr import UsdPhysics, UsdShade

    material = UsdShade.Material.Define(prim.GetStage(), material_path)
    UsdPhysics.MaterialAPI.Apply(material.GetPrim()).CreateDynamicFrictionAttr(dynamic_friction)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, materialPurpose="physics")


def _finish(shape: UsdGeom.Gprim, color: Vec | None) -> None:
    from pxr import Gf, UsdGeom, UsdPhysics

    if color is None:
        # The rendering mesh and the contact model can have different detail.
        UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        shape.CreatePurposeAttr(UsdGeom.Tokens.guide)
    else:
        shape.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def box(stage: Stage, path: str, center: Vec, size: Vec, color: Vec | None) -> None:
    """Add a full-size box at a local center. Pass linear RGB for a visual or None for contact."""
    from pxr import Gf, UsdGeom

    prim = UsdGeom.Cube.Define(stage, path)
    prim.CreateSizeAttr(1.0)
    prim.AddTranslateOp().Set(Gf.Vec3d(*center))
    prim.AddScaleOp().Set(Gf.Vec3f(*size))
    _finish(prim, color)


def cylinder(
    stage: Stage, path: str, radius: float, lo: float, hi: float, color: Vec | None
) -> None:
    """Add a Z cylinder between lo and hi. Pass linear RGB for a visual or None for contact."""
    from pxr import Gf, UsdGeom

    if color is not None:
        turned(stage, path, [(lo, radius), (hi, radius)], color)
        return
    prim = UsdGeom.Cylinder.Define(stage, path)
    prim.CreateAxisAttr("Z")
    prim.CreateHeightAttr(hi - lo)
    prim.CreateRadiusAttr(radius)
    prim.AddTranslateOp().Set(Gf.Vec3d(0, 0, (lo + hi) / 2))
    _finish(prim, color)


def turned(
    stage: Stage,
    path: str,
    profile: Sequence[tuple[float, float]],
    color: Vec | None,
    ribs: int = 0,
) -> None:
    """Revolve (height, radius) rings from bottom to top. None creates a convex contact."""
    from pxr import Gf, UsdGeom, UsdPhysics

    count = 4 * ribs if ribs else 64
    angles = [i * 2 * pi / count for i in range(count)]
    points = []
    normals = []
    indices = []
    for i, (z, r) in enumerate(profile):
        z0, r0 = profile[max(i - 1, 0)]
        z1, r1 = profile[min(i + 1, len(profile) - 1)]
        for j, a in enumerate(angles):
            radius = r * (1 - 0.021 * sin(a * ribs / 2) ** 2)
            points.append((radius * cos(a), radius * sin(a), z))
            tangent = -0.0105 * ribs * sin(ribs * a)
            normals.append(
                Gf.Vec3f(
                    (z1 - z0) * (cos(a) + tangent * sin(a)),
                    (z1 - z0) * (sin(a) - tangent * cos(a)),
                    r0 - r1,
                ).GetNormalized()
            )
            if i:
                a0 = (i - 1) * count + j
                a1 = (i - 1) * count + (j + 1) % count
                indices.extend([a0, a1, a1 + count, a0 + count])
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreatePointsAttr(points)
    mesh.CreateNormalsAttr(normals)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateFaceVertexCountsAttr([4] * (len(indices) // 4) + [count, count])
    mesh.CreateFaceVertexIndicesAttr(
        indices + list(reversed(range(count))) + list(range(len(points) - count, len(points)))
    )
    _finish(mesh, color)
    if color is None:
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")


def _panel_shape(prim: Prim) -> None:
    """Convert visible cubes to meshes for Blender material import."""
    from pxr import UsdGeom

    half = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
    prim.SetTypeName("Mesh")
    prim.RemoveProperty("size")
    mesh = UsdGeom.Mesh(prim)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    # A closed box with sharp edges. Face order is +Z, -Z, -Y, +X, +Y, -X.
    points = [
        (x, y, z)
        for z in (half, -half)
        for x, y in ((-half, -half), (half, -half), (half, half), (-half, half))
    ]
    axes = [(0, 0, 1), (0, 0, -1), (0, -1, 0), (1, 0, 0), (0, 1, 0), (-1, 0, 0)]
    mesh.CreatePointsAttr(points)
    mesh.CreateNormalsAttr([n for n in axes for _ in range(4)])
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    mesh.CreateFaceVertexCountsAttr([4] * 6)
    mesh.CreateFaceVertexIndicesAttr(
        [0, 1, 2, 3, 7, 6, 5, 4, 1, 0, 4, 5, 2, 1, 5, 6, 3, 2, 6, 7, 0, 3, 7, 4]
    )


def bind_solid_finishes(stage: Stage, palette: dict[str, tuple[Vec, float, float]]) -> None:
    """Replace matching constant display colors with named (RGB, roughness, metallic) finishes.

    The palette match consumes the display color so MuJoCo renders subsequent material edits.
    """
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    materials = {}
    looks = str(stage.GetDefaultPrim().GetPath()) + "/Looks"
    UsdGeom.Scope.Define(stage, looks)
    for name, (color, roughness, metallic) in palette.items():
        path = f"{looks}/{name}"
        rgb = Gf.Vec3f(*color)
        material = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + "/surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(rgb)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(1.0)
        material.CreateSurfaceOutput().ConnectToSource(
            shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        )
        materials[rgb] = material
    for prim in list(stage.Traverse()):
        primvars = UsdGeom.PrimvarsAPI(prim)
        display = primvars.GetPrimvar("displayColor")
        if not display or display.GetInterpolation() != UsdGeom.Tokens.constant:
            continue
        colors = display.Get()
        if not colors or len(colors) != 1 or colors[0] not in materials:
            continue
        if prim.IsA(UsdGeom.Cube):
            _panel_shape(prim)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(materials[colors[0]])
        primvars.RemovePrimvar("displayColor")


def sphere_light(
    stage: Stage, path: str, xyz: Vec, radius: float, exposure: float, color: Vec, *, shadows: bool
) -> None:
    """Place a named UsdLux sphere light with linear RGB, unit intensity and exposure in stops."""
    from pxr import Gf, UsdLux

    lamp = UsdLux.SphereLight.Define(stage, path)
    lamp.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    lamp.CreateRadiusAttr(radius)
    lamp.CreateColorAttr(Gf.Vec3f(*color))
    lamp.CreateIntensityAttr(1)
    lamp.CreateExposureAttr(exposure)
    UsdLux.ShadowAPI.Apply(lamp.GetPrim()).CreateShadowEnableAttr(shadows)


def _uv_texture(
    stage: Stage, root: str, name: str, asset: str, color_space: str
) -> UsdShade.Shader:
    from pxr import Sdf, UsdShade

    reader = UsdShade.Shader.Define(stage, root + "/st")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    texture = UsdShade.Shader.Define(stage, f"{root}/{name}")
    texture.CreateIdAttr("UsdUVTexture")
    texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(asset))
    for axis in ["wrapS", "wrapT"]:
        texture.CreateInput(axis, Sdf.ValueTypeNames.Token).Set("repeat")
    texture.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(color_space)
    texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    )
    return texture


def surface_maps(
    stage: Stage,
    material_path: str,
    *,
    normal_map: str | None = None,
    roughness_map: str | None = None,
) -> None:
    """Add tangent-space RGB (+Y) and grayscale roughness to a Preview Surface using st UVs."""
    from pxr import Sdf, UsdShade

    shader, _, _ = UsdShade.Material.Get(stage, material_path).ComputeSurfaceSource()
    if normal_map is not None:
        normal = _uv_texture(stage, material_path, "normal", normal_map, "raw")
        # UsdPreviewSurface expects signed normals, stored as unsigned RGB in the file.
        normal.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set((2, 2, 2, 1))
        normal.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set((-1, -1, -1, 0))
        shader.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
            normal.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        )
    if roughness_map is not None:
        roughness = _uv_texture(stage, material_path, "roughness", roughness_map, "raw")
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).ConnectToSource(
            roughness.CreateOutput("r", Sdf.ValueTypeNames.Float)
        )


def painted_face(
    stage: Stage,
    path: str,
    origin: Vec,
    right: Vec,
    down: Vec,
    asset: str,
    repeat: tuple[float, float] = (1.0, 1.0),
    *,
    normal_map: str | None = None,
    roughness_map: str | None = None,
) -> None:
    """Add a face with sRGB albedo and optional linear surface maps sharing its UV repeats."""
    from pxr import Gf, Sdf, Tf, UsdGeom, UsdShade

    root = path + "/" + Tf.MakeValidIdentifier(Path(asset).stem.capitalize()) + "Finish"
    shader = UsdShade.Shader.Define(stage, root + "/preview")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(1.0)
    texture = _uv_texture(stage, root, "albedo", asset, "sRGB")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        texture.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    )
    material = UsdShade.Material.Define(stage, root)
    material.CreateSurfaceOutput().ConnectToSource(
        shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    )
    surface_maps(stage, root, normal_map=normal_map, roughness_map=roughness_map)

    p = np.array(origin)
    a, b = np.array(right), np.array(down)
    n = np.cross(b, a)
    # A thin solid gives the USD and MuJoCo mesh readers a closed surface.
    step = 0.001 * n / np.linalg.norm(n)
    front = [p + b, p + a + b, p + a, p]
    face = UsdGeom.Mesh.Define(stage, path)
    face.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    face.CreatePointsAttr([v.tolist() for v in front] + [(v - step).tolist() for v in front])
    face.CreateFaceVertexCountsAttr([4] * 6)
    face.CreateFaceVertexIndicesAttr(
        [0, 1, 2, 3, 7, 6, 5, 4, 1, 0, 4, 5, 2, 1, 5, 6, 3, 2, 6, 7, 0, 3, 7, 4]
    )
    face.CreateNormalsAttr([Gf.Vec3f(*(n / np.linalg.norm(n)))] * 8)
    face.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    uv = UsdGeom.PrimvarsAPI(face).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex
    )
    u, v = repeat
    uv.Set([(0, 0), (u, 0), (u, v), (0, v)] * 2)
    UsdShade.MaterialBindingAPI.Apply(face.GetPrim()).Bind(material)


def solid_box(stage: Stage, path: str, center: Vec, size: Vec, color: Vec) -> None:
    """Pair a visible box with a guide collider at path + '_contact'. Use full side lengths."""
    box(stage, path, center, size, color)
    box(stage, path + "_contact", center, size, None)


def support(
    stage: Stage,
    path: str,
    top_center: Vec,
    span: tuple[float, float],
    thickness: float,
    color: Vec,
    *,
    yaw: float = 0,
) -> Prim:
    """Place a slab below a measured top face. The returned frame has its origin on that face."""
    prim = transform(stage, path, top_center, yaw)
    solid_box(stage, path + "/top", (0, 0, -thickness / 2), (*span, thickness), color)
    return prim


def open_container(
    stage: Stage,
    path: str,
    bottom_center: Vec,
    size: Vec,
    opening: tuple[float, float],
    floor_thickness: float,
    color: Vec,
    *,
    yaw: float = 0,
) -> Prim:
    """Build a flat base and four separate sides from outer XYZ and clear inner XY spans."""
    prim = transform(stage, path, bottom_center, yaw)
    width, depth, height = size
    clear_x, clear_y = opening
    wall_x, wall_y = (width - clear_x) / 2, (depth - clear_y) / 2
    solid_box(
        stage, path + "/base", (0, 0, floor_thickness / 2), (width, depth, floor_thickness), color
    )
    z = (floor_thickness + height) / 2
    side_height = height - floor_thickness
    for name, sign in (("minus", -1), ("plus", 1)):
        x = sign * (width - wall_x) / 2
        y = sign * (depth - wall_y) / 2
        solid_box(stage, f"{path}/x_{name}", (x, 0, z), (wall_x, clear_y, side_height), color)
        solid_box(stage, f"{path}/y_{name}", (0, y, z), (width, wall_y, side_height), color)
    return prim


def round_profile(
    stage: Stage,
    path: str,
    xyz: Vec,
    profile: Sequence[tuple[float, float]],
    color: Vec,
    *,
    contacts: Sequence[tuple[float, float]] | None = None,
) -> Prim:
    """Revolve a solid (height, radius) profile with one convex contact per rising segment.

    A second profile can simplify contact detail independently of the visible mesh.
    Repeat a height to make a radial step. Use positive radii and increasing heights.
    """
    prim = transform(stage, path, xyz)
    turned(stage, path + "/surface", profile, color)
    for index, (lower, upper) in enumerate(pairwise(profile if contacts is None else contacts)):
        lo, r0 = lower
        hi, r1 = upper
        if lo == hi:
            continue
        name = f"{path}/contact_{index}"
        if r0 == r1:
            cylinder(stage, name, r0, lo, hi, None)
        else:
            turned(stage, name, (lower, upper), None)
    return prim
