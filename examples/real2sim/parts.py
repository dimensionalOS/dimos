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

"""OpenUSD authoring functions shared by the pieces of the example bench.

All dimensions are metres. These helpers write ordinary geometry and named
physics prims. The consumer only needs the published USD and its textures.
"""

from __future__ import annotations

from math import cos, pi, sin
from typing import Any

import mujoco._usd  # noqa: F401  # Register the importer before importing USD.
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

Vec = tuple[float, float, float]


def transform(stage: Any, path: str, xyz: Vec = (0, 0, 0), yaw: float = 0) -> Any:
    prim = UsdGeom.Xform.Define(stage, path)
    prim.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    if yaw:
        prim.AddRotateZOp().Set(float(np.degrees(yaw)))
    return prim.GetPrim()


def body(prim: Any, mass_kg: float, center_z: float, inertia: Vec) -> None:
    UsdPhysics.RigidBodyAPI.Apply(prim)
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(mass_kg)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, center_z))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    mass.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))


def finish(shape: Any, color: Vec | None) -> None:
    if color is None:
        # The rendering mesh and the contact model can have different detail.
        UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        shape.CreatePurposeAttr(UsdGeom.Tokens.guide)
    else:
        shape.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def box(stage: Any, path: str, center: Vec, size: Vec, color: Vec | None) -> None:
    prim = UsdGeom.Cube.Define(stage, path)
    prim.CreateSizeAttr(1.0)
    prim.AddTranslateOp().Set(Gf.Vec3d(*center))
    prim.AddScaleOp().Set(Gf.Vec3f(*size))
    finish(prim, color)


def cylinder(stage: Any, path: str, radius: float, lo: float, hi: float, color: Vec | None) -> None:
    if color is not None:
        turned(stage, path, [(lo, radius), (hi, radius)], color)
        return
    prim = UsdGeom.Cylinder.Define(stage, path)
    prim.CreateAxisAttr("Z")
    prim.CreateHeightAttr(hi - lo)
    prim.CreateRadiusAttr(radius)
    prim.AddTranslateOp().Set(Gf.Vec3d(0, 0, (lo + hi) / 2))
    finish(prim, color)


def turned(
    stage: Any, path: str, profile: list[tuple[float, float]], color: Vec, ribs: int = 0
) -> None:
    """Surface of revolution, bottom to top as (height, radius) rings."""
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
    finish(mesh, color)


def _panel_shape(prim: Any) -> None:
    """Convert visible unit cubes to meshes for Blender material import."""
    prim.SetTypeName("Mesh")
    prim.RemoveProperty("size")
    mesh = UsdGeom.Mesh(prim)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    # A closed box with sharp edges. Face order is +Z, -Z, -Y, +X, +Y, -X.
    points = [
        (x, y, z)
        for z in (0.5, -0.5)
        for x, y in ((-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5))
    ]
    axes = [(0, 0, 1), (0, 0, -1), (0, -1, 0), (1, 0, 0), (0, 1, 0), (-1, 0, 0)]
    mesh.CreatePointsAttr(points)
    mesh.CreateNormalsAttr([n for n in axes for _ in range(4)])
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    mesh.CreateFaceVertexCountsAttr([4] * 6)
    mesh.CreateFaceVertexIndicesAttr(
        [0, 1, 2, 3, 7, 6, 5, 4, 1, 0, 4, 5, 2, 1, 5, 6, 3, 2, 6, 7, 0, 3, 7, 4]
    )


def bind_solid_finishes(stage: Any, palette: dict[str, tuple[Vec, float, float]]) -> None:
    """Share editable Preview Surface finishes, including paper and ink."""
    materials = {}
    UsdGeom.Scope.Define(stage, "/world/Looks")
    for name, (color, roughness, metallic) in palette.items():
        path = "/world/Looks/" + name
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
        colors = prim.GetAttribute("primvars:displayColor").Get()
        if not colors:
            continue
        if prim.IsA(UsdGeom.Cube):
            _panel_shape(prim)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(materials[colors[0]])


def painted_face(
    stage: Any,
    path: str,
    origin: Vec,
    right: Vec,
    down: Vec,
    asset: str,
    repeat: tuple[float, float] = (1.0, 1.0),
) -> None:
    """An observed, metrically sized surface with a standard UV material."""
    root = path + "/" + asset.split(".")[0].capitalize() + "Finish"
    shader = UsdShade.Shader.Define(stage, root + "/preview")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(1.0)
    reader = UsdShade.Shader.Define(stage, root + "/st")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    texture = UsdShade.Shader.Define(stage, root + "/albedo")
    texture.CreateIdAttr("UsdUVTexture")
    texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(asset))
    for axis in ["wrapS", "wrapT"]:
        texture.CreateInput(axis, Sdf.ValueTypeNames.Token).Set("repeat")
    texture.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    )
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        texture.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    )
    material = UsdShade.Material.Define(stage, root)
    material.CreateSurfaceOutput().ConnectToSource(
        shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    )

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
