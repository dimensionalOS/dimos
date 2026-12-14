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

"""Prepare the authored apartment package for sim2's skeleton-USD contract."""

import argparse
import gzip
import hashlib
import json
from pathlib import Path
import tarfile
import tempfile
from typing import Any
import zipfile

import numpy as np

from dimos.robot.assets.model import UsdModel
from dimos.sim2.scene import scene_usd
from dimos.simulation.scenes.kitchen_living.room import SCENE, retain_station, scaled_totes
from dimos.utils.usd_utils.pxr import Prim, Stage, layer_from, load_pxr
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems

SOURCE_SHA256 = "7963271df5646ec5f241556fb23ca1bc1214aed652fbe95010a7c4c7d412dd25"


def _properties(stage: Stage) -> dict[str, Any]:
    values: dict[str, Any] = {}
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        values[path] = (prim.GetTypeName(), tuple(prim.GetAppliedSchemas()))
        for attribute in prim.GetAttributes():
            values[str(attribute.GetPath())] = (
                attribute.Get(),
                [(time, attribute.Get(time)) for time in attribute.GetTimeSamples()],
            )
        for relationship in prim.GetRelationships():
            values[str(relationship.GetPath())] = relationship.GetTargets()
    return values


def split_geometry(path: Path) -> dict[str, int]:
    """Externalize mesh arrays, preserving every composed property and physics API."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(path))
    before = _properties(stage)
    layer = stage.GetRootLayer()
    geometry_path = path.with_name(f"{path.stem}_geometry.usdc")
    geometry = pxr.Sdf.Layer.CreateNew(str(geometry_path))
    root = stage.GetDefaultPrim()
    root_spec = pxr.Sdf.CreatePrimInLayer(geometry, root.GetPath())
    root_spec.specifier = pxr.Sdf.SpecifierDef
    root_spec.typeName = root.GetTypeName()
    geometry.defaultPrim = root.GetName()
    moved = 0
    for prim in stage.Traverse():
        if not (prim.IsA(pxr.UsdGeom.PointBased) or prim.IsA(pxr.UsdGeom.Subset)):
            continue
        for attribute in prim.GetAttributes():
            if not attribute.GetTypeName().isArray or attribute.GetName() == "xformOpOrder":
                continue
            spec = layer.GetAttributeAtPath(attribute.GetPath())
            if spec is None:
                continue
            pxr.Sdf.CreatePrimInLayer(geometry, prim.GetPath())
            pxr.Sdf.CopySpec(layer, spec.path, geometry, spec.path)
            spec.owner.RemoveProperty(spec)
            moved += 1
    geometry.Save()
    root.GetReferences().AddReference(geometry_path.name, root.GetPath())
    layer.Save()
    hashed = UsdModel.from_file(path).with_hashes().usd
    layer.ImportFromString(hashed)
    layer.Save()
    problems = usd_skeleton_problems(UsdModel.from_file(path))
    if problems:
        raise ValueError("Invalid packaged scene: " + "\n".join(problems))
    after = _properties(pxr.Usd.Stage.Open(str(path)))
    if before != after:
        changed = sorted(
            key for key in before.keys() | after.keys() if before.get(key) != after.get(key)
        )
        raise ValueError(f"Scene composition changed: {changed[:20]}")
    return {"properties_checked": len(before), "arrays_externalized": moved}


def package(wheel: Path, output: Path) -> dict[str, Any]:
    """Convert the pinned authored wheel into DimOS's normal LFS asset archive."""
    digest = hashlib.sha256(wheel.read_bytes()).hexdigest()
    if digest != SOURCE_SHA256:
        raise ValueError(f"Unexpected source wheel sha256: {digest}")
    with tempfile.TemporaryDirectory() as temporary:
        root = Path(temporary) / "kitchen_living_usd"
        root.mkdir()
        with zipfile.ZipFile(wheel) as source:
            for name in sorted(source.namelist()):
                prefix = "kitchen_living_scene/"
                if not name.startswith(prefix) or name.endswith(("/", ".py")):
                    continue
                relative = Path(name.removeprefix(prefix))
                if relative.is_absolute() or ".." in relative.parts:
                    raise ValueError(f"Invalid archive path: {name}")
                target = root / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(source.read(name))
            license_name = next(name for name in source.namelist() if name.endswith("/LICENSE"))
            (root / "LICENSE").write_bytes(source.read(license_name))
        checks = {
            name: split_geometry(root / name)
            for name in ("apartment.usda", "tote.usda", "contact_fixture.usda")
        }
        provenance = {
            "package": "dimos-kitchen-living-scene",
            "version": "0.2.0",
            "wheel_sha256": digest,
            "checks": checks,
        }
        (root / "provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")
        output.parent.mkdir(parents=True, exist_ok=True)
        with (
            output.open("wb") as raw,
            gzip.GzipFile(filename="", mode="wb", fileobj=raw, mtime=0) as compressed,
            tarfile.open(fileobj=compressed, mode="w") as archive,
        ):
            for path in sorted(root.rglob("*")):
                if path.is_file():
                    info = archive.gettarinfo(str(path), arcname=str(path.relative_to(root.parent)))
                    info.uid = info.gid = info.mtime = 0
                    info.uname = info.gname = ""
                    info.mode = 0o644
                    with path.open("rb") as content:
                        archive.addfile(info, content)
    return {**provenance, "archive_sha256": hashlib.sha256(output.read_bytes()).hexdigest()}


def _station_visual(stage: Stage, tote: Prim) -> None:
    """Replace the textured render mesh with one low-poly shell from the contact geometry."""
    pxr = load_pxr()
    visual = tote.GetChild("BakedVisuals")
    stage.RemovePrim(visual.GetPath())
    hidden = stage.GetPrimAtPath("/apartment/Materials/hidden")
    hidden.GetChild("Surface").GetAttribute("inputs:diffuseColor").ClearConnections()
    for part in ("diffuseColor", "UV"):
        stage.RemovePrim(hidden.GetChild(part).GetPath())
    cache = pxr.UsdGeom.XformCache()
    points: list[tuple[float, float, float]] = []
    indices: list[int] = []
    counts: list[int] = []
    for shape in pxr.Usd.PrimRange(tote):
        if not shape.HasAPI(pxr.UsdPhysics.CollisionAPI):
            continue
        if shape.IsA(pxr.UsdGeom.Mesh):
            mesh = pxr.UsdGeom.Mesh(shape)
            vertices = np.asarray(mesh.GetPointsAttr().Get())
            faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
            counts.extend(mesh.GetFaceVertexCountsAttr().Get())
            indices.extend(faces + len(points))
            local = cache.ComputeRelativeTransform(shape, tote)[0]
            points.extend(
                (np.column_stack((vertices, np.ones(len(vertices)))) @ np.array(local))[:, :3]
            )
        elif shape.IsA(pxr.UsdGeom.Cube):
            vis = pxr.UsdGeom.Cube.Define(stage, str(shape.GetParent().GetPath()) + "/visual")
            vis.CreateSizeAttr(1.0)
            vis.MakeMatrixXform().Set(pxr.UsdGeom.Xformable(shape).GetLocalTransformation())
            vis.CreateDisplayColorAttr([(0.71, 0.54, 0.34)])

    mesh = pxr.UsdGeom.Mesh.Define(stage, "/apartment/tote_sand/visual")
    mesh.CreatePointsAttr(pxr.Vt.Vec3fArray.FromNumpy(np.array(points, dtype=np.float32)))
    mesh.CreateFaceVertexIndicesAttr(pxr.Vt.IntArray.FromNumpy(np.array(indices, np.int32)))
    mesh.CreateFaceVertexCountsAttr(pxr.Vt.IntArray.FromNumpy(np.array(counts, np.int32)))
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateDisplayColorAttr([(0.71, 0.54, 0.34)])


def station(output: Path) -> None:
    """Derive the small-tote template from the pinned room. Used only when recooking assets."""
    pxr = load_pxr()
    usd = scaled_totes(scene_usd(SCENE), (0.75, 2 / 3, 0.75))
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd.usd, "station", usd.asset_root))
    retain_station(stage)
    for child in stage.GetPrimAtPath("/apartment/Materials").GetChildren():
        if child.GetName() != "hidden":
            stage.RemovePrim(child.GetPath())
    # Flatten the scaled references and prune leftover overrides of absent apartment meshes.
    layer = stage.Flatten(False)
    stage = pxr.Usd.Stage.Open(layer)
    root = stage.GetDefaultPrim()
    for prim in list(stage.Traverse()):
        prim.ClearMetadata("assetInfo")
        for child in prim.GetAllChildren():
            if not child.IsDefined():
                stage.RemovePrim(child.GetPath())
    layer.comment = (
        "Survey template derived from dimos-kitchen-living-scene 0.2.0, Apache-2.0. See prepare.py."
    )
    tote = root.GetChild("tote_sand")
    tote.GetAttribute("dimos:asset:dimensions").Set(pxr.Gf.Vec3f(0.3, 0.2, 0.15))
    tote.GetAttribute("dimos:asset:stackPitch").Set(0.188 * 0.75)
    _station_visual(stage, tote)
    colliders = [
        p.GetPath() for p in pxr.Usd.PrimRange(tote) if p.HasAPI(pxr.UsdPhysics.CollisionAPI)
    ]
    geometry = pxr.Sdf.Layer.CreateAnonymous("tote.usdc")
    pxr.Sdf.CreatePrimInLayer(geometry, tote.GetPath())
    geometry.GetPrimAtPath(root.GetPath()).specifier = pxr.Sdf.SpecifierDef
    for child in list(tote.GetChildren()):
        if not pxr.Sdf.CopySpec(layer, child.GetPath(), geometry, child.GetPath()):
            raise ValueError(f"Unable to copy {child.GetPath()}")
        stage.RemovePrim(child.GetPath())
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    ref = output / "station_geometry.usdc"
    # Sim2 reads the skeleton to restore the contact materials MuJoCo drops on import.
    for path in colliders:
        pxr.Sdf.CreatePrimInLayer(layer, path)
        binding = path.AppendProperty("material:binding:physics")
        if not pxr.Sdf.CopySpec(geometry, binding, layer, binding):
            raise ValueError(f"Missing physics material on {path}")
    geometry.Export(str(ref))
    root.GetReferences().AddReference(str(ref), root.GetPath())
    text = layer.ExportToString().replace(str(ref), ref.name)
    if text.count("@") != 2:
        raise ValueError("Unexpected dependency in the portable station")
    dest = output / "station.usda"
    dest.write_text(text)
    dest.write_text(UsdModel.from_file(dest).with_hashes().usd.rstrip() + "\n")
    if problems := usd_skeleton_problems(UsdModel.from_file(dest)):
        raise ValueError(problems)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wheel", type=Path, nargs="?")
    parser.add_argument(
        "--station",
        action="store_true",
        help="Extract the surveyed station from the staged apartment",
    )
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.station and args.wheel is None:
        station(args.output)
    elif not args.station and args.wheel:
        print(json.dumps(package(args.wheel, args.output), indent=2))
    else:
        parser.error("Pass either WHEEL OUTPUT or --station DIRECTORY")
