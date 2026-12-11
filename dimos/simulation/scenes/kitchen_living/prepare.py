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

from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.pxr import Stage, load_pxr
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wheel", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(package(args.wheel, args.output), indent=2))
