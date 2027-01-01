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

"""Whether a USD is a skeleton: joints and bodies in light layers, everything heavy (an extra) in files whose prims declare their sha256."""

from __future__ import annotations

from collections.abc import Callable, Iterable, Mapping
from concurrent.futures import Future
from dataclasses import dataclass, field
import os
from pathlib import Path
import threading
from typing import TYPE_CHECKING

from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import (
    URL_PATTERN,
    asset_hash,
    files_version,
    names_files,
    spec_asset_paths,
)
from dimos.utils.usd_utils.lfs import pull_lfs_files, pull_usd_layers
from dimos.utils.usd_utils.pxr import Layer, Pxr, Spec, Stage, layer_from, load_pxr

if TYPE_CHECKING:
    from dimos.robot.assets.model import UsdModel

logger = setup_logger()


@dataclass
class _Walk:
    """A composed USD sorted into skeleton layers and extras, with the files each prim names."""

    stage: Stage
    root: Layer
    problems: list[str] = field(default_factory=list)
    # Composed prim path -> the files (absolute paths) its specs in skeleton layers name.
    prim_files: dict[str, set[str]] = field(default_factory=dict)


def usd_skeleton_problems(usd: UsdModel) -> list[str]:
    """Every way ``usd`` is not a skeleton USD, each saying what to change; only what its stage composes (each set's selected variant) is checked, and a URL is skipped."""
    walk = _walk(usd)
    hashes = _file_hashes(set().union(*walk.prim_files.values()), walk.problems)
    for path, files in sorted(walk.prim_files.items()):
        if not files <= hashes.keys():
            continue
        expected = files_version({file: hashes[file] for file in files})
        found = walk.stage.GetPrimAtPath(path).GetAssetInfoByKey("version")
        if found == expected:
            continue
        what = "declares no assetInfo version" if found is None else f"declares {found!r}"
        walk.problems.append(
            f"{path} names {', '.join(sorted(files))} but {what}: set its assetInfo version to {expected!r} "
            f"(UsdModel.with_hashes() writes it)"
        )
    return walk.problems


def usd_with_hashes(usd: UsdModel, hashes: Mapping[str, str]) -> str:
    """``usd``'s layer with each prim naming files declaring them (see files_version): ``hashes`` (absolute path -> sha256) where given, else each file's own."""
    walk = _walk(usd)
    named = set().union(*walk.prim_files.values())
    known = {path: hashes[path] for path in named if path in hashes}
    known |= _file_hashes(named - known.keys(), walk.problems)
    pxr = load_pxr()
    for path, files in sorted(walk.prim_files.items()):
        if not files <= known.keys():
            continue
        spec = walk.root.GetPrimAtPath(path) or pxr.Sdf.CreatePrimInLayer(walk.root, path)
        spec.assetInfo["version"] = files_version({file: known[file] for file in files})
    return str(walk.root.ExportToString())


def enforce_usd_is_skeleton(usd: UsdModel, on_fail: Callable[[str], None]) -> Future[list[str]]:
    """Check ``usd`` on a thread of its own, so nothing waits on it; ``on_fail`` gets the report of every problem. The future holds the problems."""
    checked: Future[list[str]] = Future()

    def check() -> None:
        try:
            problems = usd_skeleton_problems(usd)
        except ImportError as error:
            checked.set_exception(error)
            return
        except Exception as error:
            problems = [f"the USD could not be checked: {error!r}"]
        # Done whatever on_fail does, so nothing waiting on the future waits forever.
        try:
            if problems:
                on_fail(skeleton_report(usd, problems))
        finally:
            checked.set_result(problems)

    threading.Thread(target=check, name="enforce_usd_is_skeleton", daemon=True).start()
    return checked


def skeleton_report(usd: UsdModel, problems: Iterable[str]) -> str:
    listed = list(problems)
    where = usd.source_path or "an inline layer"
    return "\n".join(
        [
            f"{where} is not a skeleton USD ({len(listed)} problem(s)). A skeleton keeps joints and "
            f"rigid bodies in light layers, and names every heavy file (mesh, image, ...) from a prim "
            f'whose assetInfo["version"] declares its sha256:',
            *(f"  - {problem}" for problem in listed),
        ]
    )


def _walk(usd: UsdModel) -> _Walk:
    pxr = load_pxr()
    root_dir = usd.asset_root
    root = layer_from(pxr, usd.usd, "a hardware USD", root_dir)
    # Before the stage opens any nested layer: a clone without LFS smudging has pointers, not meshes or layers.
    pull_usd_layers(pxr, root)
    stage = pxr.Usd.Stage.Open(root)
    walk = _Walk(stage, root)
    # Each layer's specs that the stage composes (unselected variants left out), and the prims they make.
    specs: dict[str, list[tuple[str, Spec]]] = {}
    for prim in stage.Traverse(pxr.Usd.TraverseInstanceProxies(pxr.Usd.PrimAllPrimsPredicate)):
        for spec in prim.GetPrimStack():
            specs.setdefault(spec.layer.identifier, []).append((str(prim.GetPath()), spec))
    skeleton = [root]
    seen = {root.identifier}
    extras: list[str] = []

    def is_skeleton(path: str) -> bool:
        """Whether ``path`` is a skeleton layer (its composed specs author a joint, rigid body or articulation root), queued once to be walked."""
        reached = pxr.Sdf.Layer.Find(path)
        if reached is None or not _physics_prims(specs.get(reached.identifier, [])):
            return False
        if reached.identifier not in seen:
            seen.add(reached.identifier)
            skeleton.append(reached)
        return True

    while skeleton:
        layer = skeleton.pop(0)
        stated = specs.get(layer.identifier, [])
        # The USD itself is read from text, so its layer is named by where it came from.
        shown = str(usd.source_path or "the inline USD") if layer is root else layer.identifier
        walk.problems += _inlined(pxr, layer, shown, stated, stage)
        for where, spec in stated:
            for path in _resolved(layer, spec_asset_paths(pxr, spec)):
                walk.prim_files.setdefault(where, set()).add(path)
                if not is_skeleton(path):
                    extras.append(path)
        for path in _resolved(layer, layer.subLayerPaths):
            if not is_skeleton(path):
                walk.problems.append(
                    f"{shown} sublayers {path}, which is an extra, but no prim can declare "
                    f"a sublayer's sha256: reference it from a prim instead"
                )
    walk.problems += _physics_in_extras(pxr, extras, specs)
    return walk


def _physics_in_extras(
    pxr: Pxr, extras: list[str], specs: Mapping[str, list[tuple[str, Spec]]]
) -> list[str]:
    """What authors joints or bodies inside an extra: everything an extra reaches is an extra."""
    problems = []
    reached_from = {path: path for path in extras}
    queue = list(dict.fromkeys(extras))
    visited = set(queue)
    while queue:
        path = queue.pop(0)
        layer = pxr.Sdf.Layer.Find(path)
        if layer is None:
            continue
        stated = specs.get(layer.identifier, [])
        physics = _physics_prims(stated)
        if physics:
            problems.append(
                f"{path} is an extra (reached through {reached_from[path]}) but authors joints or "
                f"bodies at {', '.join(physics)}: an extra holds only heavy data, so move those into "
                f"a skeleton layer"
            )
        names = (
            [asset for _, spec in stated for asset in spec_asset_paths(pxr, spec)]
            if layer.dirty or not layer.realPath or names_files(pxr, layer.realPath)
            else []
        )
        for child in _resolved(layer, [*names, *layer.subLayerPaths]):
            if child not in visited:
                visited.add(child)
                reached_from[child] = reached_from[path]
                queue.append(child)
    return problems


def _resolved(layer: Layer, assets: Iterable[str]) -> list[str]:
    """The absolute paths of the files ``layer`` names: a URL (omniverse://...) is skipped, neither hashed nor checked."""
    named = list(assets)
    skipped = [asset for asset in named if URL_PATTERN.match(asset)]
    if skipped:
        logger.debug(f"the skeleton check skips {len(skipped)} URL(s), such as {skipped[0]}")
    return [
        os.path.normpath(str(layer.ComputeAbsolutePath(asset)))
        for asset in named
        if not URL_PATTERN.match(asset)
    ]


def _physics_prims(specs: Iterable[tuple[str, Spec]]) -> list[str]:
    """The prims these specs make a joint, rigid body or articulation root."""
    pxr = load_pxr()
    joint = pxr.Tf.Type.Find(pxr.UsdPhysics.Joint)
    physics_apis = {
        pxr.Usd.SchemaRegistry.GetSchemaTypeName(api)
        for api in (pxr.UsdPhysics.RigidBodyAPI, pxr.UsdPhysics.ArticulationRootAPI)
    }
    found = set()
    for _, spec in specs:
        schemas = (
            spec.GetInfo("apiSchemas").ApplyOperations([]) if spec.HasInfo("apiSchemas") else []
        )
        is_joint = bool(spec.typeName) and pxr.Usd.SchemaRegistry.GetTypeFromSchemaTypeName(
            spec.typeName
        ).IsA(joint)
        if is_joint or physics_apis.intersection(schemas):
            found.add(str(spec.path))
    return sorted(found)


def heavy_attributes(pxr: Pxr, spec: Spec, type_name: str) -> list[str]:
    """The attributes on ``spec`` (a prim composing to ``type_name``) a skeleton layer may not hold itself: geometry arrays, uv and normal primvars, skinning weights."""
    light = set(pxr.UsdGeom.Gprim.GetSchemaAttributeNames(True))
    point_based = pxr.Tf.Type.Find(pxr.UsdGeom.PointBased)
    # Prim types besides the point-based ones (Mesh, Points, curves, ...) whose array data a skeleton layer may not hold itself.
    heavy_types = {
        pxr.Usd.SchemaRegistry.GetSchemaTypeName(schema)
        for schema in (pxr.UsdGeom.Subset, pxr.UsdGeom.PointInstancer, pxr.UsdSkel.BlendShape)
    }
    # Attributes a skeleton layer may not hold on any prim.
    heavy_names = {
        pxr.UsdSkel.Tokens.primvarsSkelJointWeights,
        pxr.UsdSkel.Tokens.primvarsSkelJointIndices,
    }
    # Array roles a skeleton layer may not hold on any prim (uvs and normals).
    heavy_roles = {pxr.Sdf.ValueRoleNames.TextureCoordinate, pxr.Sdf.ValueRoleNames.Normal}
    geometry: set[str] = set()
    if type_name in heavy_types or (
        bool(type_name)
        and pxr.Usd.SchemaRegistry.GetTypeFromSchemaTypeName(type_name).IsA(point_based)
    ):
        definition = pxr.Usd.SchemaRegistry().FindConcretePrimDefinition(type_name)
        names = definition.GetPropertyNames() if definition else []
        geometry = {
            name
            for name in names
            if (defined := definition.GetAttributeDefinition(name))
            and defined.GetTypeName().isArray
        } - light
    return sorted(
        attribute.name
        for attribute in spec.attributes
        if attribute.name in geometry
        or attribute.name in heavy_names
        or (attribute.typeName.isArray and attribute.typeName.role in heavy_roles)
    )


def _inlined(
    pxr: Pxr, layer: Layer, shown: str, specs: Iterable[tuple[str, Spec]], stage: Stage
) -> list[str]:
    """The heavy data a skeleton layer holds itself (see heavy_attributes), each as what to move out."""
    problems = []
    # A layer composed into several prims holds each spec once.
    by_spec = {str(spec.path): (composed, spec) for composed, spec in specs}
    for where, (composed, spec) in by_spec.items():
        # An untyped spec (an ``over``) holds the arrays of the type its prim composes to.
        type_name = spec.typeName or stage.GetPrimAtPath(composed).GetTypeName()
        heavy = heavy_attributes(pxr, spec, type_name)
        if heavy:
            problems.append(
                f"{shown} is a skeleton layer but holds {', '.join(heavy)} on {where} "
                f"itself: move that data into its own file, referenced from {where}"
            )
    return problems


def _file_hashes(paths: Iterable[str], problems: list[str]) -> dict[str, str]:
    """Each file's sha256; one that is not there is a problem instead."""
    wanted = set(paths)
    present = {path for path in wanted if os.path.isfile(path)}
    problems += [f"names {path}, which is not there" for path in sorted(wanted - present)]
    pull_lfs_files(Path(path) for path in present)
    return {path: asset_hash(Path(path).read_bytes()) for path in present}
