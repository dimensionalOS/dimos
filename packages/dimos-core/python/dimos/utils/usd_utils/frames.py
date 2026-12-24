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

"""Frames: the prims dimos treats as tf frames, each named by its prim path (``frame_path``)."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.utils.usd_utils.pxr import (
    Prim,
    Stage,
    frame_path,
    layer_from,
    load_pxr,
    read_stage,
)
from dimos.utils.usd_utils.read_cache import content_cached

# A scene's spawn points (packages/dimos-sim2/python/dimos/sim2/protocols/schema): each is a tf frame, which robots and objects mount on.
SPAWN_API = "DimosSpawnAPI"


def applies_api(prim: Prim, api: str) -> bool:
    """Whether ``prim`` applies ``api``, read off its apiSchemas as well, so it holds for a schema never registered."""
    if api in prim.GetAppliedSchemas():
        return True
    listed = prim.GetMetadata("apiSchemas")
    return listed is not None and api in listed.ApplyOperations([])


def frame_prims(stage: Stage, named: Iterable[str] = ()) -> list[Prim]:
    """Every prim that carries a frame, parents before children: each rigid body and the prims above it, each spawn point, each prim a DimosFramesAPI rel names, and each prim path ``named``."""
    pxr = load_pxr()
    framed = {pxr.Sdf.Path(f"/{path}") for path in named}
    default = stage.GetDefaultPrim()
    if default:
        framed.add(default.GetPath())
    bodies = []
    for prim in stage.Traverse():
        if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            bodies.append(prim)
        elif prim.IsA(pxr.UsdPhysics.Joint):
            # A joint's bodies are frames even when static (no RigidBodyAPI): the joint is an edge between them.
            for relationship in ("physics:body0", "physics:body1"):
                bodies += [
                    stage.GetPrimAtPath(t) for t in prim.GetRelationship(relationship).GetTargets()
                ]
        elif applies_api(prim, SPAWN_API):
            framed.add(prim.GetPath())
        if has_frames_api(prim):
            framed.update(named_frame_paths(prim))
    for prim in bodies:
        while prim and prim.GetPath() != pxr.Sdf.Path.absoluteRootPath:
            framed.add(prim.GetPath())
            prim = prim.GetParent()
    return [prim for prim in stage.Traverse() if prim.GetPath() in framed]


@content_cached
def usd_frame_names(
    usd: str, root: Path | str | None = None, named: Iterable[str] = ()
) -> set[str]:
    stage = read_stage(usd, root=root)
    return {frame_path(prim) for prim in frame_prims(stage, named)}


@content_cached
def usd_top_frame(usd: str, root: Path | str | None = None) -> str:
    """The frame of the layer's default prim, the top of every frame in it."""
    # The stage is kept in a name: a prim of a stage already collected reads as absent.
    stage = read_stage(usd, root=root)
    default = stage.GetDefaultPrim()
    if not default:
        raise ValueError("the layer declares no defaultPrim, so it has no top frame")
    return frame_path(default)


@content_cached
def usd_frame_edges(
    usd: str, root: Path | str | None = None, named: Iterable[str] = ()
) -> list[tuple[str, str, NDArray[np.float64]]]:
    """Every frame's (parent, frame, 4x4 transform): the nearest frame above it, and where the prims between put it."""
    pxr = load_pxr()
    stage = read_stage(usd, root=root)
    framed = frame_prims(stage, named)
    paths = {prim.GetPath() for prim in framed}
    cache = pxr.UsdGeom.XformCache()
    edges = []
    for prim in framed:
        parent = prim.GetParent()
        while parent and parent.GetPath() not in paths:
            parent = parent.GetParent()
        if not parent:
            continue
        if parent == prim.GetParent():
            local = np.eye(4)
            if prim.IsA(pxr.UsdGeom.Xformable):
                local = _matrix(
                    pxr.UsdGeom.Xformable(prim).GetLocalTransformation(pxr.Usd.TimeCode.Default())
                )
        else:
            local = _matrix(cache.ComputeRelativeTransform(prim, parent)[0])
        edges.append((frame_path(parent), frame_path(prim), local))
    return edges


def _matrix(gf_matrix: Any) -> NDArray[np.float64]:
    # Gf matrices are row-vector, so transposed.
    return np.array(gf_matrix, dtype=np.float64).T


def usd_frame_pose(usd: str, frame: str, root: Path | str | None = None) -> NDArray[np.float64]:
    """Where the prim ``frame`` sits in the frame this USD is mounted on (its default prim's parent), as a 4x4."""
    pxr = load_pxr()
    stage = read_stage(usd, root=root)
    prim = stage.GetPrimAtPath(f"/{frame}")
    if not prim or not prim.IsA(pxr.UsdGeom.Xformable):
        raise KeyError(frame)
    return _matrix(
        pxr.UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(pxr.Usd.TimeCode.Default())
    )


FRAMES_API = "DimosFramesAPI"
_FRAME_REL = "dimos:frame:"
_NAMESPACE_ATTR = "dimos:namespace"


def has_frames_api(prim: Prim) -> bool:
    """Whether ``prim`` applies DimosFramesAPI (a schema never registered)."""
    return applies_api(prim, FRAMES_API)


def named_frame_paths(top: Prim) -> list[Any]:
    """The prims a DimosFramesAPI prim names as tf frames, one per ``dimos:frame:<tf id>`` rel."""
    return [
        target
        for rel in top.GetRelationships()
        if rel.GetName().startswith(_FRAME_REL)
        for target in rel.GetTargets()
    ]


def usd_with_frame_names(
    usd: str, namespace: str, named: Mapping[str, str], root: Path | str | None = None
) -> str:
    """``usd`` with DimosFramesAPI on its top prim: its ``namespace``, and a ``dimos:frame:<tf id>`` rel per named prim."""
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "a layer", root)
    stage = pxr.Usd.Stage.Open(layer)
    top = stage.GetDefaultPrim()
    if not top:
        raise ValueError(
            "the layer declares no defaultPrim, so it has no prim to name its frames on"
        )
    if not has_frames_api(top):
        top.AddAppliedSchema(FRAMES_API)
    top.CreateAttribute(_NAMESPACE_ATTR, pxr.Sdf.ValueTypeNames.String, custom=False).Set(namespace)
    for path, frame_id in sorted(named.items()):
        rel = top.CreateRelationship(_FRAME_REL + frame_id.replace("/", ":"), custom=False)
        rel.SetTargets([pxr.Sdf.Path(f"/{path}")])
    return str(layer.ExportToString())


def world_frame_prims(stage: Stage) -> dict[str, str]:
    """Every tf frame id of a stage -> its prim path: named by a part's rel, else its namespace + path, else its own path."""
    pxr = load_pxr()
    found: dict[str, str] = {}

    def add(frame_id: str, path: str) -> None:
        if found.setdefault(frame_id, path) != path:
            raise ValueError(f"the tf frame {frame_id!r} is both {found[frame_id]!r} and {path!r}")

    # What no part holds (a scene layer written by hand) is called by its prim path.
    prims = iter(pxr.Usd.PrimRange(stage.GetPseudoRoot()))
    for prim in prims:
        if prim.IsPseudoRoot():
            continue
        if has_frames_api(prim):
            prims.PruneChildren()
            continue
        add(str(prim.GetPath())[1:], str(prim.GetPath())[1:])
    tops = [prim for prim in stage.Traverse() if has_frames_api(prim)]
    for top in tops:
        attribute = top.GetAttribute(_NAMESPACE_ATTR)
        namespace = str(attribute.Get()) if attribute and attribute.HasAuthoredValue() else ""
        named: set[str] = set()
        for rel in top.GetRelationships():
            if not rel.GetName().startswith(_FRAME_REL):
                continue
            targets = rel.GetTargets()
            if len(targets) != 1:
                raise ValueError(
                    f"{rel.GetPath()} names {len(targets)} prims; a tf frame is one prim"
                )
            add(rel.GetName()[len(_FRAME_REL) :].replace(":", "/"), str(targets[0])[1:])
            named.add(str(targets[0]))
        placed = top.GetParent().GetPath()
        prims = iter(pxr.Usd.PrimRange(top))
        for prim in prims:
            if prim != top and has_frames_api(prim):
                prims.PruneChildren()
                continue
            if str(prim.GetPath()) in named:
                continue
            relative = str(prim.GetPath().MakeRelativePath(placed))
            add(f"{namespace}/{relative}" if namespace else relative, str(prim.GetPath())[1:])
    return found
