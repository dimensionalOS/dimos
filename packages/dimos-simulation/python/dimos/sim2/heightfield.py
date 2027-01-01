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

"""Heightfield ground in a USD scene. MuJoCo's USD reader has no heightfield, so one is a Scope prim with a regular grid of heights in ``dimos:heightfield:*`` attributes: ``origin`` (its first point's x, y), ``spacing`` (m between points), ``counts`` (points along x, y), ``heights`` (z at each point, rows along x, one row per y) and ``depth`` (how far its solid reaches under the lowest point). author_heightfield writes one; add_heightfields adds each to a MjSpec as a hidden collision hfield geom named by its prim path."""

from __future__ import annotations

from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.simulation.sim_world.body import COLLISION_GROUP
from dimos.utils.usd_utils.pxr import load_pxr

PREFIX = "dimos:heightfield:"


def author_heightfield(
    stage: Any,
    path: Any,
    origin: tuple[float, float],
    spacing: float,
    heights: NDArray[np.floating[Any]],
    depth: float,
) -> None:
    """A heightfield prim at ``path`` (under a world-placed parent): ``heights`` (x, y) at points ``spacing`` apart from ``origin``."""
    pxr = load_pxr()
    names = pxr.Sdf.ValueTypeNames
    prim = pxr.UsdGeom.Scope.Define(stage, path).GetPrim()
    nx, ny = heights.shape
    prim.CreateAttribute(PREFIX + "origin", names.Double2).Set(pxr.Gf.Vec2d(*origin))
    prim.CreateAttribute(PREFIX + "spacing", names.Double).Set(float(spacing))
    prim.CreateAttribute(PREFIX + "counts", names.Int2).Set(pxr.Gf.Vec2i(int(nx), int(ny)))
    prim.CreateAttribute(PREFIX + "depth", names.Double).Set(float(depth))
    rows = np.ascontiguousarray(np.asarray(heights, dtype=np.float32).T).reshape(-1)
    prim.CreateAttribute(PREFIX + "heights", names.FloatArray).Set(
        pxr.Vt.FloatArray.FromNumpy(rows)
    )


def add_heightfields(spec: mujoco.MjSpec, stage: Any) -> int:
    """Add each heightfield prim of ``stage`` to ``spec`` (an hfield asset and its geom, both named by the prim's path, hidden in the collision group, colliding as the scene's other colliders do); the count added. A heightfield's parents may only move it, not turn or scale it."""
    pxr = load_pxr()
    xforms = pxr.UsdGeom.XformCache()
    added = 0
    for prim in stage.Traverse():
        attribute = prim.GetAttribute(PREFIX + "heights")
        if not attribute or not attribute.HasValue():
            continue
        nx, ny = prim.GetAttribute(PREFIX + "counts").Get()
        spacing = float(prim.GetAttribute(PREFIX + "spacing").Get())
        x0, y0 = prim.GetAttribute(PREFIX + "origin").Get()
        depth = float(prim.GetAttribute(PREFIX + "depth").Get())
        placed = pxr.Gf.Transform(xforms.GetLocalToWorldTransform(prim))
        if not (
            np.isclose(placed.GetRotation().GetAngle(), 0.0) and np.allclose(placed.GetScale(), 1.0)
        ):
            raise ValueError(
                f"heightfield {prim.GetPath()} is turned or scaled; only moving it is supported"
            )
        shift = placed.GetTranslation()
        rows = np.asarray(attribute.Get(), dtype=np.float64).reshape(ny, nx)
        low, high = float(rows.min()), float(rows.max())
        # MuJoCo needs a positive rise: a level tile gets the float32 step at |high|, and at least float32's eps, never the subnormal step at 0.
        rise = max(
            high - low,
            float(np.spacing(np.float32(abs(high)))),
            float(np.finfo(np.float32).eps),
        )
        name = str(prim.GetPath())
        half = ((nx - 1) * spacing / 2, (ny - 1) * spacing / 2)
        hfield = spec.add_hfield(name=name, nrow=ny, ncol=nx, size=[half[0], half[1], rise, depth])
        hfield.userdata = ((rows - low) / rise).astype(np.float32).reshape(-1)
        spec.worldbody.add_geom(
            name=name,
            type=mujoco.mjtGeom.mjGEOM_HFIELD,
            hfieldname=name,
            pos=[x0 + half[0] + shift[0], y0 + half[1] + shift[1], low + shift[2]],
            group=COLLISION_GROUP,
        )
        added += 1
    return added
