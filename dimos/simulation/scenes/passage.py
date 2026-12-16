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


"""Reproducible, translation-only clearance and release tests on imported geometry."""

from __future__ import annotations

from itertools import pairwise
from pathlib import Path
from typing import Annotated, Literal

import mujoco as mj
import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.mujoco import compile_scene
from dimos.sim2.scene import scene_usd

Vector = tuple[float, float, float]
PrimPath = Annotated[str, Field(pattern=r"^(/[A-Za-z_][A-Za-z0-9_]*)+$")]


class Passage(BaseModel):
    """Fixed-orientation body origin waypoints in world metres. Last point is a release."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    subject: PrimPath
    support: PrimPath
    waypoints: tuple[Vector, ...] = Field(min_length=2, max_length=512)
    clearance_m: float = Field(default=0, ge=0)
    uncertainty_m: float = Field(default=0, ge=0)
    step_m: float = Field(default=0.001, gt=0, le=0.01)
    settle_s: float = Field(default=1, ge=0.2, le=10)
    max_drop_m: float = Field(default=0.03, gt=0)
    scene_revision: str | None = None


class PassageResult(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    subject: str
    scene_revision: str
    status: Literal["passed", "failed", "unknown"]
    reason: str
    samples: int = 0
    minimum_m: float | None = None
    pair: tuple[str, str] | None = None
    position_m: Vector | None = None
    landing_m: Vector | None = None
    support_contacts: tuple[str, ...] = ()
    mass_kg: float | None = None
    mass_evidence: Literal["unverified"] = "unverified"


def colliders(model: mj.MjModel, root: str) -> list[int]:
    """Match complete path components, including static geoms folded into worldbody."""
    found = [
        g
        for g in range(model.ngeom)
        if (model.geom_contype[g] or model.geom_conaffinity[g])
        and (model.geom(g).name == root or model.geom(g).name.startswith(root + "/"))
    ]
    if not found:
        raise ValueError(f"No physical geometry at {root}")
    return found


def free_address(model: mj.MjModel, shapes: list[int]) -> int | None:
    bodies = set(int(model.geom_bodyid[g]) for g in shapes)
    if len(bodies) != 1:
        return None
    body = bodies.pop()
    joint = int(model.body_jntadr[body])
    if joint < 0 or model.jnt_type[joint] != mj.mjtJoint.mjJNT_FREE:
        return None
    return int(model.jnt_qposadr[joint])


def probe(scene: UsdModel, passage: Passage) -> PassageResult:
    """Hold neighbors at authored poses during the sweep. Simulate all bodies on release."""
    version = scene_revision(scene.with_hashes())
    if passage.scene_revision and passage.scene_revision != version:
        raise ValueError("Scene revision differs from the declared test")
    model = compile_scene(scene)
    data = mj.MjData(model)
    shapes = colliders(model, passage.subject)
    support = set(colliders(model, passage.support))
    address = free_address(model, shapes)
    if support.intersection(shapes):
        raise ValueError("Subject and support must be distinct")
    if address is None:
        return PassageResult(
            subject=passage.subject,
            scene_revision=version,
            status="failed",
            reason="subject is not an independent free body",
        )
    body = int(model.geom_bodyid[shapes[0]])
    if set(shapes) != {
        g
        for g in range(model.ngeom)
        if model.geom_bodyid[g] == body and (model.geom_contype[g] or model.geom_conaffinity[g])
    }:
        raise ValueError("Select the complete rigid body, including every collider")
    pairs = [
        (g, j)
        for g in shapes
        for j in range(model.ngeom)
        if j not in shapes
        and (
            model.geom_contype[g] & model.geom_conaffinity[j]
            or model.geom_conaffinity[g] & model.geom_contype[j]
        )
    ]
    if not pairs or not support.intersection(j for _, j in pairs):
        raise ValueError("Support cannot collide with the moving body")
    low = float("inf")
    count = 0
    nearest = None
    worst = None
    landing = None
    touched: tuple[str, ...] = ()

    def result(status: Literal["passed", "failed", "unknown"], reason: str) -> PassageResult:
        return PassageResult(
            subject=passage.subject,
            scene_revision=version,
            status=status,
            reason=reason,
            minimum_m=low,
            position_m=worst,
            pair=nearest,
            samples=count,
            landing_m=landing,
            support_contacts=touched,
            mass_kg=float(model.body_mass[body]),
        )

    for a, b in pairwise(passage.waypoints):
        n = max(1, int(np.ceil(np.linalg.norm(np.subtract(a, b)) / passage.step_m)))
        if n + count > 100000:
            raise ValueError("Path exceeds 100000 samples")
        for point in np.linspace(a, b, n + 1):
            data.qpos[address : address + 3] = point
            mj.mj_fwdPosition(model, data)  # type: ignore[attr-defined]
            count += 1
            for g, j in pairs:
                delta = mj.mj_geomDistance(  # type: ignore[attr-defined]
                    model, data, g, j, low if np.isfinite(low) and low > 0 else 1e5, None
                )
                if delta < low:
                    low = delta
                    nearest = (model.geom(g).name, model.geom(j).name)
                    worst = tuple(float(v) for v in point)
            if low < passage.clearance_m:
                return result("failed", "blocked path")
    # Translation changes closest distance by at most the translation length.
    if low - passage.step_m / 2 - passage.uncertainty_m <= passage.clearance_m:
        return result("unknown", "clearance unresolved at requested spacing and uncertainty")
    mj.mj_step(model, data, nstep=int(np.ceil(passage.settle_s / model.opt.timestep)))
    mj.mj_forward(model, data)
    touched = tuple(
        sorted(
            {
                model.geom(j).name
                for c in data.contact
                for g, j in ((c.geom1, c.geom2), (c.geom2, c.geom1))
                if g in shapes and j in support and c.efc_address >= 0
            }
        )
    )
    landing = tuple(float(v) for v in data.qpos[address : address + 3])
    if (
        not touched
        or np.linalg.norm(np.subtract(landing, passage.waypoints[-1])) > passage.max_drop_m
    ):
        return result("failed", "release lost intended support")
    if np.linalg.norm(data.cvel[body]) > 0.02:
        return result("failed", "release did not settle")
    return result("passed", "clear sweep and supported release")


def probe_file(usd: Path, plan: Path, output: Path) -> PassageResult:
    request = Passage.model_validate_json(plan.read_bytes())
    outcome = probe(scene_usd(usd.resolve()), request)
    with output.open("x") as stream:
        stream.write(outcome.model_dump_json(indent=2) + "\n")
    return outcome
