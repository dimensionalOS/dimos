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


"""Bind room roles to image evidence. A failed geometry check must never publish a scene."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Annotated, Literal

import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from scipy.optimize import least_squares

from dimos.manipulation.grasping.tote import TransferRoles
from dimos.perception.survey.landmarks import (
    CameraView,
    MetricSurvey,
    Name,
    Pixel,
    Point,
    Reconstruction,
    Review,
    measure,
    triangulate,
)
from dimos.perception.survey.planes import Digest, Draft, Patch, Positive, cameras, overlays
from dimos.perception.survey.video import sha256

Identifier = Annotated[str, Field(pattern=r"^[a-zA-Z][a-zA-Z0-9_]{0,40}$")]


class Entity(BaseModel):
    """Four top landmarks, cyclically ordered around +Z starting at local (-x,-y)."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    patch: str | None = None
    corners: tuple[Name, Name, Name, Name] | None = None
    support: Identifier = "floor"
    wall_thickness_m: Positive | None = None
    mass_kg: Positive | None = None


class RoomPlan(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    draft_sha256: Digest
    review_sha256: Digest
    entities: dict[Identifier, Entity]
    roles: TransferRoles
    approach_xy_m: tuple[Pixel, ...] = Field(min_length=2)
    envelope_m: tuple[Positive, Positive, Positive]
    uncertainty_m: Positive
    assumptions: str = Field(min_length=12)
    omissions: tuple[str, ...] = Field(min_length=1)


class Room(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    version: Literal[1] = 1
    plan: RoomPlan
    survey: MetricSurvey
    draft: Draft
    check_cameras: dict[str, CameraView]
    fit_errors_px: dict[str, tuple[float | None, float]]
    check_errors_px: dict[str, dict[str, float]]


def _fit_top(
    draft: Draft, model: Reconstruction, observations: dict[str, dict[str, Pixel]], entity: Entity
) -> tuple[Patch, tuple[float | None, float]]:
    """Refine a level rectangle against raw training pixels, never against withheld clicks."""
    keys = entity.corners
    if not keys or len(set(keys)) != 4 or set(keys) - observations.keys():
        raise ValueError("Need four distinct reviewed corner tracks")
    pts = np.array([triangulate(model, observations[k]).position for k in keys])
    xyz = (pts - draft.origin) @ np.array(draft.axes).T
    u, v = xyz[1] - xyz[0], xyz[3] - xyz[0]
    if np.cross(u, v)[2] <= 0:
        raise ValueError("Use counterclockwise top corners as seen from above")
    start = [*xyz.mean(axis=0), np.linalg.norm(u), np.linalg.norm(v), np.arctan2(u[1], u[0])]
    images = sorted(set().union(*(observations[k] for k in keys)))

    def rectangle(x: Point) -> Patch:
        return Patch(
            kind="horizontal",
            center=x[:3].tolist(),
            span=(float(x[3]), float(x[4])),
            yaw=float(x[5]),
            tracks=4,
            rms=0,
        )

    def residual(p: Patch) -> Point:
        errors = []
        for image in images:
            predicted = draft.project(model.views[image], p.corners())
            for i, k in enumerate(keys):
                if image in observations[k]:
                    errors.append(predicted[i] - observations[k][image])
        return np.asarray(errors, dtype=np.float64)

    fit = least_squares(
        lambda x: residual(rectangle(x)).ravel(),
        start,
        bounds=([-np.inf] * 3 + [1e-8, 1e-8, -np.inf], np.inf),
        loss="soft_l1",
    )
    top = rectangle(fit.x)
    after = float(np.linalg.norm(residual(top), axis=1).max())
    if not fit.success or not after <= 4:
        raise ValueError(
            f"Top disagrees with training corners by {after:.2f} px. Review the shape and tracks"
        )
    before = None
    if entity.patch is not None and entity.patch in draft.patches:
        errors = residual(draft.patches[entity.patch])
        if np.isfinite(errors).all():
            before = float(np.linalg.norm(errors, axis=1).max())
    return top, (before, after)


class Edits(BaseModel):
    """The developer or agent can replace, add or delete proposed observations."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    camera_sha256: Digest
    observations: dict[Name, dict[str, Pixel]]
    # These fields must be empty for refinement.
    references: tuple[()] = ()
    checks: tuple[()] = ()
    image_checks: dict[str, dict[Name, Pixel]] = Field(default_factory=dict, max_length=0)


def refine_room(folder: Path, edits: Path, output: Path) -> dict[str, tuple[float | None, float]]:
    """Inspect an arbitrary number of training iterations, without scale or check data."""
    model = cameras(folder)
    draft = Draft.model_validate_json((folder / "draft.json").read_bytes())
    changes = Edits.model_validate_json(edits.read_bytes())
    if not changes.camera_sha256 == draft.camera_sha256 == sha256(folder / "cameras.json"):
        raise ValueError("Edits belong to a different camera solution")
    if any(set(p) & set(draft.check_images) for p in changes.observations.values()):
        raise ValueError("Never fit on reserved images")
    patches = draft.patches.copy()
    errors = {}
    rejected = {}
    for name in sorted({k.rpartition("_")[0] for k in changes.observations}):
        if not name or name == "floor":
            raise ValueError("Use top labels such as bench_0 through bench_3")
        entity = Entity(patch=name, corners=(f"{name}_0", f"{name}_1", f"{name}_2", f"{name}_3"))
        try:
            patches[name], errors[name] = _fit_top(draft, model, changes.observations, entity)
        except ValueError as exc:
            rejected[name] = str(exc)
    output.mkdir(parents=True, exist_ok=False)
    adjusted = draft.model_copy(update={"patches": patches})
    (output / "fit.json").write_text(
        json.dumps(
            {
                "edits_sha256": sha256(edits),
                "fit_errors_px": errors,
                "rejected": rejected,
                "geometry": adjusted.model_dump(),
            },
            indent=2,
            allow_nan=False,
        )
    )
    overlays(folder, model, adjusted, output / "overlays")
    return errors


def fit_room(folder: Path, plan: RoomPlan, output: Path) -> Room:
    """Resolve the editable plan against immutable observations and a separate metric check."""
    model = cameras(folder)
    if not (folder / "review.json").exists():
        raise ValueError(
            "Unscaled draft. Supply review.json with a measured length and independent check"
        )
    if plan.draft_sha256 != sha256(folder / "draft.json") or plan.review_sha256 != sha256(
        folder / "review.json"
    ):
        raise ValueError("Plan belongs to a different draft or review")
    draft = Draft.model_validate_json((folder / "draft.json").read_bytes())
    if draft.camera_sha256 != sha256(folder / "cameras.json") or draft.points_sha256 != sha256(
        folder / "sparse" / str(model.model_id) / "points3D.bin"
    ):
        raise ValueError("Reconstruct the draft against the current cameras and tracks")
    review = Review.model_validate_json((folder / "review.json").read_bytes())
    if not review.checks or not review.image_checks:
        raise ValueError("Need a separate length and reserved image checks")
    if set(review.image_checks) - set(draft.check_images) or any(
        set(p) & set(draft.check_images) for p in review.observations.values()
    ):
        raise ValueError("Keep reserved frames separate from the fit")
    survey = measure(folder)
    if max(pt.leave_one_out_m for pt in survey.landmarks.values()) > plan.uncertainty_m:
        raise ValueError("Landmark sensitivity exceeds the declared uncertainty")
    if any(
        abs(error) > plan.uncertainty_m
        for error in (*survey.reference_errors_m, *survey.check_errors_m)
    ):
        raise ValueError("Measured length residual exceeds the declared uncertainty")
    roles = plan.roles
    required = {roles.source, roles.destination, roles.item}
    if required - plan.entities.keys() or {"floor", "spawn"} & plan.entities.keys():
        raise ValueError("Bind distinct source, item and destination. Reserve floor and spawn")
    for key in (roles.source, roles.destination):
        support = plan.entities[key]
        if support.mass_kg or support.support != "floor" or support.wall_thickness_m:
            raise ValueError(f"{key} must be a fixed support on the floor")
    parcel = plan.entities[roles.item]
    if parcel.support != roles.source or parcel.mass_kg is None:
        raise ValueError("Give the movable item an explicit mass and source support")
    patches = {"floor": draft.patches["floor"]}
    errors = {}
    checks: dict[str, dict[str, float]] = {}
    for name, e in plan.entities.items():
        initial = draft.patches.get(e.patch or "")
        if e.patch is not None and (initial is None or initial.kind == "floor"):
            raise ValueError(f"{name} needs a known patch or new corner tracks")
        if name in required and e.corners is None:
            raise ValueError(f"{name} needs reviewed corners for transfer")
        if e.corners is not None:
            top, errors[name] = _fit_top(draft, model, review.observations, e)
            seen = set()
            for image, marks in review.image_checks.items():
                pixels = draft.project(model.views[image], top.corners())
                for i, k in enumerate(e.corners):
                    if k not in marks:
                        continue
                    delta = float(np.linalg.norm(pixels[i] - marks[k]))
                    if not delta <= 4:
                        raise ValueError(f"{name} corner {k} misses {image} by {delta:.2f} px")
                    checks.setdefault(image, {})[k] = delta
                    seen.add(k)
            if seen != set(e.corners):
                raise ValueError(
                    f"Missing reserved corner checks for {name}: {sorted(set(e.corners) - seen)}"
                )
            patches[name] = top
        elif initial is not None:
            patches[name] = initial
        else:
            raise ValueError(f"{name} needs evidence")
        if (patches[name].kind == "vertical") != (e.wall_thickness_m is not None):
            raise ValueError(f"{name} needs a thickness only for a vertical face")
    level = draft.model_copy(update={"patches": patches})
    room = Room(
        plan=plan,
        survey=survey,
        draft=level,
        check_cameras={key: model.views[key] for key in draft.check_images},
        fit_errors_px=errors,
        check_errors_px=checks,
    )
    output.mkdir(parents=True, exist_ok=False)
    (output / "room.json").write_text(room.model_dump_json(indent=2))
    overlays(folder, model, level, output / "checks", checks=True)
    return room
