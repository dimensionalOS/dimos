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

"""Bounded planar pose proposals for a rigid object on a known horizontal support."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from dimos.perception.survey.calibration import PhotoSet
from dimos.perception.survey.landmarks import CameraView, Name, Pixel, Vec3
from dimos.perception.survey.planes import Digest
from dimos.perception.survey.video import sha256
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.scene import scene_usd
from dimos.utils.usd_utils.pxr import load_pxr


class LandmarkTrack(BaseModel):
    """Object-frame location in metres and the same feature marked in raw capture pixels."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    local_m: Vec3
    pixels: dict[str, Pixel] = Field(min_length=2)


class PosePlan(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    scene_revision: Digest
    calibration_sha256: Digest
    prim: str = Field(pattern=r"^/[A-Za-z_]\w*/[A-Za-z_]\w*$")
    tracks: dict[Name, LandmarkTrack] = Field(min_length=3)
    max_shift_m: float = Field(gt=0)
    max_yaw_deg: float = Field(gt=0, lt=180)


def _fit(
    plan: PosePlan, fit: dict[str, CameraView], origin: NDArray[np.float64], rotation: Rotation
) -> tuple[NDArray[np.float64], Rotation, dict[str, Any]]:
    """Optimize X, Y and yaw. Neither height nor the observed camera poses can move."""
    points = np.array([t.local_m for t in plan.tracks.values()])
    if np.linalg.matrix_rank(points - points.mean(axis=0)) < 2:
        raise ValueError("Use three non-collinear object landmarks")
    observations = []
    for key, track in plan.tracks.items():
        if not track.pixels.keys() <= fit.keys():
            raise ValueError("Only fit images may constrain a pose")
        centers = np.array([fit[n].center for n in track.pixels])
        if np.linalg.norm(np.ptp(centers, axis=0)) < 1e-4:
            raise ValueError("Each landmark needs distinct viewpoints")
        for name, (u, v) in track.pixels.items():
            view = fit[name]
            if not (0 <= u < view.width and 0 <= v < view.height):
                raise ValueError(f"{name} mark outside the original image")
            observations.append((key, name, view, rotation.apply(track.local_m), np.array([u, v])))

    def residual(x: NDArray[np.float64]) -> NDArray[np.float64]:
        yaw = Rotation.from_rotvec([0, 0, x[2]])
        position = origin + np.array([x[0], x[1], 0])
        return np.concatenate(
            [
                view.project(position + yaw.apply(offset)) - pixel
                for _, _, view, offset, pixel in observations
            ]
        )

    bounds = np.array([plan.max_shift_m, plan.max_shift_m, np.deg2rad(plan.max_yaw_deg)])
    start = np.zeros(3)
    solved = least_squares(residual, start, bounds=(-bounds, bounds), loss="soft_l1", f_scale=2.0)
    if not solved.success or np.linalg.matrix_rank(solved.jac) < 3:
        raise ValueError("Underconstrained pose or solver failed")
    dx, dy, angle = solved.x
    if np.hypot(dx, dy) >= plan.max_shift_m or np.any(solved.active_mask):
        raise ValueError("Pose exceeds or saturates a review bound")
    initial = np.linalg.norm(residual(start).reshape(-1, 2), axis=1)
    final = np.linalg.norm(residual(solved.x).reshape(-1, 2), axis=1)
    if np.mean(final) >= np.mean(initial):
        raise ValueError("No improvement in mean reprojection error")
    stats = dict(
        shift_xy_m=[dx, dy],
        yaw_delta_deg=float(np.rad2deg(angle)),
        before_px=float(initial.mean()),
        after_px=float(final.mean()),
        residuals=[
            dict(landmark=item[0], image=item[1], before_px=a, after_px=b)
            for item, a, b in zip(observations, initial, final, strict=True)
        ],
    )
    return origin + np.array([dx, dy, 0]), Rotation.from_rotvec([0, 0, angle]) * rotation, stats


def propose_pose(
    folder: Path, calibration: Path, usd: Path, plan_path: Path, output: Path
) -> dict[str, Any]:
    """Write a separate candidate with a SHA-bound record. Recheck contacts before adoption."""
    record = output.with_suffix(".pose.json")
    if output.suffix != ".usda" or output.parent.resolve() != usd.parent.resolve():
        raise ValueError("Choose a sibling .usda to preserve asset paths")
    if output.exists() or record.exists():
        raise FileExistsError("Choose a fresh pose candidate")
    digest = sha256(plan_path)
    plan = PosePlan.model_validate_json(plan_path.read_bytes())
    photos = PhotoSet.load(folder, calibration)
    frames = photos.frames(folder)
    for name in {image for track in plan.tracks.values() for image in track.pixels}:
        if name not in photos.fit:
            raise ValueError("Only fit images may constrain a pose")
        if sha256(folder / "images" / name) != frames[name].sha256:
            raise ValueError("Source image has changed")
    source = scene_usd(usd.resolve())
    if (
        scene_revision(source.with_hashes()) != plan.scene_revision
        or sha256(calibration) != plan.calibration_sha256
    ):
        raise ValueError("Plan does not match the scene or camera revision")
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    if not stage.GetRootLayer().ImportFromString(source.usd):
        raise ValueError("Unreadable scene")
    geom = pxr.UsdGeom
    root = stage.GetDefaultPrim()
    prim = stage.GetPrimAtPath(plan.prim)
    if (
        not prim
        or not prim.IsA(geom.Xform)
        or prim.GetParent() != root
        or not root.IsA(geom.Xform)
        or geom.Xformable(root).GetOrderedXformOps()
        or geom.GetStageUpAxis(stage) != "Z"
        or geom.GetStageMetersPerUnit(stage) != 1
    ):
        raise ValueError("Expected a direct child Xform of an identity root in a Z-up metre scene")
    ops = geom.Xformable(prim).GetOrderedXformOps()
    order = [op.GetOpName() for op in ops]
    if order not in (
        ["xformOp:translate", "xformOp:orient"],
        ["xformOp:translate", "xformOp:rotateZ"],
    ) or any(op.GetNumTimeSamples() or op.IsInverseOp() or op.Get() is None for op in ops):
        raise ValueError("Expected static translate followed by orient or rotateZ")
    t, q = (op.Get() for op in ops)
    planar = order[1] == "xformOp:rotateZ"
    rot = (
        Rotation.from_euler("z", q, degrees=True)
        if planar
        else Rotation.from_quat([*q.GetImaginary(), q.GetReal()])
    )
    pos, orientation, report = _fit(
        plan, {name: photos.views[name] for name in photos.fit}, np.asarray(t, dtype=float), rot
    )
    x, y, z, w = orientation.as_quat()
    ops[0].Set(type(t)(*pos))
    ops[1].Set(q + report["yaw_delta_deg"] if planar else type(q)(w, x, y, z))
    candidate = UsdModel.from_layer(stage.GetRootLayer().ExportToString(), output.resolve())
    report.update(
        prim=plan.prim,
        input_revision=plan.scene_revision,
        calibration_sha256=plan.calibration_sha256,
        plan_sha256=digest,
        scene_revision=scene_revision(candidate.with_hashes()),
        status="proposal only, support and contacts unverified",
    )
    if (
        sha256(plan_path) != digest
        or sha256(calibration) != plan.calibration_sha256
        or scene_revision(scene_usd(usd.resolve()).with_hashes()) != plan.scene_revision
    ):
        raise ValueError("Pose inputs changed during fitting")
    with output.open("x") as stream:
        stream.write(candidate.usd)
    with record.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
    return report
