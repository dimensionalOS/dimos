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


"""Compare an authored USD with photos through Sim2's normal RGB-D camera."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Annotated, Any, Literal

import cv2
import mujoco
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, model_validator
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.perception.survey.appearance import (
    Observation,
    Swatch,
    linear_rgb,
    sample_surfaces,
    texture,
)
from dimos.perception.survey.calibration import DepthSet, PhotoSet
from dimos.perception.survey.depth import compare_depth
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.lidar import project_returns, read_lidar, visible_returns
from dimos.perception.survey.stereo import stereo_depth, stereo_partner
from dimos.perception.survey.video import _frame_pixels, sha256
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.mujoco import build_scene
from dimos.sim2.scene import scene_usd
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.state import BODY_WIDTH
from dimos.simulation.scenes.diagnosis import Diagnosis, Findings, surface_colors
from dimos.simulation.scenes.inspection import inspect_view, review_index, write_rgb
from dimos.simulation.scenes.passage import PrimPath
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.pxr import load_pxr

RGB = NDArray[np.uint8]
Depth = NDArray[np.float32]


def rectify(bgr: RGB, view: CameraView) -> tuple[RGB, NDArray[np.bool_]]:
    """Remove radial distortion, excluding rays outside the captured image."""
    f, x, y, k = view.intrinsics
    # Pixel centres in the capture are half-integers. OpenCV uses integers.
    lens = np.array([[f, 0, x - 0.5], [0, f, y - 0.5], [0, 0, 1.0]])
    u, v = cv2.initUndistortRectifyMap(
        lens, np.array([k, 0.0, 0.0, 0.0]), None, lens, (view.width, view.height), cv2.CV_32FC1
    )
    valid = (u >= 0) & (v >= 0) & (u <= view.width - 1) & (v <= view.height - 1)
    return np.asarray(
        cv2.remap(bgr, u, v, cv2.INTER_LINEAR)[:, :, ::-1].copy(), dtype=np.uint8
    ), np.asarray(valid, dtype=bool)


def difference(photo: RGB, render: RGB, depth: Depth, valid: NDArray[np.bool_]) -> dict[str, float]:
    """Score the entire photograph, including holes in the authored model."""
    if (
        photo.shape != render.shape
        or photo.shape != (*valid.shape, 3)
        or depth.shape != valid.shape
        or not valid.any()
    ):
        raise ValueError("Expected matching RGB, depth and nonempty photo mask")
    delta = render[valid].astype(float) - photo[valid]
    seen = np.isfinite(depth) & (depth > 0)
    return {
        "rgb_mae": float(np.abs(delta).mean()),
        "signed_bias": float(delta.mean()),
        "rgb_p95": float(np.percentile(np.abs(delta), 95)),
        "no_return_fraction": float(1 - seen[valid].mean()),
    }


@dataclass(frozen=True)
class PhotoCamera:
    renderer: MujocoRenderer
    frame: str
    pose: Callable[[CameraView], WorldState]
    paths: tuple[str, ...]

    def __call__(self, view: CameraView) -> tuple[RGB, Depth]:
        return self.renderer.render(self.pose(view), (self.frame,))[self.frame]

    def geom_ids(self, view: CameraView) -> NDArray[np.int32]:
        return self.renderer.geom_ids(self.pose(view), self.frame)


@contextmanager
def photo_camera(scene: UsdModel, lens: CameraView) -> Iterator[PhotoCamera]:
    """Mount a free optical frame in a private copy. Preserve authored poses at t=0."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    root = str(scene.source_path.parent) if scene.source_path else ""
    if not stage.GetRootLayer().ImportFromString(resolve_usd_assets(scene.usd, root)):
        raise ValueError("Invalid USD scene")
    path = stage.GetDefaultPrim().GetPath().AppendChild("survey_optical")
    if stage.GetPrimAtPath(path):
        raise ValueError("Scene already contains a survey_optical frame")
    body = pxr.UsdGeom.Xform.Define(stage, path).GetPrim()
    pxr.UsdPhysics.RigidBodyAPI.Apply(body)
    # A rigid body needs geometry in the native USD importer. Keep it behind the lens.
    marker = pxr.UsdGeom.Cube.Define(stage, path.AppendChild("housing"))
    marker.CreateSizeAttr(0.001)
    marker.AddTranslateOp().Set((0, 0, -0.01))
    pxr.UsdPhysics.CollisionAPI.Apply(marker.GetPrim())
    model = UsdModel.from_layer(stage.GetRootLayer().ExportToString())
    m = build_scene(model, kinematic=True).compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    names = [m.body(i).name for i in range(1, m.nbody)]
    count = len(names)
    rows = np.zeros((count, BODY_WIDTH))
    rows[:, :3] = d.xpos[1:]
    rows[:, 3:7] = d.xquat[1:, [1, 2, 3, 0]]
    name = str(path).lstrip("/")
    idx = names.index(name)
    sample = WorldState(
        model_revision=scene_revision(model),
        body_ids=names,
        body_ids_length=count,
        body_values_length=rows.size,
    )
    f, x, y, _ = lens.intrinsics
    camera = CameraConfig(
        frame_id=name, width=lens.width, height=lens.height, fx=f, fy=f, cx=x, cy=y
    )
    # Offline views can take longer than a live frame, especially on software Vulkan.
    renderer = MujocoRenderer(frame_timeout=None)

    def pose(view: CameraView) -> WorldState:
        if (lens.width, lens.height, lens.intrinsics) != (view.width, view.height, view.intrinsics):
            raise ValueError("Unexpected camera calibration")
        rows[idx, :3] = view.center
        rows[idx, 3:7] = Rotation.from_matrix(np.asarray(view.camera_from_world).T).as_quat()
        sample.body_values = rows.ravel().tolist()
        return sample

    try:
        renderer.load(model, (camera,))
        yield PhotoCamera(renderer, name, pose, ("", *(m.geom(i).name for i in range(m.ngeom))))
    finally:
        renderer.close()


class Comparison(Findings):
    """JSON fields written to scores.json. Distances are in metres, RGB in counts out of 255."""

    scene_revision: str
    calibration_sha256: str
    split: Literal["fit", "check"]
    views: dict[str, dict[str, Any]]
    mean_rgb_mae: float
    depth_source: dict[str, Any] | None
    tolerance_m: float
    review_order: list[str]


def compare_photos(
    folder: Path,
    calibration: Path,
    usd: Path,
    output: Path,
    *,
    check: bool = False,
    stereo: bool = False,
    depth_set: Path | None = None,
    lidar: Path | None = None,
    visibility: tuple[int, float] | None = None,
    supports: Path | None = None,
    tolerance_m: float = 0.05,
) -> Comparison:
    """Score only the chosen split and keep the original raster for every diagnostic."""
    if (
        not 0 < tolerance_m < float("inf")
        or sum([depth_set is not None, stereo, lidar is not None]) > 1
    ):
        raise ValueError("Choose one reference source and a positive finite tolerance")
    if visibility and not lidar:
        raise ValueError("A visibility window requires a multi-view LiDAR scan")
    digest = sha256(calibration)
    photos = PhotoSet.load(folder, calibration)
    frames = photos.frames(folder)
    names = photos.check if check else photos.fit
    split: Literal["fit", "check"] = "check" if check else "fit"
    if not names:
        raise ValueError("No views in this split. Register reserved views independently.")
    reference_set = None
    points = None
    if lidar is not None:
        points, _ = read_lidar(lidar)
        reference_set = DepthSet(
            calibration_sha256=digest,
            split=split,
            kind="sensor",
            source=f"Projected LiDAR, SHA256 {sha256(lidar)}"
            + (
                f", visibility radius {visibility[0]} px and depth step {visibility[1]} m"
                if visibility
                else ""
            ),
            axial_metres={},
        )
    elif depth_set is not None:
        reference_set = DepthSet.model_validate_json(depth_set.read_bytes())
        if (
            reference_set.calibration_sha256 != digest
            or reference_set.split != split
            or not reference_set.axial_metres.keys() <= set(names)
        ):
            raise ValueError("Depth source has a different calibration, split or frame list")
    elif stereo:
        reference_set = DepthSet(
            calibration_sha256=digest,
            split=split,
            kind="stereo",
            source=f"OpenCV {cv2.__version__} SGBM on fit partners, estimated from photos",
            axial_metres={},
        )
    scene = scene_usd(usd.resolve())
    revision = scene_revision(scene.with_hashes())
    results: dict[str, Any] = {}
    output.mkdir(parents=True, exist_ok=False)
    fit = {name: photos.views[name] for name in photos.fit}
    hashes: dict[str, str] = {}
    intended = (
        TypeAdapter(dict[PrimPath, PrimPath | None]).validate_json(supports.read_bytes())
        if supports is not None
        else {}
    )
    with photo_camera(scene, photos.views[names[0]]) as render:
        diagnosis = Diagnosis(scene, render.paths, intended)
        for name in names:
            view = photos.views[name]
            bgr = _frame_pixels(folder, frames[name], view)
            photo, valid = rectify(bgr, view)
            rgb, depth = render(view)
            row: dict[str, Any] = dict(difference(photo, rgb, depth, valid))
            row["size_wh"] = [view.width, view.height]
            reference = None
            if points is not None:
                reference = project_returns(view, points)
                reference[~valid] = 0
                if visibility:
                    measured = int(np.count_nonzero(reference))
                    if np.any((reference > 0) & (depth > 0)):
                        row["raw_projection"] = compare_depth(
                            reference, depth, valid, tolerance_m=tolerance_m
                        ).model_dump()
                    reference = visible_returns(reference, *visibility)
                    row["ambiguous_rays"] = measured - int(np.count_nonzero(reference))
                path = output / f"{name}.reference.npy"
                np.save(path, reference)
                hashes[name] = sha256(path)
            elif stereo:
                partner = stereo_partner(view, fit)
                if partner is not None:
                    row["partner"] = partner
                    reference = stereo_depth(
                        view,
                        fit[partner],
                        bgr,
                        _frame_pixels(folder, frames[partner], fit[partner]),
                    )
                    reference[~valid] = 0
                    path = output / f"{name}.reference.npy"
                    np.save(path, reference)
                    hashes[name] = sha256(path)
                else:
                    row["depth_status"] = "no suitable stereo partner"
            elif depth_set is not None and reference_set is not None:
                if name in reference_set.axial_metres:
                    reference = reference_set.read(depth_set.parent, name, view)
                else:
                    row["depth_status"] = "no reference for this frame"
            overlay, region = inspect_view(photo, rgb, depth, valid, reference, tolerance_m)
            ids = render.geom_ids(view)
            row["surface_colors"] = surface_colors(ids, photo, rgb, valid)
            diagnosis.record(
                output,
                name,
                view,
                ids,
                photo,
                rgb,
                depth,
                valid,
                reference,
                tolerance_m,
                overlay,
            )
            row.update(region)
            results[name] = row
            delta = np.asarray(cv2.absdiff(photo, rgb), dtype=np.uint8)
            delta[~valid] = 0
            for key, im in (("photo", photo), ("sim", rgb), ("error", delta), ("overlay", overlay)):
                write_rgb(output / f"{name}.{key}.png", im)
            np.save(output / f"{name}.depth.npy", depth)
    if (
        revision != scene_revision(scene_usd(usd.resolve()).with_hashes())
        or sha256(calibration) != digest
    ):
        raise ValueError("Scene or calibration changed during review")
    if (stereo or lidar is not None) and reference_set is not None:
        reference_set = reference_set.model_copy(update={"axial_metres": hashes})
        (output / "references.json").write_text(reference_set.model_dump_json(indent=2) + "\n")
    report: Comparison = {
        "scene_revision": revision,
        "calibration_sha256": digest,
        "split": split,
        "views": results,
        **diagnosis.report(photos.views),
        "mean_rgb_mae": float(np.mean([row["rgb_mae"] for row in results.values()])),
        "depth_source": reference_set.model_dump() if reference_set else None,
        "tolerance_m": tolerance_m,
        "review_order": sorted(
            names, key=lambda name: results[name].get("region", {}).get("rgb_mae", -1), reverse=True
        ),
    }
    review_index(output, report)
    (output / "scores.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def bake_surfaces(
    folder: Path, calibration: Path, usd: Path, plan: Path, output: Path
) -> dict[str, Any]:
    """Bake only from fit observations. Re-render visibility from the bound scene."""
    photos = PhotoSet.load(folder, calibration)
    frames = photos.frames(folder)
    swatches = TypeAdapter(
        dict[Annotated[str, Field(pattern=r"^[a-zA-Z0-9_-]+$")], Swatch]
    ).validate_json(plan.read_bytes())
    sources = {name for surface in swatches.values() for name in surface.images}
    if not sources or sources - set(photos.fit):
        raise ValueError("Swatches must reference fit frames only")
    scene = scene_usd(usd.resolve())
    revision = scene_revision(scene.with_hashes())
    results: dict[str, Any] = {}
    output.mkdir(parents=True, exist_ok=False)
    with photo_camera(scene, photos.views[photos.fit[0]]) as render:

        def observe(name: str) -> Observation:
            view = photos.views[name]
            photo, valid = rectify(_frame_pixels(folder, frames[name], view), view)
            _, depth = render(view)
            return view, photo, valid, depth

        for key, samples in sample_surfaces(swatches, observe):
            image, mask, results[key] = texture(swatches[key], samples)
            if not cv2.imwrite(str(output / f"{key}.png"), image[:, :, ::-1]) or not cv2.imwrite(
                str(output / f"{key}.observed.png"), mask
            ):
                raise OSError("Unable to write surface texture")
            results[key]["sha256"] = sha256(output / f"{key}.png")
    if revision != scene_revision(scene_usd(usd.resolve()).with_hashes()):
        raise ValueError("Scene changed during baking")
    report = {
        "scene_revision": revision,
        "calibration_sha256": sha256(calibration),
        "plan_sha256": sha256(plan),
        "surfaces": results,
    }
    (output / "materials.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


class LightPlan(BaseModel):
    """Probe each group in isolation, relative to the input USD exposures."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    images: tuple[str, ...] = Field(min_length=2)
    groups: dict[str, tuple[str, ...]] = Field(min_length=1)
    probe_stops: float = Field(default=0, ge=0, le=4)
    max_change_stops: float = Field(gt=0, le=6)
    refinement_steps: int = Field(default=2, ge=0)

    @model_validator(mode="after")
    def distinct(self) -> Self:
        paths = [p for group in self.groups.values() for p in group]
        if (
            len(set(paths)) != len(paths)
            or not all(self.groups.values())
            or len(set(self.images)) != len(self.images)
        ):
            raise ValueError("Use distinct keyframes and nonempty disjoint light groups")
        return self


def _expose(scene: UsdModel, plan: LightPlan, stops: list[float | None]) -> UsdModel:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    if not stage.GetRootLayer().ImportFromString(scene.usd):
        raise ValueError("Expected a text USD layer")
    for group, offset in zip(plan.groups.values(), stops, strict=True):
        for path in group:
            prim = stage.GetPrimAtPath(path)
            if not prim or prim.GetTypeName() not in (
                "SphereLight",
                "DistantLight",
                "RectLight",
                "DiskLight",
            ):
                raise ValueError(f"Expected a direct light in this layer at {path}")
            attr = prim.GetAttribute("inputs:exposure")
            if attr.GetNumTimeSamples():
                raise ValueError(f"Animated exposure at {path}")
            if offset is None:
                prim.GetAttribute("inputs:intensity").Set(0.0)
            else:
                attr.Set(float(attr.Get()) + offset)
    return UsdModel.from_layer(stage.GetRootLayer().ExportToString(), scene.source_path)


def solve_powers(
    fixed: NDArray[np.float64],
    bases: NDArray[np.float64],
    target: NDArray[np.float64],
    max_change_stops: float,
) -> tuple[NDArray[np.float64], dict[str, Any]]:
    """Fit all powers together in linear light with a robust loss and a small log-power prior."""
    matrix = bases.reshape(len(bases), -1).T
    signal = (target - fixed).ravel()
    if not len(signal):
        raise ValueError("No valid light observations")

    def residual(stops: NDArray[np.float64]) -> NDArray[np.float64]:
        return np.concatenate((matrix @ np.exp2(stops) - signal, 0.01 * stops))

    def jacobian(stops: NDArray[np.float64]) -> NDArray[np.float64]:
        return np.vstack([matrix * (np.log(2) * np.exp2(stops)), 0.01 * np.eye(len(stops))])

    fitted = least_squares(
        residual,
        np.zeros(len(bases)),
        jac=jacobian,
        loss="soft_l1",
        f_scale=0.03,
        bounds=(-max_change_stops, max_change_stops),
    )
    return fitted.x, {
        "rank": int(np.linalg.matrix_rank(matrix)),
        "groups": len(bases),
        "delta_stops": fitted.x.tolist(),
        "cost": float(fitted.cost),
        "converged": bool(fitted.success),
    }


def _power_step(
    current: NDArray[np.float64],
    target: NDArray[np.float64],
    derivative: NDArray[np.float64],
    stops: NDArray[np.float64],
    limit: float,
) -> NDArray[np.float64]:
    """Local robust fit in the rendered colour space, jointly for all groups."""
    design = derivative.reshape(len(stops), -1).T
    residual = (current - target).ravel()
    step = least_squares(
        lambda values: residual + design @ (values - stops),
        stops,
        jac=lambda _: design.copy(),
        bounds=(-limit, limit),
        loss="soft_l1",
        f_scale=0.03,
    )
    return np.asarray(step.x, dtype=float)


def fit_lighting(
    folder: Path, calibration: Path, usd: Path, plan_path: Path, output: Path
) -> dict[str, Any]:
    """Estimate light powers, then score real rerenders because Sim2 tone maps RGB."""
    if output.suffix != ".usda" or output.parent.resolve() != usd.parent.resolve():
        raise ValueError("Write a sibling .usda to preserve relative texture paths")
    receipt = output.with_suffix(".lights.json")
    if output.exists() or receipt.exists():
        raise FileExistsError("Choose a fresh lighting revision")
    photos = PhotoSet.load(folder, calibration)
    frames = photos.frames(folder)
    plan = LightPlan.model_validate_json(plan_path.read_bytes())
    if set(plan.images) - set(photos.fit):
        raise ValueError("Light fitting must use fit images only")
    scene = scene_usd(usd.resolve())
    revision = scene_revision(scene.with_hashes())
    lens = photos.views[plan.images[0]]
    size = (min(lens.width, 256), max(1, round(min(lens.width, 256) * lens.height / lens.width)))
    sources = [
        rectify(_frame_pixels(folder, frames[name], photos.views[name]), photos.views[name])
        for name in plan.images
    ]
    targets = np.stack(
        [cv2.resize(photo, size, interpolation=cv2.INTER_AREA) for photo, _ in sources]
    )
    valid = np.stack(
        [
            cv2.resize(mask.astype(np.float32), size, interpolation=cv2.INTER_AREA) == 1
            for _, mask in sources
        ]
    )
    trials: list[dict[str, Any]] = []

    def measure(stops: list[float | None], purpose: str) -> NDArray[np.float64]:
        # Render at the actual camera size. Only the linear least squares system
        # uses a smaller quadrature grid. Grade the full-resolution source rays.
        candidate = _expose(scene, plan, stops)
        frames_rgb = []
        errors = []
        with photo_camera(candidate, lens) as render:
            for name, (photo, mask) in zip(plan.images, sources, strict=True):
                rgb, _ = render(photos.views[name])
                errors.append(float(cv2.absdiff(rgb, photo)[mask].mean()))
                frames_rgb.append(cv2.resize(rgb, size, interpolation=cv2.INTER_AREA))
        trials.append(
            {
                "purpose": purpose,
                "delta_stops": stops,
                "rgb_mae": float(np.mean(errors)),
                "per_image_mae": dict(zip(plan.images, errors, strict=True)),
            }
        )
        return np.asarray(np.stack(frames_rgb)[valid] / 255.0, dtype=float)

    n = len(plan.groups)
    target = np.asarray(targets[valid] / 255.0, dtype=float)
    baseline = measure([0.0] * n, "baseline")
    fixed = linear_rgb(measure([None] * n, "fixed"))
    bases = []
    for index, group in enumerate(plan.groups):
        single: list[float | None] = [None] * n
        single[index] = plan.probe_stops
        bases.append((linear_rgb(measure(single, group)) - fixed) / (2**plan.probe_stops))
    predicted, estimate = solve_powers(
        fixed, np.stack(bases), linear_rgb(target), plan.max_change_stops
    )
    current = measure(predicted.tolist(), "joint fit")
    best = min((trials[0], trials[-1]), key=lambda trial: trial["rgb_mae"])
    if best is trials[0]:
        current = baseline

    # A sum of isolated light contributions is only exact for a linear
    # renderer. Measure the actual response around the combined solution.
    # Probes are kept in the receipt but only complete proposals can win.
    for iteration in range(plan.refinement_steps):
        stops = np.asarray(best["delta_stops"], dtype=float)
        slopes = []
        for i, group in enumerate(plan.groups):
            step = min(0.5, plan.max_change_stops) * (-1 if stops[i] > 0 else 1)
            offset = stops.copy()
            offset[i] += step
            probe = measure(offset.tolist(), f"response {iteration + 1} {group}")
            slopes.append((probe - current) / step)
        updated = _power_step(current, target, np.stack(slopes), stops, plan.max_change_stops)
        proposal = measure(updated.tolist(), f"refinement {iteration + 1}")
        if trials[-1]["rgb_mae"] >= best["rgb_mae"]:
            break
        best, current = trials[-1], proposal
    if revision != scene_revision(scene_usd(usd.resolve()).with_hashes()):
        raise ValueError("Scene changed during fitting")
    selected = _expose(scene, plan, best["delta_stops"])
    report = {
        "input_revision": revision,
        "scene_revision": scene_revision(selected.with_hashes()),
        "plan_sha256": sha256(plan_path),
        "calibration_sha256": sha256(calibration),
        "groups": list(plan.groups),
        "size": [lens.width, lens.height],
        "fit_grid": size,
        "solver": estimate,
        "trials": trials,
        "selected": best,
    }
    text = json.dumps(report, indent=2, allow_nan=False)
    with output.open("x") as stream:
        stream.write(selected.usd)
    with receipt.open("x") as stream:
        stream.write(text + "\n")
    return report
