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


"""Compare an authored USD with photos through MuJoCo Filament RGB-D rendering."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Annotated, Any, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, model_validator
from scipy.optimize import least_squares
from typing_extensions import Self

from dimos.real2sim.scenes.diagnosis import Diagnosis, Findings, surface_colors
from dimos.real2sim.scenes.filament_camera import FilamentCameraRenderer, PinholeCamera
from dimos.real2sim.scenes.inspection import inspect_view, review_index, write_rgb
from dimos.real2sim.scenes.passage import PrimPath
from dimos.real2sim.scenes.response import CameraResponse, fit_response
from dimos.real2sim.scenes.usd_scene import editable_scene, scene_revision, scene_usd
from dimos.real2sim.survey.appearance import (
    Observation,
    Swatch,
    linear_rgb,
    sample_surfaces,
    texture,
)
from dimos.real2sim.survey.calibration import DepthSet, PhotoSet
from dimos.real2sim.survey.depth import compare_depth
from dimos.real2sim.survey.landmarks import CameraView
from dimos.real2sim.survey.lidar import project_returns, read_lidar, visible_returns
from dimos.real2sim.survey.stereo import stereo_depth, stereo_partner
from dimos.real2sim.survey.video import _frame_pixels, sha256
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.pxr import open_stage

RGB = NDArray[np.uint8]
Depth = NDArray[np.float32]


def rectify(bgr: RGB, view: CameraView) -> tuple[RGB, NDArray[np.bool_]]:
    """Remove radial distortion, excluding rays outside the captured image."""
    import cv2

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
    renderer: FilamentCameraRenderer
    lens: CameraView
    paths: tuple[str, ...]

    def _validate(self, view: CameraView) -> None:
        if (self.lens.width, self.lens.height, self.lens.intrinsics) != (
            view.width,
            view.height,
            view.intrinsics,
        ):
            raise ValueError("Unexpected camera calibration")

    def __call__(self, view: CameraView) -> tuple[RGB, Depth]:
        self._validate(view)
        return self.renderer.render(view.center, view.camera_from_world)

    def geom_ids(self, view: CameraView) -> NDArray[np.int32]:
        self._validate(view)
        return self.renderer.geom_ids(view.center, view.camera_from_world)


@contextmanager
def photo_camera(scene: UsdModel, lens: CameraView) -> Iterator[PhotoCamera]:
    """Render from calibrated optical poses against the authored USD at t=0."""
    f, x, y, _ = lens.intrinsics
    camera = PinholeCamera(width=lens.width, height=lens.height, fx=f, fy=f, cx=x, cy=y)
    renderer = FilamentCameraRenderer(frame_timeout=None)
    try:
        renderer.load(scene, camera)
        yield PhotoCamera(renderer, lens, renderer.paths)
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
    import cv2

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


def compare_revisions(
    output: Path, scenes: list[Path], reports: list[Comparison]
) -> dict[str, Any]:
    """Link the individual reviews, sharing the photograph and split across columns."""
    first = reports[0]
    revisions = []
    for path, report in zip(scenes, reports, strict=True):
        if (
            report["calibration_sha256"] != first["calibration_sha256"]
            or report["split"] != first["split"]
            or report["views"].keys() != first["views"].keys()
        ):
            raise ValueError("Compare revisions on the same calibration, split and views")
        revisions.append(
            {
                "file": path.name,
                "scene_revision": report["scene_revision"],
                "mean_rgb_mae": report["mean_rgb_mae"],
                "view_rgb_mae": {name: row["rgb_mae"] for name, row in report["views"].items()},
            }
        )
    summary = {
        "calibration_sha256": first["calibration_sha256"],
        "split": first["split"],
        "views": list(first["views"]),
        "revisions": revisions,
    }
    (output / "revisions.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    review_index(output, summary, template="revisions.html")
    return summary


def bake_surfaces(
    folder: Path, calibration: Path, usd: Path, plan: Path, output: Path
) -> dict[str, Any]:
    """Bake only from fit observations. Re-render visibility from the bound scene."""
    import cv2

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


class DiffusePair(BaseModel):
    """Two rectified rectangles on the same diffuse finish, in x0,y0,x1,y1 pixels."""

    model_config = ConfigDict(extra="forbid", frozen=True)
    image: str
    prim: PrimPath
    lit: tuple[int, int, int, int]
    shaded: tuple[int, int, int, int]

    def validate_regions(self, visible: NDArray[np.bool_]) -> None:
        height, width = visible.shape
        for x0, y0, x1, y1 in (self.lit, self.shaded):
            if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height):
                raise ValueError(f"Invalid rectangle in {self.image}")
            if not visible[y0:y1, x0:x1].all():
                raise ValueError(f"Choose visible regions inside {self.prim} in {self.image}")
        x0, y0, x1, y1 = self.lit
        left, top, right, bottom = self.shaded
        if max(x0, left) < min(x1, right) and max(y0, top) < min(y1, bottom):
            raise ValueError(f"Lit and shaded regions overlap in {self.image}")

    def medians(self, image: RGB) -> NDArray[np.float64]:
        return np.stack(
            [
                np.median(image[y0:y1, x0:x1], axis=(0, 1))
                for x0, y0, x1, y1 in (self.lit, self.shaded)
            ]
        )


class LightPlan(BaseModel):
    """Probe each group in isolation, relative to the input USD exposures."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    images: tuple[str, ...] = Field(min_length=2)
    groups: dict[str, tuple[str, ...]] = Field(min_length=1)
    probe_stops: float = Field(default=0, ge=0, le=4)
    max_change_stops: float = Field(gt=0, le=6)
    refinement_steps: int = Field(default=2, ge=0)
    diffuse_pairs: tuple[DiffusePair, ...] = ()
    camera_response: CameraResponse | None = None
    exposure_offsets: dict[str, float] = Field(default_factory=dict)

    @model_validator(mode="after")
    def distinct(self) -> Self:
        paths = [p for group in self.groups.values() for p in group]
        if (
            len(set(paths)) != len(paths)
            or not all(self.groups.values())
            or len(set(self.images)) != len(self.images)
        ):
            raise ValueError("Use distinct keyframes and nonempty disjoint light groups")
        if self.diffuse_pairs:
            if {pair.image for pair in self.diffuse_pairs} != set(self.images):
                raise ValueError("Provide diffuse pairs for exactly the planned images")
            if self.exposure_offsets and self.exposure_offsets.keys() != set(self.images):
                raise ValueError("Provide measured exposure offsets for every image")
        elif self.camera_response is not None or self.exposure_offsets:
            raise ValueError("Camera response and offsets require diffuse pairs")
        return self


def _expose(scene: UsdModel, plan: LightPlan, stops: list[float | None]) -> UsdModel:
    stage = open_stage(scene.usd, root=scene.asset_root)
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


def _reflectance_gains(
    observed: NDArray[np.float64], rendered: NDArray[np.float64]
) -> list[list[list[float]] | None]:
    """Estimate lit and shaded reflectance relative to the authored diffuse finish.

    Dividing by each patch's simulated radiance cancels its illumination if
    lighting is right. A single uniform finish then has the same gain in both
    patches. A clipped patch cannot provide that measurement.
    """
    return [
        (photo / simulated).tolist() if np.all((simulated > 0) & (simulated < 1)) else None
        for photo, simulated in zip(observed, rendered, strict=True)
    ]


def fit_lighting(
    folder: Path, calibration: Path, usd: Path, plan_path: Path, output: Path
) -> dict[str, Any]:
    """Estimate light powers, then score real rerenders because Sim2 tone maps RGB."""
    import cv2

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
    scene = editable_scene(usd.resolve())
    revision = scene_revision(scene.with_hashes())
    lens = photos.views[plan.images[0]]
    size = (min(lens.width, 256), max(1, round(min(lens.width, 256) * lens.height / lens.width)))
    sources = [
        rectify(_frame_pixels(folder, frames[name], photos.views[name]), photos.views[name])
        for name in plan.images
    ]
    by_image: dict[str, list[DiffusePair]] = {name: [] for name in plan.images}
    for pair in plan.diffuse_pairs:
        by_image[pair.image].append(pair)
    pairs = [pair for group in by_image.values() for pair in group]
    grid_masks = {
        name: cv2.resize(mask.astype(np.float32), size, interpolation=cv2.INTER_AREA) == 1
        for name, (_, mask) in zip(plan.images, sources, strict=True)
        if not pairs
    }

    def samples(name: str, rgb: RGB) -> NDArray[np.float64]:
        if pairs:
            return np.stack([p.medians(rgb) for p in by_image[name]]) / 255.0
        small = cv2.resize(rgb, size, interpolation=cv2.INTER_AREA)
        return np.asarray(small[grid_masks[name]] / 255.0, dtype=float)

    trials: list[dict[str, Any]] = []

    def capture(stops: list[float | None], purpose: str) -> NDArray[np.float64]:
        # Preserve the full-resolution, uncorrected score in either mode.
        # Only the lighting solver uses a smaller grid or the named patches.
        candidate = _expose(scene, plan, stops)
        frames_rgb = []
        errors = []
        with photo_camera(candidate, lens) as render:
            for name, (photo, mask) in zip(plan.images, sources, strict=True):
                rgb, _ = render(photos.views[name])
                errors.append(float(cv2.absdiff(rgb, photo)[mask].mean()))
                if pairs and not trials:
                    ids = render.geom_ids(photos.views[name])
                    for pair in by_image[name]:
                        if pair.prim not in render.paths:
                            raise ValueError(f"Unknown diffuse surface {pair.prim}")
                        pair.validate_regions(mask & (ids == render.paths.index(pair.prim)))
                frames_rgb.append(samples(name, rgb))
        trials.append(
            {
                "purpose": purpose,
                "delta_stops": stops,
                "rgb_mae": float(np.mean(errors)),
                "per_image_mae": dict(zip(plan.images, errors, strict=True)),
            }
        )
        return np.concatenate(frames_rgb)

    n = len(plan.groups)
    baseline = capture([0.0] * n, "baseline")
    target = np.concatenate(
        [samples(name, photo) for name, (photo, _) in zip(plan.images, sources, strict=True)]
    )
    metric = "rgb_mae"
    fit: slice | NDArray[np.bool_] = slice(None)
    if pairs:
        # Keep every fourth view out of both solves and candidate selection.
        check_images = plan.images[3::4]
        check = np.array([pair.image in check_images for pair in pairs], dtype=bool)
        fit = ~check
        offsets = np.array([plan.exposure_offsets.get(p.image, 0.0) for p in pairs])[:, None, None]
        if np.any((target == 0) | (target == 1) | (baseline == 0) | (baseline == 1)):
            raise ValueError("Choose diffuse patches with unclipped RGB medians")
        camera = plan.camera_response or fit_response(
            linear_rgb(baseline[fit]), target[fit], offsets[fit]
        )
        observed = camera.inverse(target, offsets)
        metric = "fit_pair_mae"
    else:
        observed = linear_rgb(target)

    def evaluate(rgb: NDArray[np.float64]) -> NDArray[np.float64]:
        if not pairs:
            return rgb
        linear = linear_rgb(rgb)
        predicted = camera.display(linear, offsets)
        error = 255 * np.abs(predicted - target)
        trial = trials[-1]
        trial[metric] = float(error[fit].mean())
        if check_images:
            trial["check_pair_mae"] = float(error[check].mean())
        trial["reflectance_gains"] = _reflectance_gains(observed, linear)
        return np.asarray(predicted[fit], dtype=float)

    def measure(stops: list[float | None], purpose: str) -> NDArray[np.float64]:
        return evaluate(capture(stops, purpose))

    baseline = evaluate(baseline)
    fixed = linear_rgb(capture([None] * n, "fixed")[fit])
    bases = []
    for index, group in enumerate(plan.groups):
        single: list[float | None] = [None] * n
        single[index] = plan.probe_stops
        isolated = linear_rgb(capture(single, group)[fit])
        bases.append((isolated - fixed) / (2**plan.probe_stops))
    predicted, estimate = solve_powers(fixed, np.stack(bases), observed[fit], plan.max_change_stops)
    current = measure(predicted.tolist(), "joint fit")
    best = min((trials[0], trials[-1]), key=lambda trial: trial[metric])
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
        updated = _power_step(
            current,
            target[fit],
            np.stack(slopes),
            stops,
            plan.max_change_stops,
        )
        proposal = measure(updated.tolist(), f"refinement {iteration + 1}")
        if trials[-1][metric] >= best[metric]:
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
        "fit_grid": None if pairs else size,
        "solver": estimate,
        "trials": trials,
        "selected": best,
    }
    if pairs:
        report.update(
            camera_response=camera.model_dump(mode="json"),
            exposure_offsets=plan.exposure_offsets,
            diffuse_pairs=[pair.model_dump(mode="json") for pair in pairs],
            check_images=list(check_images),
        )
    text = json.dumps(report, indent=2, allow_nan=False)
    with output.open("x") as stream:
        stream.write(selected.usd)
    with receipt.open("x") as stream:
        stream.write(text + "\n")
    return report
