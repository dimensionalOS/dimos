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
from importlib import import_module
import json
from pathlib import Path
from typing import Annotated, Any, Literal

import cv2
import mujoco
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, model_validator
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.perception.survey.appearance import Swatch, sample_surface, texture
from dimos.perception.survey.calibration import DepthSet, PhotoSet
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.stereo import stereo_depth, stereo_partner
from dimos.perception.survey.video import _frame_pixels, sha256
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.mujoco import build_scene
from dimos.sim2.scene import scene_usd
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.state import BODY_WIDTH
from dimos.simulation.scenes.inspection import inspect_view, review_index, write_rgb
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


@contextmanager
def photo_camera(
    scene: UsdModel, lens: CameraView
) -> Iterator[Callable[[CameraView], tuple[RGB, Depth]]]:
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
    renderer = MujocoRenderer()

    def render(view: CameraView) -> tuple[RGB, Depth]:
        if (lens.width, lens.height, lens.intrinsics) != (view.width, view.height, view.intrinsics):
            raise ValueError("Unexpected camera calibration")
        rows[idx, :3] = view.center
        rows[idx, 3:7] = Rotation.from_matrix(np.asarray(view.camera_from_world).T).as_quat()
        sample.body_values = rows.ravel().tolist()
        return renderer.render(sample, (name,))[name]

    try:
        renderer.load(model, (camera,))
        yield render
    finally:
        renderer.close()


def compare_photos(
    folder: Path,
    calibration: Path,
    usd: Path,
    output: Path,
    *,
    check: bool = False,
    stereo: bool = False,
    depth_set: Path | None = None,
    tolerance_m: float = 0.05,
) -> dict[str, Any]:
    """Score only the chosen split and keep the original raster for every diagnostic."""
    if not 0 < tolerance_m < float("inf") or (depth_set is not None and stereo):
        raise ValueError("Choose one reference source and a positive finite tolerance")
    digest = sha256(calibration)
    photos = PhotoSet.load(folder, calibration)
    frames = photos.frames(folder)
    names = photos.check if check else photos.fit
    split: Literal["fit", "check"] = "check" if check else "fit"
    if not names:
        raise ValueError("No views in this split. Register reserved views independently.")
    reference_set = None
    if depth_set is not None:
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
    with photo_camera(scene, photos.views[names[0]]) as render:
        for name in names:
            view = photos.views[name]
            bgr = _frame_pixels(folder, frames[name], view)
            photo, valid = rectify(bgr, view)
            rgb, depth = render(view)
            row: dict[str, Any] = dict(difference(photo, rgb, depth, valid))
            row["size_wh"] = [view.width, view.height]
            reference = None
            if stereo:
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
    if stereo and reference_set is not None:
        reference_set = reference_set.model_copy(update={"axial_metres": hashes})
        (output / "references.json").write_text(reference_set.model_dump_json(indent=2) + "\n")
    report = {
        "scene_revision": revision,
        "calibration_sha256": digest,
        "split": split,
        "views": results,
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
        for key, swatch in swatches.items():
            samples = []
            for name in swatch.images:
                view = photos.views[name]
                photo, valid = rectify(_frame_pixels(folder, frames[name], view), view)
                _, depth = render(view)
                samples.append(sample_surface(swatch, view, photo, valid, depth))
            image, mask, results[key] = texture(swatch, samples)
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
    probe_stops: float = Field(gt=0, le=4)
    max_change_stops: float = Field(gt=0, le=6)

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


def _expose(scene: UsdModel, plan: LightPlan, stops: NDArray[np.float64]) -> UsdModel:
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
            attr.Set(float(attr.Get()) + float(offset))
    return UsdModel.from_layer(stage.GetRootLayer().ExportToString(), scene.source_path)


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
    delight = import_module("aha3d.appearance.delight")
    solver = import_module("aha3d.video_input.appearance_fit")
    scene = scene_usd(usd.resolve())
    revision = scene_revision(scene.with_hashes())
    lens = photos.views[plan.images[0]]
    size = (min(lens.width, 256), max(1, round(min(lens.width, 256) * lens.height / lens.width)))
    sources = []
    masks = []
    for name in plan.images:
        photo, valid = rectify(
            _frame_pixels(folder, frames[name], photos.views[name]), photos.views[name]
        )
        sources.append(cv2.resize(photo, size, interpolation=cv2.INTER_AREA))
        masks.append(
            cv2.resize(valid.astype(np.float32), size, interpolation=cv2.INTER_AREA) > 0.999
        )
    target = np.stack(sources) / 255
    valid_px = np.stack(masks)
    trials: list[dict[str, Any]] = []

    def measure(stops: NDArray[np.float64]) -> NDArray[np.float64]:
        candidate = _expose(scene, plan, stops)
        frames_rgb = []
        with photo_camera(candidate, lens) as render:
            for name in plan.images:
                rgb, _ = render(photos.views[name])
                frames_rgb.append(cv2.resize(rgb, size, interpolation=cv2.INTER_AREA))
        pixels = np.stack(frames_rgb) / 255
        error = float(255 * np.abs(pixels - target)[valid_px].mean())
        trials.append({"delta_stops": stops.tolist(), "rgb_mae": error})
        return np.asarray(delight.srgb_to_linear(pixels), dtype=float)

    n = len(plan.groups)
    fixed = measure(np.zeros(n))
    basis = [measure(row * plan.probe_stops) - fixed for row in np.eye(n)]
    weights, estimate = solver.stacked_light_fit(
        [
            dict(
                fixed=fixed[j],
                bases=[b[j] for b in basis],
                source_srgb=image,
                source_linear=delight.srgb_to_linear(image),
                valid=valid_px[j] & (image.min(axis=2) > 0.045) & (image.max(axis=2) < 0.976),
            )
            for j, image in enumerate(target)
        ]
    )
    # The solver returns non-negative weights. Probe darker powers too when
    # a group is already overexposed at the initial setting.
    extent = plan.max_change_stops
    predicted = np.minimum(extent, np.log2(1 + (2**plan.probe_stops - 1) * weights))
    measure(predicted)
    for row in np.eye(n):
        measure(-row * min(extent, plan.probe_stops))
    eligible = [t for t in trials if max(map(abs, t["delta_stops"])) <= extent]
    best = min(eligible, key=lambda trial: trial["rgb_mae"])
    if revision != scene_revision(scene_usd(usd.resolve()).with_hashes()):
        raise ValueError("Scene changed during fitting")
    selected = _expose(scene, plan, np.asarray(best["delta_stops"]))
    report = {
        "input_revision": revision,
        "scene_revision": scene_revision(selected.with_hashes()),
        "plan_sha256": sha256(plan_path),
        "calibration_sha256": sha256(calibration),
        "groups": list(plan.groups),
        "size": size,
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
