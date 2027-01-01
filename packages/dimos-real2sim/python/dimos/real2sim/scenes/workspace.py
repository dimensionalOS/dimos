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

"""A survey, editable source and independent reviews of frozen USDZ revisions."""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter

from dimos.real2sim.scenes.author import new_stage
from dimos.real2sim.scenes.package import pack_scene
from dimos.real2sim.scenes.passage import Passage, PrimPath, probe
from dimos.real2sim.scenes.photometry import Comparison, compare_photos
from dimos.real2sim.scenes.usd_scene import scene_usd
from dimos.real2sim.survey.calibration import PhotoSet
from dimos.real2sim.survey.check_views import check_views
from dimos.real2sim.survey.landmarks import Name
from dimos.real2sim.survey.video import sha256
from dimos.utils.usd_utils.pxr import load_pxr


class SourceObject(BaseModel):
    """One observed instance. Keep the ID and observations even if the USD prim disappears."""

    model_config = ConfigDict(extra="forbid")
    description: str = Field(min_length=1)
    views: tuple[str, ...] = Field(min_length=1)
    prim: PrimPath | None = None
    support: PrimPath | None = None
    note: str = ""


Inventory = dict[str, SourceObject]
_inventory = TypeAdapter(Inventory)
_name = TypeAdapter(Name)


class Workspace(BaseModel):
    """Relative paths to original survey data and the shared set of fit cameras."""

    model_config = ConfigDict(extra="forbid")
    survey: Path
    capture: Path
    photos_sha256: str
    points_sha256: str | None
    survey_sha256: str | None = None
    views: tuple[str, ...] = Field(min_length=1)

    def lidar(self, root: Path) -> Path | None:
        return root / self.survey / "points.npy" if self.points_sha256 is not None else None

    @classmethod
    def load(cls, root: Path) -> Workspace:
        return cls.model_validate_json((root / "workspace.json").read_bytes())


def _save(path: Path, data: Any) -> None:
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def _starter(path: Path, photos: PhotoSet) -> None:
    """Rectified pinholes in USD's right/up/back convention. Preserve the measured lens separately."""
    pxr = load_pxr()
    stage = new_stage()
    for i, name in enumerate(photos.fit):
        view = photos.views[name]
        camera = pxr.UsdGeom.Camera.Define(stage, f"/world/views/v{i:04d}")
        camera.GetPrim().SetDisplayName(name)
        f, cx, cy, _ = view.intrinsics
        scale = 36.0 / view.width
        camera.CreateFocalLengthAttr(f * scale)
        camera.CreateHorizontalApertureAttr(view.width * scale)
        camera.CreateVerticalApertureAttr(view.height * scale)
        camera.CreateHorizontalApertureOffsetAttr((view.width / 2 - cx) * scale)
        camera.CreateVerticalApertureOffsetAttr((cy - view.height / 2) * scale)
        transform = np.eye(4)
        transform[:3, :3] = np.diag([1, -1, -1]) @ view.camera_from_world
        transform[3, :3] = view.center
        camera.AddTransformOp().Set(pxr.Gf.Matrix4d(transform.tolist()))
    stage.GetRootLayer().Export(str(path))


def start_workspace(
    survey: Path, root: Path, *, capture: Path | None = None, views: int | None = None
) -> Workspace:
    """Create an author directory from a prepared survey, without duplicating media."""
    capture = capture or survey / "capture"
    calibration = survey / "photos.json"
    photos = PhotoSet.load(capture, calibration)
    photos.frames(capture)
    selected = photos.fit
    if views is not None:
        indices = np.linspace(0, len(selected) - 1, min(views, len(selected)), dtype=int)
        selected = tuple(selected[i] for i in indices)
    report = survey / "survey.json"
    points = survey / "points.npy"
    settings = Workspace(
        survey=Path(os.path.relpath(survey, root)),
        capture=Path(os.path.relpath(capture, root)),
        photos_sha256=sha256(calibration),
        points_sha256=sha256(points) if points.is_file() else None,
        survey_sha256=sha256(report) if report.is_file() else None,
        views=selected,
    )
    if root.exists():
        raise FileExistsError(root)
    root.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=root.parent) as temp:
        staging = Path(temp)
        for folder in ("tools", "probes", "reviews"):
            (staging / folder).mkdir()
        _starter(staging / "cameras.usda", photos)
        if report.is_file():
            record = json.loads(report.read_bytes())
            if "photos_sha256" in record and settings.photos_sha256 != record["photos_sha256"]:
                raise ValueError("Camera set differs from the prepared survey")
            if "points_sha256" in record and settings.points_sha256 != record["points_sha256"]:
                raise ValueError("LiDAR returns differ from the prepared survey")
            objects = record["alignment"].get("objects", {})
            if objects:
                _save(
                    staging / "object_poses.json",
                    {k: {"xyz": v["position_m"], "yaw": v["yaw_rad"]} for k, v in objects.items()},
                )
        _save(staging / "inventory.json", {})
        _save(staging / "workspace.json", settings.model_dump(mode="json"))
        staging.rename(root)
    return settings


def _survey(root: Path, settings: Workspace) -> PhotoSet:
    survey = root / settings.survey
    calibration = survey / "photos.json"
    lidar = settings.lidar(root)
    if (
        sha256(calibration) != settings.photos_sha256
        or (lidar is not None and sha256(lidar) != settings.points_sha256)
        or (
            settings.survey_sha256 is not None
            and sha256(survey / "survey.json") != settings.survey_sha256
        )
    ):
        raise ValueError("Survey changed. Create a workspace for the new measurements.")
    data = PhotoSet.load(root / settings.capture, calibration)
    if set(settings.views) - set(data.fit):
        raise ValueError("Review cameras must be registered fit views")
    return data


def _panel(data: PhotoSet, settings: Workspace) -> PhotoSet:
    return PhotoSet(
        frame=data.frame,
        clip_sha256=data.clip_sha256,
        camera_sha256=data.camera_sha256,
        views={name: data.views[name] for name in settings.views},
        fit=settings.views,
        check=(),
    )


def coverage(
    inventory: Inventory, paths: set[str], comparison: Comparison
) -> dict[str, dict[str, Any]]:
    """Match observed instances to the actual imported shapes, independently of visibility."""
    findings = {item["path"]: item for item in comparison["objects"]}
    result = {}
    for key, entry in inventory.items():
        prim = entry.prim
        present = prim is not None and any(p == prim or p.startswith(prim + "/") for p in paths)
        item = findings.get(prim) if prim else None
        visible = item["views"] if item else {}
        result[key] = dict(
            prim=prim,
            status="missing" if not present else "visible" if visible else "unseen",
            views=list(visible),
            proposals=item["proposals"] if item else [],
            rgb_mae=item["rgb_mae"] if item else None,
            physical=item["physical"] if item else {},
        )
    return result


def _review_folder(root: Path, name: str) -> Path:
    return root / "reviews" / _name.validate_python(name)


def _probes(folder: Path, archive: Path) -> dict[str, Any]:
    scene = scene_usd(archive.resolve())
    results = {}
    for plan in sorted((folder / "probes").glob("*.json")):
        outcome = probe(scene, Passage.model_validate_json(plan.read_bytes()))
        results[plan.stem] = outcome.model_dump(mode="json")
    return results


def _basis(settings: Workspace, folder: Path) -> dict[str, Any]:
    return dict(
        photos=settings.photos_sha256,
        survey=settings.survey_sha256,
        points=settings.points_sha256,
        views=list(settings.views),
        probes={p.name: sha256(p) for p in sorted((folder / "probes").glob("*.json"))},
    )


def _delta(before: dict[str, Any], after: dict[str, Any]) -> dict[str, Any]:
    prior = before["coverage"]
    return {
        "mean_rgb_mae": after["mean_rgb_mae"] - before["mean_rgb_mae"],
        "view_rgb_mae": {
            name: score - before["view_rgb_mae"][name]
            for name, score in after["view_rgb_mae"].items()
        },
        "coverage_changes": {
            key: [prior[key]["status"] if key in prior else None, row["status"]]
            for key, row in after["coverage"].items()
            if key not in prior or prior[key]["status"] != row["status"]
        },
        "object_rgb_mae": {
            key: row["rgb_mae"] - prior[key]["rgb_mae"]
            for key, row in after["coverage"].items()
            if key in prior and prior[key]["rgb_mae"] is not None and row["rgb_mae"] is not None
        },
        "probe_changes": {
            name: [before["probes"][name]["status"], row["status"]]
            for name, row in after["probes"].items()
            if before["probes"][name]["status"] != row["status"]
        },
    }


def review_workspace(
    root: Path, name: str, *, parent: str | None = None, physics: Path | None = None
) -> dict[str, Any]:
    """Freeze the current source, then inspect the exported bytes on a matched fit panel."""
    settings = Workspace.load(root)
    survey = _survey(root, settings)
    photos = _panel(survey, settings)
    basis = _basis(settings, root)
    current = _inventory.validate_json((root / "inventory.json").read_bytes())
    previous = _review_folder(root, parent) if parent else None
    inventory: Inventory = {}
    before = None
    if previous:
        before = json.loads((previous / "review.json").read_bytes())
        if before["basis"] != basis:
            raise ValueError(
                "Compare revisions using the same survey, review cameras and passage plans"
            )
        inventory = _inventory.validate_json((previous / "inventory.json").read_bytes())
    inventory.update(current)
    fit = set(survey.fit)
    for key, item in inventory.items():
        if set(item.views) - fit:
            raise ValueError(f"{key} must cite fit photographs in the registered survey")
    supports = {item.prim: item.support for item in inventory.values() if item.prim}
    if len(supports) != sum(bool(item.prim) for item in inventory.values()):
        raise ValueError("Each inventoried instance needs its own prim")
    destination = _review_folder(root, name)
    if destination.exists():
        raise FileExistsError(f"Review already exists: {name}")
    with TemporaryDirectory(dir=destination.parent) as temp:
        folder = Path(temp)
        source = folder / "source"
        source.mkdir()
        for pattern in (
            "*.py",
            "tools/*.py",
            "*.md",
            "brief.txt",
            "workspace.json",
            "object_poses.json",
        ):
            for path in root.glob(pattern):
                target = source / path.relative_to(root)
                target.parent.mkdir(exist_ok=True)
                shutil.copyfile(path, target)
        _save(folder / "inventory.json", _inventory.dump_python(inventory, mode="json"))
        _save(folder / "supports.json", supports)
        _save(folder / "photos.json", photos.model_dump(mode="json"))
        shutil.copytree(root / "probes", folder / "probes")
        archive = folder / "scene.usdz"
        delivery = pack_scene(root / "scene.usda", archive, physics=physics)
        physics_sha256 = sha256(physics) if physics else None
        scores = compare_photos(
            root / settings.capture,
            folder / "photos.json",
            archive,
            folder / "fit",
            lidar=settings.lidar(root),
            supports=folder / "supports.json",
        )
        measured = coverage(inventory, set(scores["geometry_paths"]), scores)
        record: dict[str, Any] = dict(
            name=name,
            parent=parent,
            scene_revision=scores["scene_revision"],
            sha256=sha256(archive),
            physics_sha256=physics_sha256,
            basis=basis,
            supports_sha256=sha256(folder / "supports.json"),
            coverage=measured,
            missing=[k for k, v in measured.items() if v["status"] == "missing"],
            unexplained_regions=scores["unexplained_regions"],
            mean_rgb_mae=scores["mean_rgb_mae"],
            view_rgb_mae={k: v["rgb_mae"] for k, v in scores["views"].items()},
            probes=_probes(folder, archive),
            delivery=delivery,
        )
        if before:
            record["delta"] = _delta(before, record)
        _save(folder / "review.json", record)
        folder.rename(destination)
    return record


def audit_workspace(root: Path, name: str, video: Path, output: Path) -> dict[str, Any]:
    """Reopen only a frozen candidate. Report unregistered cameras and physical failures separately."""
    folder = _review_folder(root, name)
    reviewed = json.loads((folder / "review.json").read_bytes())
    archive = folder / "scene.usdz"
    if sha256(archive) != reviewed["sha256"]:
        raise ValueError("The reviewed USDZ was replaced")
    settings = Workspace.load(root)
    _survey(root, settings)
    if (
        _basis(settings, folder) != reviewed["basis"]
        or sha256(folder / "supports.json") != reviewed["supports_sha256"]
    ):
        raise ValueError("The reviewed survey, fit cameras, probes or support assignments changed")
    survey = root / settings.survey
    registration = check_views(video, survey, output, capture=root / settings.capture)
    result = dict(
        name=name,
        scene_revision=reviewed["scene_revision"],
        sha256=reviewed["sha256"],
        probes=_probes(folder, archive),
        registration=registration,
    )
    if registration["registered"]:
        checks = compare_photos(
            output / "capture",
            output / "photos.json",
            archive,
            output / "check",
            check=True,
            lidar=settings.lidar(root),
            supports=folder / "supports.json",
        )
        result["mean_rgb_mae"] = checks["mean_rgb_mae"]
    _save(output / "audit.json", result)
    return result
