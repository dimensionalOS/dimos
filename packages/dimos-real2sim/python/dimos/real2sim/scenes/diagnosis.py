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

"""Object and unexplained-region review queues for calibrated Sim2 renders."""

from __future__ import annotations

import base64
from collections import defaultdict
from pathlib import Path
from typing import Any, TypedDict

import mujoco as mj
import numpy as np
from numpy.typing import NDArray
from scipy.ndimage import find_objects
from scipy.spatial import cKDTree

from dimos.real2sim.scenes.passage import free_address
from dimos.real2sim.scenes.usd_scene import compile_scene
from dimos.real2sim.survey.landmarks import CameraView
from dimos.robot.assets.model import UsdModel

Depth = NDArray[np.float32]
Labels = NDArray[np.int32]


def _root(path: str, names: list[str]) -> str:
    """Most specific reviewed path, otherwise the first child of the world."""
    for name in names:
        if path == name or path.startswith(name + "/"):
            return name
    return "/".join(path.split("/")[:3])


def contacts(scene: UsdModel, supports: dict[str, str | None]) -> dict[str, dict[str, Any]]:
    """Signed distances to intended supports and penetrations at the authored pose."""
    model = compile_scene(scene)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    names = sorted(supports, key=len, reverse=True)
    groups: dict[str, list[int]] = defaultdict(list)
    for g in range(model.ngeom):
        if model.geom_contype[g] or model.geom_conaffinity[g]:
            groups[_root(model.geom(g).name, names)].append(g)
    rows: dict[str, dict[str, Any]] = {}
    for name in sorted(set(groups) | supports.keys()):
        ids = groups[name]
        address = free_address(model, ids) if ids else None
        support = supports.get(name)
        row: dict[str, Any] = {
            "colliders": [model.geom(g).name for g in ids],
            "free_body": address is not None,
            "support": support,
            "penetration_m": 0.0,
        }
        if address is not None:
            body = model.geom_bodyid[ids[0]]
            row["mass_kg"] = float(model.body_mass[body])
        if support:
            pairs = [
                (g, j)
                for g in ids
                for j in range(model.ngeom)
                if (model.geom(j).name == support or model.geom(j).name.startswith(support + "/"))
                and (
                    model.geom_contype[g] & model.geom_conaffinity[j]
                    or model.geom_contype[j] & model.geom_conaffinity[g]
                )
            ]
            if pairs:
                gap, g, j = min(
                    (float(mj.mj_geomDistance(model, data, g, j, 1e5, None)), g, j)  # type: ignore[attr-defined]
                    for g, j in pairs
                )
                row.update(
                    support_distance_m=gap, support_pair=[model.geom(g).name, model.geom(j).name]
                )
            else:
                row["support_issue"] = "no interacting collider pair"
        rows[name] = row
    for contact in data.contact:
        if contact.dist >= 0:
            continue
        for i, j in ((contact.geom1, contact.geom2), (contact.geom2, contact.geom1)):
            path = model.geom(i).name
            key = _root(path, names)
            if key in rows and -contact.dist > rows[key]["penetration_m"]:
                rows[key].update(
                    penetration_m=float(-contact.dist), penetration_pair=[path, model.geom(j).name]
                )
    return rows


def complementary(areas: dict[str, int], views: dict[str, CameraView], count: int = 3) -> list[str]:
    """Largest visible area first, then area times distance to the nearest chosen camera."""
    if not areas:
        return []
    chosen = [max(areas, key=areas.__getitem__)]
    while len(chosen) < min(count, len(areas)):

        def score(name: str) -> float:
            distance = min(
                np.linalg.norm(np.subtract(views[n].center, views[name].center)) for n in chosen
            )
            return float(areas[name] * distance)

        chosen.append(max((n for n in areas if n not in chosen), key=score))
    return chosen


def _missing(
    view: CameraView, valid: NDArray[np.bool_], reference: Depth, depth: Depth, tolerance_m: float
) -> list[dict[str, Any]]:
    """Group close image-plane returns. Count original measurements only.

    A surface closer than the model can be an omission, a shifted object or a
    change between visits. A missing return in the scan contributes no evidence.
    """
    import cv2

    observed = valid & (reference > 0)
    y, x = np.nonzero(observed & ((depth <= 0) | (depth - reference > tolerance_m)))
    if not len(y):
        return []
    # Use a coarse image grid for connectivity across sparse rays. Keep the
    # source pixel positions and depths for all distances, counts and crops.
    step = max(1, round(view.height / 128))
    cells = np.zeros(((view.height + step - 1) // step, (view.width + step - 1) // step), np.uint8)
    cells[y // step, x // step] = 1
    _, labels = cv2.connectedComponents(cells)
    ids = labels[y // step, x // step]
    order = np.argsort(ids)
    groups = np.split(order, np.flatnonzero(np.diff(ids[order])) + 1)
    f, cx, cy, _ = view.intrinsics
    results = []
    for group in groups:
        u, v = x[group], y[group]
        left, top = int(u.min()), int(v.min())
        width, height = int(np.ptp(u)) + 1, int(np.ptp(v)) + 1
        z = reference[v, u]
        simulated = depth[v, u]
        paired = simulated > 0
        relative = (
            float(np.median((simulated[paired] - z[paired]) / z[paired])) if paired.any() else None
        )
        missing = int((~paired).sum())
        count = int(observed[top : top + height, left : left + width].sum())
        coverage = count / (width * height)
        # Missing rendered surfaces have no finite depth error. Include their
        # own count explicitly in the score rather than imputing a far plane.
        score = coverage * (missing + (len(group) - missing) * (relative or 0.0))
        xyz = np.column_stack(((u + 0.5 - cx) * z / f, (v + 0.5 - cy) * z / f, z))
        center = np.median(xyz, axis=0)
        # A robust extent including the projected pixel footprint. Only use
        # this neighbourhood for view proposals, never infer an object size.
        radius = np.percentile(np.linalg.norm(xyz - center, axis=1), 90) + center[2] / f
        results.append(
            dict(
                xywh=[left, top, width, height],
                pixels=len(group),
                no_hit=missing,
                observed_fraction=coverage,
                median_relative_error=relative,
                center_m=(center @ view.camera_from_world + view.center).tolist(),
                radius_m=float(radius),
                priority=score,
            )
        )
    return results


def _group_views(
    regions: list[dict[str, Any]], views: dict[str, CameraView]
) -> list[dict[str, Any]]:
    """Suggest complementary views of one unexplained location.

    Seed with the largest discrepancy. Match only regions containing each
    other's centres and keep one candidate per view. Do not chain neighbours
    across the room or label the groups as semantic detections.
    """
    if not regions:
        return []
    ranked = sorted(regions, key=lambda row: row["priority"], reverse=True)
    centers = np.array([row["center_m"] for row in ranked])
    tree = cKDTree(centers)
    used: set[int] = set()
    groups = []
    for i, region in enumerate(ranked):
        if i in used:
            continue
        members = {region["image"]: region}
        used.add(i)
        for j in sorted(tree.query_ball_point(centers[i], region["radius_m"])):
            other = ranked[j]
            if j in used or other["image"] in members:
                continue
            if np.linalg.norm(centers[i] - centers[j]) <= other["radius_m"]:
                members[other["image"]] = other
                used.add(j)
        areas = {key: item["pixels"] for key, item in members.items()}
        # Reward persistent discrepancies instead of ranking one boundary
        # pixel above the same small object missing throughout a walkthrough.
        total = sum(row["priority"] for row in members.values())
        groups.append(
            dict(**region, views=members, proposals=complementary(areas, views), sum_priority=total)
        )
    return sorted(groups, key=lambda row: row["sum_priority"], reverse=True)


class SurfaceColor(TypedDict):
    """Median sRGB in the interior of a projected shape, including the scene illumination."""

    pixels: int
    photo: list[float]
    simulation: list[float]


def surface_colors(
    ids: Labels, photo: NDArray[np.uint8], rgb: NDArray[np.uint8], valid: NDArray[np.bool_]
) -> dict[int, SurfaceColor]:
    """Sample each visible shape, ignoring pixels at silhouettes or between two finishes.

    Keys index geometry_paths in the comparison. A pooled colour for a body
    would, for example, mix a bottle's cap and bands into its lacquer.
    """
    import cv2

    codes = ids.astype(np.float32)
    kernel = np.ones((3, 3), np.uint8)
    interior = valid & (cv2.erode(codes, kernel) == cv2.dilate(codes, kernel))
    result: dict[int, SurfaceColor] = {}
    for code, area in enumerate(find_objects(ids), 1):
        if area is None:
            continue
        mask = interior[area] & (ids[area] == code)
        if mask.any():
            result[code] = SurfaceColor(
                pixels=int(mask.sum()),
                photo=np.median(photo[area][mask], axis=0).tolist(),
                simulation=np.median(rgb[area][mask], axis=0).tolist(),
            )
    return result


def _write_regions(path: Path, ids: Labels) -> None:
    """Run lengths support pixel inspection from file:// with no web server or image readback."""
    flat = ids.ravel()
    ends = np.r_[np.flatnonzero(np.diff(flat)) + 1, len(flat)]
    runs = np.column_stack([ends, flat[ends - 1]]).astype("<u4")
    encoded = base64.b64encode(runs.tobytes()).decode("ascii")
    path.write_text(f'ownership("{path.name.removesuffix(".ids.js")}","{encoded}")\n')


class ObjectFinding(TypedDict):
    path: str
    physical: dict[str, Any]
    error_m: float
    rgb_mae: float | None
    rgb_contribution: float
    views: dict[str, dict[str, Any]]
    proposals: list[str]


class Findings(TypedDict):
    objects: list[ObjectFinding]
    unexplained: list[dict[str, Any]]
    unexplained_regions: int
    unassigned_rgb_contribution: float
    geometry_paths: tuple[str, ...]
    object_paths: list[str]


class Diagnosis:
    """Accumulate evidence only for the rendered split and one scene revision."""

    def __init__(
        self, scene: UsdModel, paths: tuple[str, ...], supports: dict[str, str | None]
    ) -> None:
        names = sorted(supports, key=len, reverse=True)
        self.physical = contacts(scene, supports)
        roots = [_root(path, names) for path in paths]
        self.paths = paths
        self.roots = roots
        self.names = sorted(
            set(self.physical) | {r for r in roots if r and not r.endswith("/survey_optical")}
        )
        codes = {name: i + 1 for i, name in enumerate(self.names)}
        self.lookup = np.array([codes.get(r, 0) for r in roots], dtype=np.int32)
        self.rows: dict[str, dict[str, Any]] = {r: {} for r in self.names}
        self.regions: list[dict[str, Any]] = []
        self.unassigned: list[float] = []

    def record(
        self,
        output: Path,
        name: str,
        view: CameraView,
        ids: Labels,
        photo: NDArray[np.uint8],
        rgb: NDArray[np.uint8],
        depth: Depth,
        valid: NDArray[np.bool_],
        reference: Depth | None,
        tolerance_m: float,
        overlay: NDArray[np.uint8],
    ) -> None:
        import cv2

        _write_regions(output / f"{name}.ids.js", ids)
        labels = self.lookup[ids]
        labels[~valid] = 0
        error = cv2.absdiff(photo, rgb).mean(axis=2)
        # Each photograph weighs equally in mean_rgb_mae. Keep rays without
        # an object ID in that same denominator, including holes in the mesh.
        valid_pixels = int(valid.sum())
        self.unassigned.append(float(error[valid & (labels == 0)].sum() / valid_pixels))
        edges = cv2.Canny(photo, 50, 150)
        distance = (
            cv2.distanceTransform(255 - edges, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
            if edges.any()
            else None
        )
        # A cut by the image boundary is not an observed object silhouette.
        interior = cv2.erode(
            valid.astype(np.uint8),
            np.ones((3, 3), np.uint8),
            borderType=cv2.BORDER_CONSTANT,
            borderValue=0,
        ).astype(bool)
        for code, area in enumerate(find_objects(labels, max_label=len(self.names)), 1):
            if area is None:
                continue
            mask = labels[area] == code
            edge = (
                interior[area]
                & mask
                & ~cv2.erode(
                    mask.astype(np.uint8),
                    np.ones((3, 3), np.uint8),
                    borderType=cv2.BORDER_CONSTANT,
                    borderValue=0,
                ).astype(bool)
            )
            y, x = area
            visible_error = error[area][mask]
            row: dict[str, Any] = dict(
                xywh=[x.start, y.start, x.stop - x.start, y.stop - y.start],
                pixels=int(mask.sum()),
                rgb_mae=float(visible_error.mean()),
                rgb_contribution=float(visible_error.sum() / valid_pixels),
            )
            if distance is not None and edge.any():
                row["edge_to_photo_px"] = float(distance[area][edge].mean())
            if reference is not None:
                paired = mask & (reference[area] > 0) & (depth[area] > 0)
                row["paired"] = int(paired.sum())
                if paired.any():
                    delta = depth[area][paired] - reference[area][paired]
                    row["depth_mae_m"] = float(np.abs(delta).mean())
                    row["too_near"] = int((delta < -tolerance_m).sum())
                    row["too_far"] = int((delta > tolerance_m).sum())
            self.rows[self.names[code - 1]][name] = row
            overlay[area][edge] = (0, 245, 242)
        if reference is not None:
            self.regions.extend(
                {"image": name, **region}
                for region in _missing(view, valid, reference, depth, tolerance_m)
            )

    def report(self, views: dict[str, CameraView]) -> Findings:
        objects: list[ObjectFinding] = []
        for path, frames in self.rows.items():
            physical = self.physical.get(path, {})
            areas = {k: int(r["pixels"]) for k, r in frames.items()}
            pixels = sum(areas.values())
            mae = (
                sum(r["rgb_mae"] * r["pixels"] for r in frames.values()) / pixels
                if pixels
                else None
            )
            severity = max(
                physical.get("penetration_m", 0), abs(physical.get("support_distance_m", 0))
            )
            objects.append(
                dict(
                    path=path,
                    physical=physical,
                    error_m=severity,
                    rgb_mae=mae,
                    rgb_contribution=sum(r["rgb_contribution"] for r in frames.values())
                    / len(self.unassigned),
                    views=frames,
                    proposals=complementary(areas, views),
                )
            )
        objects.sort(
            key=lambda row: (
                bool(row["physical"].get("support_issue")),
                # Match the displayed 0.1 mm precision. Nanometre solver
                # residuals should not determine which photo is shown first.
                round(row["error_m"] * 1000, 1),
                row["rgb_contribution"],
            ),
            reverse=True,
        )
        return dict(
            objects=objects,
            unexplained=_group_views(self.regions, views),
            unexplained_regions=len(self.regions),
            unassigned_rgb_contribution=float(np.mean(self.unassigned)),
            geometry_paths=self.paths,
            object_paths=self.roots,
        )
