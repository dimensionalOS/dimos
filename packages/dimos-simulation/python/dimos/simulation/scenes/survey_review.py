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

"""Portable inspection of range samples, fit cameras and actual Sim2 contact shapes."""

from __future__ import annotations

import base64
from itertools import product
import json
from pathlib import Path
import shutil
from typing import TYPE_CHECKING, Any

import mujoco as mj
import numpy as np
from numpy.typing import NDArray

from dimos.perception.survey.calibration import PhotoSet
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.lidar import Returns, project_returns, read_lidar, visible_returns
from dimos.perception.survey.planes import cameras
from dimos.perception.survey.prepare import Calibration
from dimos.perception.survey.video import _frame_pixels, sha256
from dimos.simulation.scenes.photometry import rectify
from dimos.simulation.scenes.usd_scene import compile_scene, scene_revision, scene_usd

if TYPE_CHECKING:
    import cv2
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")


Lines = NDArray[np.float64]


def _outline(model: mj.MjModel, i: int) -> Lines | None:
    """Local pairs of line endpoints. Curves are drawn as cross sections."""
    kind = int(model.geom_type[i])
    size = model.geom_size[i]
    geom = mj.mjtGeom
    if kind == geom.mjGEOM_BOX:
        corners = np.array(list(product((-1, 1), repeat=3))) * size
        pairs = [[a, a ^ b] for b in (1, 2, 4) for a in range(8) if not a & b]
        return np.asarray(corners[pairs], dtype=float)
    if kind == geom.mjGEOM_MESH:
        mesh = model.mesh(model.geom_dataid[i])
        start, length = int(mesh.vertadr[0]), int(mesh.vertnum[0])
        verts = model.mesh_vert[start : start + length]
        first, n = int(mesh.faceadr[0]), int(mesh.facenum[0])
        triangles = model.mesh_face[first : first + n]
        edge = np.stack((triangles, np.roll(triangles, -1, axis=1)), axis=2).reshape(-1, 2)
        return np.asarray(verts[np.unique(np.sort(edge, axis=1), axis=0)], dtype=float)
    a = np.arange(32) * 2 * np.pi / 32
    c, s = np.cos(a), np.sin(a)
    circle = np.column_stack((c, s, np.zeros_like(c)))

    def loop(points: Lines) -> Lines:
        return np.stack((points, np.roll(points, 1, axis=0)), axis=1)

    if kind in (geom.mjGEOM_SPHERE, geom.mjGEOM_ELLIPSOID):
        radii = size[0] if kind == geom.mjGEOM_SPHERE else size
        return np.concatenate([loop(np.roll(circle, k, axis=1) * radii) for k in range(3)])
    if kind in (geom.mjGEOM_CYLINDER, geom.mjGEOM_CAPSULE):
        r, h = size[:2]
        top = circle * r + (0, 0, h)
        low = circle * r - (0, 0, h)
        segments = [loop(top), loop(low), np.stack((top[::8], low[::8]), axis=1)]
        if kind == geom.mjGEOM_CAPSULE:
            arc = np.column_stack((c[:17], np.zeros(17), s[:17]))
            for k in range(4):
                cap = arc * r + (0, 0, h)
                if k % 2:
                    cap[:, 2] *= -1
                if k >= 2:
                    cap = cap[:, [1, 0, 2]]
                segments.append(np.stack((cap[:-1], cap[1:]), axis=1))
        return np.asarray(np.concatenate(segments), dtype=float)
    return None


def contact_lines(scene: Path) -> dict[str, Any]:
    """Use only imported collision geometry. Preserve all unsupported paths in the report."""
    source = scene_usd(scene.resolve())
    model = compile_scene(source)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    contours = {}
    omitted = []
    for i in range(model.ngeom):
        if not (model.geom_contype[i] or model.geom_conaffinity[i]):
            continue
        path = model.geom(i).name
        lines = _outline(model, i)
        if lines is None:
            omitted.append(path)
            continue
        world = lines.reshape(-1, 3) @ data.geom_xmat[i].reshape(3, 3).T + data.geom_xpos[i]
        contours[path] = _encoded(world.astype("<f4"))
    return {
        "scene_revision": scene_revision(source.with_hashes()),
        "outlines": contours,
        "unshown": omitted,
    }


def _encoded(array: NDArray[Any]) -> str:
    return base64.b64encode(array.tobytes()).decode("ascii")


def _paint(
    points: Returns,
    view: CameraView,
    photo: NDArray[np.uint8],
    valid: NDArray[np.bool_],
    colors: NDArray[np.uint8],
    best: Returns,
) -> None:
    """Preview colour from the nearest camera with an observed, visible ray."""
    depth = visible_returns(project_returns(view, points), 3, 0.02)
    f, x, y, _ = view.intrinsics
    xyz = (points - view.center) @ np.asarray(view.camera_from_world).T
    ids = np.flatnonzero((xyz[:, 2] > 0) & (xyz[:, 2] < best))
    u, v = np.floor(xyz[ids, :2] * (f / xyz[ids, 2:]) + (x, y)).astype(int).T
    ok = (u >= 0) & (v >= 0) & (u < view.width) & (v < view.height)
    u, v, ids = u[ok], v[ok], ids[ok]
    keep = valid[v, u] & (depth[v, u] > 0) & (xyz[ids, 2] <= depth[v, u] + 0.002)
    colors[ids[keep], :3] = photo[v[keep], u[keep]]
    colors[ids[keep], 3] = 255
    best[ids[keep]] = xyz[ids[keep], 2]


def _display_points(cloud: Returns, max_points: int) -> Returns:
    subset = np.linspace(0, len(cloud) - 1, min(len(cloud), max_points), dtype=int)
    return np.asarray(cloud[subset], dtype="<f4")


def _publish(
    output: Path,
    summary: dict[str, Any],
    xyz: Returns,
    *,
    colors: str = "",
    outlines: dict[str, str] | None = None,
) -> None:
    (output / "index.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    data = dict(summary, points=_encoded(xyz), colors=colors, outlines=outlines or {})
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    html = Path(__file__).with_name("survey_review.html").read_text()
    (output / "index.html").write_text(html.replace("{{SURVEY}}", payload))


def tie_points(
    capture: Path,
    lidar: Path,
    output: Path,
    *,
    calibration: Calibration | None = None,
    max_points: int = 750000,
) -> dict[str, Any]:
    """Pair original fit pixels with measured returns, even without an initial alignment."""
    plan = (calibration or Calibration()).for_capture(capture)
    model = cameras(capture)
    points, info = read_lidar(lidar, rig=plan.rig, stream=plan.map_stream)
    xyz = _display_points(points, max_points)
    output.mkdir(parents=True)
    names = sorted(model.views)
    for name in names:
        shutil.copyfile(capture / "images" / name, output / name)
    summary = {
        "camera_sha256": sha256(capture / "cameras.json"),
        "lidar_sha256": sha256(lidar),
        "recording": info,
        "total": len(points),
        "displayed": len(xyz),
        "bounds_m": [xyz.min(0).tolist(), xyz.max(0).tolist()],
        "frames": names,
        "calibration": plan.model_dump(exclude_none=True),
    }
    _publish(output, summary, xyz)
    return summary


def inspect_survey(
    survey: Path,
    output: Path,
    *,
    scene: Path | None = None,
    capture: Path | None = None,
    max_points: int = 750000,
    views: int = 8,
) -> dict[str, Any]:
    """Write an offline range viewer. Limits affect only this display copy."""
    record = json.loads((survey / "survey.json").read_bytes())
    for name in ("photos", "points"):
        file = survey / ("points.npy" if name == "points" else "photos.json")
        if sha256(file) != record[name + "_sha256"]:
            raise ValueError(f"{file.name} differs from the prepared survey")
    photos = PhotoSet.model_validate_json((survey / "photos.json").read_bytes())
    source = capture or survey / "capture"
    frames = photos.frames(source)
    cloud = np.load(survey / "points.npy", mmap_mode="r", allow_pickle=False)
    xyz = _display_points(cloud, max_points)
    colors = np.zeros((len(xyz), 4), np.uint8)
    best = np.full(len(xyz), np.inf, np.float32)
    output.mkdir(parents=True)
    selected = {}
    for i in np.linspace(0, len(photos.fit) - 1, min(views, len(photos.fit)), dtype=int):
        name = photos.fit[i]
        view = photos.views[name]
        rgb, valid = rectify(_frame_pixels(source, frames[name], view), view)
        _paint(xyz, view, rgb, valid, colors, best)
        image = f"view-{i:04d}.png"
        if not cv2.imwrite(str(output / image), rgb[:, :, ::-1]):
            raise OSError(image)
        selected[name] = dict(view.model_dump(), file=image)
    shapes = contact_lines(scene) if scene else {}
    summary = {
        "survey_sha256": sha256(survey / "survey.json"),
        "scene_revision": shapes.get("scene_revision"),
        "total": len(cloud),
        "displayed": len(xyz),
        "colored": int(np.count_nonzero(colors[:, 3])),
        "contacts": len(shapes.get("outlines", {})),
        "unshown": shapes.get("unshown", []),
        "views": selected,
        "bounds_m": [xyz.min(0).tolist(), xyz.max(0).tolist()],
    }
    _publish(output, summary, xyz, colors=_encoded(colors), outlines=shapes.get("outlines"))
    return summary
