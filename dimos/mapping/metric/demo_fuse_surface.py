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

"""Fuse one synced scan and write the mesh, the trajectory, and view images."""

from __future__ import annotations

import base64
from html import escape
from pathlib import Path

import numpy as np
import open3d as o3d  # type: ignore[import-untyped]

from dimos.mapping.metric.surface import FIVE_HZ_STRIDE, FusedSurface, fuse_surface
from dimos.mapping.metric.sync import SceneSync


def _mesh(surface: FusedSurface) -> o3d.geometry.TriangleMesh:
    mesh = o3d.geometry.TriangleMesh(
        o3d.utility.Vector3dVector(surface.vertices),
        o3d.utility.Vector3iVector(surface.triangles),
    )
    mesh.compute_vertex_normals()
    mesh.vertex_colors = o3d.utility.Vector3dVector(surface.colors)
    return mesh


def _trajectory(surface: FusedSurface) -> o3d.geometry.LineSet:
    points = surface.trajectory
    lines = np.column_stack((np.arange(len(points) - 1), np.arange(1, len(points))))
    geometry = o3d.geometry.LineSet(
        o3d.utility.Vector3dVector(points),
        o3d.utility.Vector2iVector(lines.astype(np.int32)),
    )
    geometry.colors = o3d.utility.Vector3dVector(np.tile([0.85, 0.15, 0.1], (len(lines), 1)))
    return geometry


def write_viewer(
    surface: FusedSurface,
    path: Path,
    title: str,
    places: np.ndarray | None = None,
    place_edges: np.ndarray | None = None,
    fragment_colors: np.ndarray | None = None,
    fragment_on: np.ndarray | None = None,
    fragment_count: int = 0,
    raw_colors: np.ndarray | None = None,
    raw_on: np.ndarray | None = None,
    raw_count: int = 0,
    iou_colors: np.ndarray | None = None,
    iou_on: np.ndarray | None = None,
    iou_count: int = 0,
    of_colors: np.ndarray | None = None,
    of_on: np.ndarray | None = None,
    of_count: int = 0,
) -> None:
    """One HTML file. RGB, the mesh, fragments, places, and the trajectory each have a checkbox.

    ``raw_*`` is the same mesh painted with one color per mask, without
    cross-frame merging.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    low = np.percentile(surface.vertices, 5, axis=0)
    high = np.percentile(surface.vertices, 95, axis=0)
    center = (low + high) / 2.0
    extent = float(np.linalg.norm(high - low))
    place_points = np.zeros((0, 3), dtype=np.float64) if places is None else places
    edges = np.zeros((0, 2), dtype=np.int32) if place_edges is None else place_edges
    if len(place_points) and len(edges):
        segments = np.stack((place_points[edges[:, 0]], place_points[edges[:, 1]]), axis=1).reshape(
            -1, 3
        )
    else:
        segments = np.zeros((0, 3), dtype=np.float64)
    count = len(surface.vertices)
    if fragment_colors is None or fragment_on is None:
        fragment_colors = np.zeros((count, 3), dtype=np.uint8)
        fragment_on = np.zeros(count, dtype=np.uint8)
    if raw_colors is None or raw_on is None:
        raw_colors = np.zeros((count, 3), dtype=np.uint8)
        raw_on = np.zeros(count, dtype=np.uint8)
    if iou_colors is None or iou_on is None:
        iou_colors = np.zeros((count, 3), dtype=np.uint8)
        iou_on = np.zeros(count, dtype=np.uint8)
    if of_colors is None or of_on is None:
        of_colors = np.zeros((count, 3), dtype=np.uint8)
        of_on = np.zeros(count, dtype=np.uint8)
    payload = {
        "positions": base64.b64encode(surface.vertices.astype("<f4").tobytes()).decode("ascii"),
        "colors": base64.b64encode(
            np.clip(np.rint(surface.colors * 255.0), 0, 255).astype(np.uint8).tobytes()
        ).decode("ascii"),
        "indices": base64.b64encode(surface.triangles.astype("<u4").tobytes()).decode("ascii"),
        "trajectory": base64.b64encode(surface.trajectory.astype("<f4").tobytes()).decode("ascii"),
        "places": base64.b64encode(place_points.astype("<f4").tobytes()).decode("ascii"),
        "place_lines": base64.b64encode(segments.astype("<f4").tobytes()).decode("ascii"),
        "fragment_colors": base64.b64encode(
            np.asarray(fragment_colors, dtype=np.uint8).tobytes()
        ).decode("ascii"),
        "fragment_on": base64.b64encode(np.asarray(fragment_on, dtype=np.uint8).tobytes()).decode(
            "ascii"
        ),
        "raw_colors": base64.b64encode(np.asarray(raw_colors, dtype=np.uint8).tobytes()).decode(
            "ascii"
        ),
        "raw_on": base64.b64encode(np.asarray(raw_on, dtype=np.uint8).tobytes()).decode("ascii"),
        "iou_colors": base64.b64encode(np.asarray(iou_colors, dtype=np.uint8).tobytes()).decode(
            "ascii"
        ),
        "iou_on": base64.b64encode(np.asarray(iou_on, dtype=np.uint8).tobytes()).decode("ascii"),
        "of_colors": base64.b64encode(np.asarray(of_colors, dtype=np.uint8).tobytes()).decode(
            "ascii"
        ),
        "of_on": base64.b64encode(np.asarray(of_on, dtype=np.uint8).tobytes()).decode("ascii"),
    }
    html = (Path(__file__).parent / "viewer.html").read_text(encoding="utf-8")
    replacements = {
        "__TITLE__": escape(title, quote=True),
        "__VERTICES__": str(len(surface.vertices)),
        "__TRIANGLES__": str(len(surface.triangles)),
        "__CX__": f"{center[0]:.6f}",
        "__CY__": f"{center[1]:.6f}",
        "__CZ__": f"{center[2]:.6f}",
        "__EXTENT__": f"{extent:.6f}",
        "__POSITIONS__": payload["positions"],
        "__COLORS__": payload["colors"],
        "__INDICES__": payload["indices"],
        "__TRAJECTORY__": payload["trajectory"],
        "__PLACES__": payload["places"],
        "__PLACE_LINES__": payload["place_lines"],
        "__FRAGMENT_COLORS__": payload["fragment_colors"],
        "__FRAGMENT_ON__": payload["fragment_on"],
        "__FRAGMENTS__": str(fragment_count),
        "__RAW_COLORS__": payload["raw_colors"],
        "__RAW_ON__": payload["raw_on"],
        "__RAW_COUNT__": str(raw_count),
        "__IOU_COLORS__": payload["iou_colors"],
        "__IOU_ON__": payload["iou_on"],
        "__IOU_COUNT__": str(iou_count),
        "__OF_COLORS__": payload["of_colors"],
        "__OF_ON__": payload["of_on"],
        "__OF_COUNT__": str(of_count),
    }
    for token, value in replacements.items():
        html = html.replace(token, value)
    path.write_text(html, encoding="utf-8")


def write_surface(surface: FusedSurface, directory: Path, name: str) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    o3d.io.write_triangle_mesh(str(directory / f"{name}.ply"), _mesh(surface))
    o3d.io.write_line_set(str(directory / f"{name}-trajectory.ply"), _trajectory(surface))


# A second OffscreenRenderer in the same process segfaults under EGL, so both
# meshes share this one and the scene is cleared between them.
_renderer: o3d.visualization.rendering.OffscreenRenderer | None = None


def write_views(surface: FusedSurface, directory: Path, name: str) -> None:
    mesh = _mesh(surface)
    trajectory = _trajectory(surface)
    low = np.percentile(surface.vertices, 5, axis=0)
    high = np.percentile(surface.vertices, 95, axis=0)
    center = (low + high) / 2.0
    extent = float(np.linalg.norm(high - low))
    eyes = {
        "oblique": center + np.array([0.55, -0.75, 0.45]) * extent,
        "top": center + np.array([0.05, -0.05, 1.05]) * extent,
        "side": center + np.array([1.05, 0.05, 0.2]) * extent,
    }
    material = o3d.visualization.rendering.MaterialRecord()
    material.shader = "defaultLit"
    line_material = o3d.visualization.rendering.MaterialRecord()
    line_material.shader = "unlitLine"
    line_material.line_width = 4.0
    global _renderer
    if _renderer is None:
        _renderer = o3d.visualization.rendering.OffscreenRenderer(1280, 720)
    else:
        _renderer.scene.clear_geometry()
    _renderer.scene.set_background([1.0, 1.0, 1.0, 1.0])
    _renderer.scene.add_geometry("mesh", mesh, material)
    _renderer.scene.add_geometry("trajectory", trajectory, line_material)
    for view, eye in eyes.items():
        _renderer.setup_camera(50.0, center, eye, [0.0, 0.0, 1.0])
        o3d.io.write_image(str(directory / f"{name}-{view}.png"), _renderer.render_to_image())


def main() -> None:
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    def _report(done: int, total: int) -> None:
        if done == total or done % 50 == 0:
            print(f"{done}/{total}", flush=True)

    with SceneSync(args.scene) as scene:
        print("full", flush=True)
        full = fuse_surface(scene, progress=_report)
        print("5hz", flush=True)
        sparse = fuse_surface(scene, stride=FIVE_HZ_STRIDE, progress=_report)
    write_surface(full, args.output, "full")
    write_surface(sparse, args.output, "5hz")
    write_viewer(full, args.output / "viewer.html", args.scene.stem)
    print(args.output / "viewer.html", flush=True)
    write_views(full, args.output, "full")
    write_views(sparse, args.output, "5hz")


if __name__ == "__main__":
    main()
