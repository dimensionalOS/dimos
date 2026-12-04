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

"""Fuse one walk into an 8 m window at 2 cm and write a viewer."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from dimos.mapping.metric.demo_fuse_surface import write_surface, write_viewer
from dimos.mapping.metric.surface import FusedSurface
from dimos.mapping.metric.sync import SceneSync
from dimos.mapping.metric.window import WindowMap, build_window


def _surface(window: WindowMap) -> FusedSurface:
    vertices = window.active_vertices
    triangles = window.active_triangles
    colors = window.active_colors
    if len(window.archived_vertices) and len(window.archived_triangles):
        offset = len(vertices)
        vertices = np.vstack((vertices, window.archived_vertices))
        triangles = np.vstack((triangles, window.archived_triangles + offset))
        colors = np.vstack((colors, window.archived_colors))
    return FusedSurface(vertices, triangles, window.trajectory, colors)


def main() -> None:
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    def _report(done: int, total: int) -> None:
        if done == total or done % 20 == 0:
            print(f"{done}/{total}", flush=True)

    with SceneSync(args.scene) as scene:
        window = build_window(scene, progress=_report)
    surface = _surface(window)
    write_surface(surface, args.output, "window")
    write_viewer(
        surface,
        args.output / "viewer.html",
        args.scene.stem + " window",
        places=window.places,
        place_edges=window.edges,
    )
    print(
        "active",
        len(window.active_vertices),
        "archived",
        len(window.archived_vertices),
        "places",
        len(window.places),
        "archived places",
        len(window.archived_places),
        "edges",
        len(window.edges),
        flush=True,
    )
    print(args.output / "viewer.html", flush=True)


if __name__ == "__main__":
    main()
