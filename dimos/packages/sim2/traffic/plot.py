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

"""A top-down check image of a traffic map (lanes with their wander bands, walkways, areas, crosswalks, parking spots, attractors, obstacles) and, if given, agents' trails."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from dimos.packages.sim2.traffic.map import TrafficMap


def _band(
    ax: object, line: NDArray[np.float64], half: NDArray[np.float64] | float, **style: object
) -> None:
    xy = line[:, :2]
    d = np.gradient(xy, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    n = np.c_[-d[:, 1], d[:, 0]] * np.broadcast_to(np.asarray(half, float), len(xy))[:, None]
    poly = np.vstack([xy + n, (xy - n)[::-1]])
    ax.fill(poly[:, 0], poly[:, 1], **style)  # type: ignore[attr-defined]


def plot_map(
    tmap: TrafficMap,
    out: Path | str,
    labels: tuple[NDArray[np.uint8], float, NDArray[np.float64]] | None = None,
    trails: dict[str, tuple[str, NDArray[np.float64]]] | None = None,
    region: tuple[float, float, float, float] | None = None,
    title: str = "",
) -> None:
    """Draw ``tmap`` (over the ground ``labels`` grid, cell size and origin, if given) with ``trails`` (agent -> (kind, (n, 2) xy)) to ``out``; ``region`` (x0, y0, x1, y1) zooms."""
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib.patches import Polygon
    import matplotlib.pyplot as plt

    plt.rcParams["font.family"] = ["Helvetica", "Arial", "sans-serif"]

    fig, ax = plt.subplots(figsize=(14, 14))
    if labels is not None:
        grid, cell, origin = labels
        colors = np.array(
            [[250, 250, 250], [150, 150, 158], [222, 214, 190], [175, 215, 160]], np.uint8
        )
        extent = (
            origin[0],
            origin[0] + grid.shape[0] * cell,
            origin[1],
            origin[1] + grid.shape[1] * cell,
        )
        ax.imshow(
            colors[grid].transpose(1, 0, 2), origin="lower", extent=extent, interpolation="nearest"
        )
    for area in tmap.areas:
        if area.area == "sidewalk":
            ax.add_patch(
                Polygon(area.outline[:, :2], closed=True, fill=False, ec="#a08850", lw=0.4)
            )
    for walk in tmap.crosswalks:
        ax.add_patch(
            Polygon(
                walk.outline[:, :2], closed=True, fc="white", ec="k", lw=0.6, hatch="//", alpha=0.8
            )
        )
    for lane in tmap.lanes:
        inferred = lane.source != "measured"
        _band(ax, lane.centerline, lane.wander, color="#3070d0", alpha=0.25, lw=0)
        xy = lane.centerline[:, :2]
        ax.plot(xy[:, 0], xy[:, 1], "--" if inferred else "-", color="#1040a0", lw=0.8)
        mid = len(xy) // 2
        if len(xy) > 3:
            ax.annotate(
                "",
                xy[min(mid + 1, len(xy) - 1)],
                xy[mid - 1],
                arrowprops={"arrowstyle": "->", "color": "#1040a0", "lw": 0.8},
            )
    for way in tmap.walkways:
        half = np.minimum(way.wander, way.width / 2 - 0.3)
        _band(ax, way.centerline, half, color="#e08020", alpha=0.3, lw=0)
        ax.plot(way.centerline[:, 0], way.centerline[:, 1], color="#c06010", lw=0.8)
    for spot in tmap.spots:
        length, width = spot.size
        c, s = np.cos(spot.heading), np.sin(spot.heading)
        corners = np.array(
            [
                [length / 2, width / 2],
                [-length / 2, width / 2],
                [-length / 2, -width / 2],
                [length / 2, -width / 2],
            ]
        )
        poly = corners @ np.array([[c, s], [-s, c]]) + spot.center[:2]
        ax.add_patch(
            Polygon(
                poly,
                closed=True,
                fc="#d03030" if spot.occupant else "#30b050",
                alpha=0.55,
                ec="k",
                lw=0.3,
            )
        )
    for place in tmap.attractors:
        ax.plot(*place.position[:2], "*", color="#8020c0", ms=7)
    if len(tmap.obstacles):
        for x, y, r in tmap.obstacles:
            ax.add_patch(plt.Circle((x, y), r, color="#404040", alpha=0.6, lw=0))
    if trails:
        colors = {
            "pedestrian": "#c01070",
            "jogger": "#ff3060",
            "group": "#7010c0",
            "car": "#004020",
        }
        for kind, xy in trails.values():
            ax.plot(xy[:, 0], xy[:, 1], "-", color=colors.get(kind, "k"), lw=1.0, alpha=0.9)
            ax.plot(*xy[-1], "o", color=colors.get(kind, "k"), ms=3)
    if region:
        ax.set_xlim(region[0], region[2])
        ax.set_ylim(region[1], region[3])
    ax.set_aspect("equal")
    ax.set_title(
        title
        or "traffic map: lanes (blue, band = wander), walkways (orange), spots (red taken / green free), crosswalks (hatched)",
        fontsize=9,
    )
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)
