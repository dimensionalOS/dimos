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

"""Author's measurement notebook for the supplied bench. The selections are scene-specific.

Select the station and wall in the LiDAR frame. Separate loose objects by
proximity above the measured support. The fits determine the dimensions.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.perception.survey.calibration import Anchors, PhotoSet, measure_markers
from dimos.perception.survey.measure import (
    Arc,
    clusters,
    crop,
    fit_arc,
    fit_plane,
    footprint,
    parallel_faces,
)

Points = NDArray[np.float32]


def offsets(points: Points, axis: int, count: int, resolution: float = 0.002) -> list[float]:
    faces = parallel_faces(points, tuple(np.eye(3)[axis]), resolution_m=resolution)
    return sorted(f.center_m[axis] for f in faces[:count])


def capped_item(points: Points, side: Arc, table_z: float) -> dict[str, Any]:
    # The photos show a flat central disk on each cap. Select its interior
    # by the measured axis. The side can be denser than the top at any height.
    radial = np.linalg.norm(points[:, :2] - side.center_xy_m, axis=1)
    lid = fit_plane(points[radial < side.radius_m / 2])
    return dict(**side.model_dump(), height=lid.center_m[2] - table_z, cap=lid.model_dump())


def labels(survey: Path, tags: Path, capture: Path) -> list[dict[str, Any]]:
    # Read the print family and nominal widths. Both are independent checks
    # on the video-to-scan fit here. Do not rescale the survey to a marker.
    anchors = Anchors.model_validate(json.loads(tags.read_bytes())["anchors"])
    poses = PhotoSet.model_validate_json((survey / "photos.json").read_bytes())
    labels = []
    observed = measure_markers(capture, poses, anchors.family, (anchors.reference, anchors.verify))
    for key, marker in observed.items():
        corners = np.asarray(marker.corners_m)
        x, y, _ = corners[1] + corners[2] - corners[0] - corners[3]
        edges = np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1)
        labels.append(
            dict(
                id=key,
                xyz=corners.mean(axis=0).tolist(),
                yaw=float(np.arctan2(y, x)),
                nominal_m=anchors.width_m if key == anchors.reference else anchors.verify_width_m,
                measured_m=float(edges.mean()),
                sides_m=edges.tolist(),
                views=len(marker.observations),
                rejected_px=marker.rejected_px,
                worst_px=marker.worst_px,
            )
        )
    return labels


def measure(survey: Path, tags: Path, *, capture: Path | None = None) -> dict[str, Any]:
    points = np.load(survey / "points.npy", allow_pickle=False)
    room = crop(points, (-2.5, -1.7, -0.1), (2.5, 1.3, 3))
    floor = fit_plane(room[np.abs(room[:, 2]) < 0.003])
    wall = fit_plane(room[room[:, 1] > 1.185])
    sides = offsets(room, 0, 2)
    station = crop(points, (-0.72, -0.50, 0.60), (0.72, 0.50, 1.30))
    height = offsets(station, 2, 1)[0]
    top = station[(station[:, 2] > height - 0.065) & (station[:, 2] < height + 0.004)]
    span = [offsets(top, i, 2) for i in (0, 1)]
    # The exposed edge band extends to the underside. Isolate it from the apron.
    edge = top[(top[:, 1] < span[1][0] + 0.01) | (top[:, 1] > span[1][1] - 0.01)]
    bottom = float(np.percentile(edge[:, 2], 0.5))
    legs = crop(points, (-0.72, -0.5, 0.3), (0.72, 0.50, 0.62))
    legs_x, legs_y = [offsets(legs, i, 4) for i in (0, 1)]
    # Fit photos show three separated objects. The widest is the open tray.
    above = station[station[:, 2] > height + 0.005]
    groups = clusters(above, radius_m=0.025)[:3]
    tray, *rounds = sorted(groups, key=lambda g: np.ptp(g[:, :2], axis=0).max(), reverse=True)
    flask, puck = sorted(rounds, key=lambda g: g[:, 2].max(), reverse=True)
    body = tray[(tray[:, 2] > height + 0.023) & (tray[:, 2] < height + 0.085)]
    patch = footprint(body)
    c, s = np.cos(patch.yaw), np.sin(patch.yaw)
    # Four faces on each axis distinguish outside surfaces from clear opening.
    local = body.copy()
    local[:, :2] = body[:, :2] @ [[c, -s], [s, c]]
    left, il, ir, right = offsets(local, 0, 4)
    front, inner_front, inner_rear, rear = offsets(local, 1, 4)
    x, y = np.array([(left + right) / 2, (front + rear) / 2]) @ [[c, s], [-s, c]]
    # Query the full selection inside the measured opening. With high sides,
    # visible patches of the base can be disconnected from the walls.
    inside = (above[:, :2] - [x, y]) @ [[c, -s], [s, c]]
    base = above[(np.abs(inside) < np.array([ir - il, inner_rear - inner_front]) * 0.4).all(1)]
    base_plane = fit_plane(base)
    rim = tray[tray[:, 2] > height + 0.105]
    bottle = fit_arc(flask[(flask[:, 2] > height + 0.03) & (flask[:, 2] < height + 0.18)])
    spool = fit_arc(puck[puck[:, 2] < height + 0.034])
    face = crop(points, (-1.4, 0.91, 0.55), (0.21, 1.17, 2))
    strips = crop(points, (0.21, 0.91, 0.28), (1.4, 1.18, 2.3))
    front_trim = offsets(strips, 1, 1)[0]
    # Side returns separate adjacent strips. Infer the common width from
    # visible pairs because the far end of the last strip is occluded.
    edges = offsets(strips[strips[:, 1] > front_trim + 0.005], 0, 19)
    width = float(np.median(np.diff(edges)[::2]))
    return dict(
        floor=floor.model_dump(),
        wall=wall.model_dump(),
        sides=sides,
        bench=dict(x=span[0], y=span[1], bottom=bottom, top=height, legs_x=legs_x, legs_y=legs_y),
        tray=dict(
            x=x,
            y=y,
            yaw=patch.yaw,
            width=right - left,
            depth=rear - front,
            opening=[ir - il, inner_rear - inner_front],
            base=base_plane.center_m[2] - height,
            base_observation=base_plane.model_dump(),
            height=max(offsets(rim, 2, 2)) - height,
        ),
        bottle=capped_item(above, bottle, height),
        spool=capped_item(above, spool, height),
        labels=labels(survey, tags, capture or survey / "capture"),
        sign=dict(
            front=offsets(face, 1, 1)[0],
            low=np.percentile(face, 0.05, axis=0).tolist(),
            high=np.percentile(face, 99.95, axis=0).tolist(),
        ),
        battens=dict(
            front=front_trim,
            sides=[(x, x + width) for x in edges[::2]],
            top=float(np.percentile(strips[:, 2], 99.95)),
        ),
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("survey", type=Path)
    parser.add_argument("tags", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--capture", type=Path, help="Reuse an existing registered capture.")
    args = parser.parse_args()
    data = measure(args.survey, args.tags, capture=args.capture)
    args.output.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
