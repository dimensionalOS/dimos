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

"""Compare complete route segments to the same independent lidar evidence."""

from __future__ import annotations

import base64
from collections import Counter
from dataclasses import asdict, dataclass
from importlib.resources import files
import json
from math import dist
from pathlib import Path
from typing import Any

from jinja2 import Environment, FileSystemLoader
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.navigation.bench.recording_data import HORIZONS, Float
from dimos.navigation.bench.recording_worker import SHIFTS

RADIUS = 0.15
GOAL_TOLERANCE = 0.5


@dataclass(frozen=True)
class Route:
    outcome: str
    clearance: float | None = None
    column: list[float] | None = None
    error: float | None = None

    @property
    def reached(self) -> bool:
        return self.error is not None and self.error <= GOAL_TOLERANCE


def measure(path: Float, goal: Float, solid: Float) -> Route:
    if not len(path):
        return Route("no route")
    if not np.isfinite(path).all():
        raise ValueError("Non-finite planner coordinates")
    error = float(np.linalg.norm(goal - path[-1]))
    if not len(solid):
        return Route("no evidence", error=error)
    if len(path) == 1:
        path = np.repeat(path, 2, axis=0)
    # Project onto each segment, including its endpoints. Waypoints alone can miss a crossing.
    delta = np.diff(path, axis=0)
    offset = solid[:, None, :2] - path[:-1]
    length2 = np.maximum(1e-16, np.einsum("ij,ij->i", delta, delta))
    fraction = np.clip(np.einsum("ijk,jk->ij", offset, delta) / length2, 0, 1)
    offset -= fraction[:, :, None] * delta
    squared = np.einsum("ijk,ijk->ij", offset, offset).min(axis=1)
    j = squared.argmin()
    distance = float(np.sqrt(squared[j]))
    return Route("close" if distance < RADIUS else "clear", distance, solid[j].tolist(), error)


def changes(base: Route, new: Route) -> list[str]:
    """A trip can both gain or lose its destination and acquire a near miss."""
    result = []
    if new.outcome == "close" and base.outcome != "close":
        result.append("worse")
    elif base.outcome == "close" and new.outcome == "clear":
        result.append("better")
    if base.reached != new.reached:
        result.append("gained" if new.reached else "lost")
    return result


def score(folder: Path, base: Path, new: Path) -> list[dict[str, Any]]:
    rows = []
    with np.load(folder / "frames.npz") as frames, np.load(folder / "evidence.npz") as evidence:
        ts, goals, poses = frames["ts"], frames["goals"], frames["poses"]
        for key in evidence.files:
            i = int(key)
            solid = evidence[key]
            with np.load(base / f"{key}.npz") as left, np.load(new / f"{key}.npz") as right:
                map_changed = any(
                    not np.array_equal(left[name], right[name])
                    for name in ("grid", "resolution", "origin")
                )
                for k, seconds in enumerate(HORIZONS):
                    goal = goals[i, k]
                    if not np.isfinite(goal).all():
                        continue
                    old_path, new_path = left[str(k)], right[str(k)]
                    a, b = measure(old_path, goal, solid), measure(new_path, goal, solid)
                    events = changes(a, b)
                    shifts = [
                        changes(a, measure(left[f"shift{j}_{k}"], goal, solid))
                        for j in range(1, len(SHIFTS) + 1)
                    ]
                    rows.append(
                        dict(
                            recording=folder.name,
                            scan=i + 1,
                            ts=float(ts[i]),
                            time=float(ts[i] - ts[0]),
                            ahead=seconds,
                            start=poses[i, :2].tolist(),
                            goal=goal.tolist(),
                            orientation=poses[i, 3:].tolist(),
                            base=asdict(a),
                            new=asdict(b),
                            change=events[0] if events else "",
                            changes=events,
                            newly_close_to_unreached="worse" in events and not a.reached,
                            changed=map_changed or not np.array_equal(old_path, new_path),
                            shifts=shifts,
                            columns=len(solid),
                        )
                    )
    return rows


def image(data: NDArray[np.uint8], extension: str = ".png") -> str:
    import cv2

    params = (
        [cv2.IMWRITE_PNG_COMPRESSION, 4] if extension == ".png" else [cv2.IMWRITE_JPEG_QUALITY, 80]
    )
    ok, encoded = cv2.imencode(extension, data, params)
    if not ok:
        raise ValueError("Cannot encode report image")
    return base64.b64encode(encoded).decode("ascii")


def maps(left: Path, right: Path, row: dict[str, Any], spot: list[float] | None) -> list[str]:
    import cv2

    # Render the same world window on both sides, including detours and shifted origins.
    filename = f"{row['scan'] - 1}.npz"
    key = str(HORIZONS.index(row["ahead"]))
    start, goal = np.array(row["start"]), np.array(row["goal"])
    views = []
    with np.load(left / filename) as a, np.load(right / filename) as b:
        xy = np.vstack((start, goal, a[key], b[key]))
        center = (xy.min(0) + xy.max(0)) / 2
        scale = 480 / max(3.0, np.ptp(xy, axis=0).max() + 1.0)

        def pixels(points: Float) -> NDArray[np.int32]:
            return np.rint((points - center) * [scale, -scale] + [240, 240]).astype(np.int32)

        for grid in a, b:
            cost = grid["grid"]
            gray = np.where(cost < 0, 195, 253 - 2.15 * cost).astype(np.uint8)
            origin = pixels(grid["origin"])
            ratio = grid["resolution"] * scale
            matrix = np.array([[ratio, 0, origin[0]], [0, -ratio, origin[1]]])
            canvas = cv2.cvtColor(
                cv2.warpAffine(gray, matrix, (480, 480), flags=cv2.INTER_NEAREST, borderValue=195),
                cv2.COLOR_GRAY2BGR,
            )
            path = pixels(grid[key])
            blue = (197, 104, 0)
            if len(path):
                cv2.polylines(canvas, [path], False, blue, 5, cv2.LINE_AA)
            cv2.circle(canvas, tuple(pixels(start)), 8, blue, -1, cv2.LINE_AA)
            cv2.drawMarker(
                canvas, tuple(pixels(goal)), (50, 155, 20), cv2.MARKER_CROSS, 24, 5, cv2.LINE_AA
            )
            if spot is not None:
                point = tuple(pixels(np.array(spot[:2])))
                cv2.circle(canvas, point, round(RADIUS * scale), (48, 65, 241), 3, cv2.LINE_AA)
                cv2.circle(canvas, point, 4, (48, 65, 241), -1, cv2.LINE_AA)
            views.append(image(canvas))
    return views


def mark_column(
    view: NDArray[np.uint8], row: dict[str, Any], spot: list[float], camera: CameraInfo
) -> bool:
    """Approximate the body-height pixel using the Go2's nominal forward camera mount."""
    import cv2

    offset = np.r_[np.asarray(spot[:2]) - row["start"], 0.0]
    body = Rotation.from_quat(row["orientation"]).inv().apply(offset) - [0.30, 0.0, 0.0]
    if body[0] <= 0:
        return False
    xy = (-body[1:] / body[0]).reshape(1, 1, 2)
    x, y = cv2.fisheye.distortPoints(xy, camera.get_K_matrix(), camera.get_D_coeffs())[0, 0]
    if not (0 <= x < camera.width and 0 <= y < camera.height):
        return False
    point = round(x * view.shape[1] / camera.width), round(y * view.shape[0] / camera.height)
    cv2.circle(view, point, 17, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.circle(view, point, 17, (20, 220, 255), 2, cv2.LINE_AA)
    return True


def places(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Keep each example within half a metre of the worst one, without chaining."""
    examples = []
    for row in rows:
        for change in row["changes"]:
            if change in ("worse", "better"):
                side = row["new" if change == "worse" else "base"]
                where = side["column"][:2]
                rank = side["clearance"]
            else:
                missed = row["new" if change == "lost" else "base"]
                where = row["goal"]
                # No path first, then the greatest distance short of the destination.
                rank = -float("inf") if missed["error"] is None else -missed["error"]
            examples.append(dict(row, change=change, where=where, rank=rank))

    groups: list[dict[str, Any]] = []
    for example in sorted(examples, key=lambda r: (r["rank"], r["scan"], r["ahead"])):
        matches = [
            (dist(example["where"], group["where"]), i)
            for i, group in enumerate(groups)
            if group["recording"] == example["recording"] and group["change"] == example["change"]
        ]
        distance, index = min(matches, default=(float("inf"), -1))
        if distance > 0.5:
            groups.append(dict(**example, times=[]))
            index = len(groups) - 1
        groups[index]["times"].append((example["time"], example["scan"], example["ahead"]))
    for group in groups:
        group["times"].sort()
    return groups


def illustrate(
    path: Path, rows: list[dict[str, Any]], left: Path, right: Path
) -> list[dict[str, Any]]:
    import cv2

    changed = places(rows)
    if not changed:
        return []
    store = SqliteStore(path=path, immutable=True)
    try:
        camera = store.stream("color_image") if "color_image" in store.list_streams() else None
        calibration = files("dimos.robot.unitree.go2").joinpath("front_camera_720.yaml")
        info = CameraInfo.from_yaml(str(calibration))
        cards = []
        for row in changed:
            t = row["ts"]
            frame = None
            if camera is not None:
                frame = min(
                    camera.at(t, tolerance=0.12),
                    key=lambda sample: abs(sample.ts - t),
                    default=None,
                )
            side = row["new"] if row["change"] in {"worse", "gained"} else row["base"]
            spot = side["column"] if side["outcome"] == "close" else None
            view, lag, marked = None, None, False
            if frame is not None:
                raw = frame.data.to_opencv()
                photo = cv2.resize(
                    raw,
                    (560, round(560 * raw.shape[0] / raw.shape[1])),
                    interpolation=cv2.INTER_AREA,
                )
                if spot:
                    marked = mark_column(photo, row, spot, info)
                view = image(photo, ".jpg")
                lag = round((frame.ts - t) * 1000)
            cards.append(
                dict(
                    **row,
                    maps=maps(left, right, row, spot),
                    camera=view,
                    marked=marked,
                    lag=lag,
                    spot=spot,
                )
            )
        return cards
    finally:
        store.stop()


def counts(rows: list[dict[str, Any]]) -> Counter[str]:
    result = Counter(worse=0, better=0, lost=0, gained=0, checked=0, base=0, new=0)
    result["cases"] = len(rows)
    for row in rows:
        result.update(row["changes"] or ["unchanged"])
        a, b = row["base"]["outcome"], row["new"]["outcome"]
        result["checked"] += b in ("clear", "close")
        result["no_path"] += b == "no route"
        result["no_evidence"] += b == "no evidence"
        result["base"] += a == "close"
        result["new"] += b == "close"
        result["unreached"] += row["newly_close_to_unreached"]
    return result


def headline(total: Counter[str], spots: Counter[str], changed: bool) -> str:
    checked, cases = total["checked"], total["cases"]
    prefix = f"Checked {checked:,} of {cases:,} routes. "
    if checked * 2 < cases or not cases:
        prefix += "Too few routes to judge. "
        if not total["worse"]:
            return prefix.rstrip()
    if n := total["worse"]:
        risk = "1 new near miss" if n == 1 else f"{n:,} new near misses"
        count = spots["worse"]
        return prefix + f"{risk} within 15 cm at {count} {'places' if count != 1 else 'place'}."
    if n := total["lost"]:
        trips = "1 trip" if n == 1 else f"{n:,} trips"
        return prefix + f"No new near misses. {trips} can no longer reach the destination."
    if total["better"] or total["gained"]:
        return prefix + "No new near misses."
    if changed:
        return prefix + "Maps or paths changed. No changes in close calls or destinations reached."
    return prefix + "No difference in the maps and routes tested."


def write(
    out: Path,
    labels: tuple[str, ...],
    rows: list[dict[str, Any]],
    cards: list[dict[str, Any]],
    repairs: dict[str, int],
    *,
    untested: list[str] | None = None,
    skipped: list[str] | None = None,
) -> str:
    untested = untested or []
    skipped = skipped or []
    total = counts(rows)
    spots = Counter(worse=0, better=0, lost=0, gained=0)
    spots.update(card["change"] for card in cards)
    title = headline(total, spots, any(r.get("changed") for r in rows))
    noise = [
        dict(
            dx=dx,
            dy=dy,
            **Counter(event for r in rows for event in r["shifts"][j] or ["unchanged"]),
        )
        for j, (dx, dy) in enumerate(SHIFTS)
    ]
    table = {name: counts([r for r in rows if r["recording"] == name]) for name in repairs}
    env = Environment(loader=FileSystemLoader(Path(__file__).parent), autoescape=True)
    page = env.get_template("recording_template.html").render(
        recordings=table,
        skipped=skipped,
        untested=untested,
        title=title,
        labels=labels,
        total=total,
        spots=spots,
        noise=noise,
        repairs=repairs,
        cards=sorted(cards, key=lambda c: (c["rank"], c["recording"], c["scan"], c["ahead"])),
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(page, encoding="utf-8")
    out.with_suffix(".json").write_text(
        json.dumps(
            dict(
                title=title,
                labels=labels,
                repairs=repairs,
                total=total,
                places=spots,
                noise=noise,
                cases=rows,
                skipped=skipped,
                untested=untested,
            ),
            allow_nan=False,
        ),
        encoding="utf-8",
    )
    return title
