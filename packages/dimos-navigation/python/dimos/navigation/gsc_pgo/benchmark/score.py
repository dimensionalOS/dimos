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

"""Scores one pgo-eval run dir against its recording: GT error (final and live), AprilTag spread, closures, speed.

GT pose per keyframe comes from the recording's first `gt` spec that resolves:
  {"tf": [parent, child]}                   the recording's parent->child tf is the correction C(t); GT = C(t) * raw
  {"stream": S, "odom_stream": O}           C(t) = S(t) * O(t)^-1, interpolated at the keyframe and applied to its raw pose
    "direct": true                          the keyframe is placed on S at its own time instead (S is another odometry)
    "body_tf": true                         S is re-expressed in O's body frame through the static tf (Go2 L1 runs)
Both are re-anchored by heading at GT's first sample, so GT starts where the map starts.
final = the finished graph's keyframes after one fit to GT (similarity with `fit_scale`, the Go2 leg odometry's scale
error, else rigid). live = at each keyframe's creation, the map then published is fitted on its own (yaw + shift,
+ scale) and the robot (the newest keyframe) is scored, so a correct loop landing is not penalised.
"""

from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass
from functools import cache
import json
from pathlib import Path
import re
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp

from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.stream import Stream

# a.kf: ts, raw xyz + xyzw, corrected xyz + xyzw per keyframe
KEYFRAME = np.dtype([("ts", "<f8"), ("raw", "<f8", 7), ("corrected", "<f8", 7)])
# a.kf.closures, per keyframe of each published state: pre pose, id, ts, then the delta with post = delta * pre
CLOSURE_RECORD = np.dtype(
    [
        ("xyz", "<f4", 3),
        ("id", "<u4"),
        ("ts", "<f8"),
        ("q", "<f4", 4),
        ("dt", "<f4", 3),
        ("dq", "<f4", 4),
    ]
)


@dataclass(frozen=True)
class ScoreLimits:
    """The scores' limits, set by benchmark.py's flags."""

    # live error needs this many GT keyframes before a fit means anything
    min_live_keyframes: int
    # keyframes this far outside GT's time span get no GT
    gt_span_slack_s: float
    # a committed closure whose measured distance is this far from GT's counts as off (an estimate, not truth)
    closure_off_m: float
    # tag sightings this far apart start a new visit
    visit_gap_s: float
    # a closure whose final GNC weight is above this counts as kept (weights settle to 0 or 1, so any cut between works)
    kept_weight: float


def read_states(path: Path) -> list[tuple[float, np.ndarray]]:
    data, at, states = path.read_bytes(), 0, []
    while at + 12 <= len(data):
        ts = float(np.frombuffer(data, "<f8", 1, at)[0])
        count = int(np.frombuffer(data, "<u4", 1, at + 8)[0])
        states.append((ts, np.frombuffer(data, CLOSURE_RECORD, count, at + 12)))
        at += 12 + count * CLOSURE_RECORD.itemsize
    return states


def _unique(rows: Sequence[tuple[float, ...]]) -> np.ndarray:
    rows_array = np.array(rows, dtype=float)
    return rows_array[np.unique(rows_array[:, 0], return_index=True)[1]]


def _interp(table: np.ndarray, ts: np.ndarray) -> tuple[R, np.ndarray]:
    ts = np.clip(ts, table[0, 0], table[-1, 0])
    rotation = Slerp(table[:, 0], R.from_quat(table[:, 4:]))(ts)
    return rotation, np.stack(
        [np.interp(ts, table[:, 0], table[:, column]) for column in (1, 2, 3)], 1
    )


def _poses(store: SqliteStore, stream: str) -> np.ndarray:
    rows = []
    poses: Stream[Any] = store.stream(stream)
    for message in poses.order_by("ts"):
        pose = (
            message.data.pose
            if hasattr(message.data, "pose") and hasattr(message.data.pose, "position")
            else message.data
        )
        orientation = pose.orientation
        rows.append(
            (
                message.ts,
                pose.position.x,
                pose.position.y,
                pose.position.z,
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            )
        )
    return _unique(rows)


def _child_frame(store: SqliteStore, stream: str) -> str:
    return next(iter(store.stream(stream).order_by("ts").limit(1))).data.child_frame_id


@cache
def _static_tf(db: str) -> dict[tuple[str, str], tuple[R, np.ndarray]]:
    """Every tf edge's first sample, both ways: (from, to) -> (rotation, translation) of `to` in `from`."""
    edges: dict[tuple[str, str], tuple[R, np.ndarray]] = {}
    with SqliteStore(path=db) as store:
        tf: Stream[Any] = store.stream("tf")
        for message in tf.order_by("ts"):
            for tr in message.data.transforms:
                parent, child = tr.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/")
                if (parent, child) not in edges:
                    translation, orientation = tr.translation, tr.rotation
                    rotation = R.from_quat(
                        [orientation.x, orientation.y, orientation.z, orientation.w]
                    )
                    edges[(parent, child)] = (
                        rotation,
                        np.array([translation.x, translation.y, translation.z]),
                    )
                    edges[(child, parent)] = (
                        rotation.inv(),
                        -rotation.inv().apply([translation.x, translation.y, translation.z]),
                    )
    return edges


def chain(db: Path, source: str, target: str) -> tuple[R, np.ndarray]:
    """Pose of `target` in `source` through the static tf, breadth first."""
    edges = _static_tf(str(db))
    paths = {source: (R.identity(), np.zeros(3))}
    frontier = [source]
    while frontier and target not in paths:
        frame = frontier.pop(0)
        for (parent, child), (rotation, translation) in edges.items():
            if parent == frame and child not in paths:
                base_rotation, base_translation = paths[frame]
                paths[child] = (
                    base_rotation * rotation,
                    base_translation + base_rotation.apply(translation),
                )
                frontier.append(child)
    if target not in paths:
        raise ValueError(f"no tf chain {source} -> {target} in {db}")
    return paths[target]


def _correction(
    spec: dict[str, Any], db: Path
) -> tuple[np.ndarray | dict[str, np.ndarray], str] | None:
    """(table or {corrected, odom} tables, description) for one gt spec, or None when the recording lacks it."""
    with SqliteStore(path=str(db)) as store:
        if "tf" in spec:
            parent, child = spec["tf"]
            tf: Stream[Any] = store.stream("tf")
            rows = [
                (
                    message.ts,
                    transform.translation.x,
                    transform.translation.y,
                    transform.translation.z,
                    *(getattr(transform.rotation, axis) for axis in "xyzw"),
                )
                for message in tf.tags(child_frame=child).order_by("ts")
                for transform in message.data.transforms
                if transform.frame_id.lstrip("/") == parent
                and transform.child_frame_id.lstrip("/") == child
            ]
            return (
                (_unique(rows), f"tf {parent}->{child} ({len(rows)} samples)")
                if len(rows) >= 2
                else None
            )
        if spec["stream"] not in store.list_streams():
            return None
        corrected, odom = _poses(store, spec["stream"]), _poses(store, spec["odom_stream"])
        if spec.get("body_tf"):
            sensor, body = (
                _child_frame(store, spec["stream"]),
                _child_frame(store, spec["odom_stream"]),
            )
            if sensor != body:
                body_rotation, body_translation = chain(db, sensor, body)
                sensor_rotation = R.from_quat(corrected[:, 4:])
                corrected[:, 1:4] += sensor_rotation.apply(body_translation)
                corrected[:, 4:] = (sensor_rotation * body_rotation).as_quat()
    description = f"stream {spec['stream']} ({len(corrected)} samples{', direct' if spec.get('direct') else ''})"
    if spec.get("direct"):
        return {"corrected": corrected, "odom": odom}, description
    odom_rotation, odom_translation = _interp(odom, corrected[:, 0])
    rotation = R.from_quat(corrected[:, 4:]) * odom_rotation.inv()
    translation = corrected[:, 1:4] - rotation.apply(odom_translation)
    return np.concatenate([corrected[:, :1], translation, rotation.as_quat()], 1), description


def gt_positions(
    specs: list[dict[str, Any]], db: Path, ts: np.ndarray, raw: np.ndarray, gt_span_slack_s: float
) -> tuple[np.ndarray, str] | None:
    """(N, 3) GT xyz per keyframe (NaN outside GT's span) and where it came from, or None without GT."""
    found = next(
        (
            correction
            for correction in (_correction(spec, db) for spec in specs)
            if correction is not None
        ),
        None,
    )
    if found is None:
        return None
    table, description = found
    if isinstance(table, dict):
        # GT = corrected(t) * (odom(t)^-1 * raw): the keyframe's small offset from the odometry carried onto the corrected pose
        corrected, odom = table["corrected"], table["odom"]
        c_rotation, c_translation = _interp(corrected, ts)
        o_rotation, o_translation = _interp(odom, ts)
        xyz = c_translation + c_rotation.apply(o_rotation.inv().apply(raw[:, :3] - o_translation))
        a_c_rotation, a_c_translation = _interp(corrected, corrected[:1, 0])
        a_o_rotation, a_o_translation = _interp(odom, corrected[:1, 0])
        anchor_rotation = a_c_rotation * a_o_rotation.inv()
        anchor_translation = a_c_translation - anchor_rotation.apply(a_o_translation)
        span = corrected
    else:
        c_rotation, c_translation = _interp(table, ts)
        xyz = c_rotation.apply(raw[:, :3]) + c_translation
        anchor_rotation, anchor_translation = _interp(table, table[:1, 0])
        span = table
    # re-anchor by heading only: another sensor's correction carries that sensor's mount tilt
    anchor_inv = R.from_euler("z", anchor_rotation.as_euler("ZYX")[:, 0]).inv()
    out = anchor_inv.apply(xyz - anchor_translation)
    out[(ts < span[0, 0] - gt_span_slack_s) | (ts > span[-1, 0] + gt_span_slack_s)] = np.nan
    return out, description


def fit(
    estimate: np.ndarray, target: np.ndarray, with_scale: bool
) -> tuple[Callable[[np.ndarray], np.ndarray], float]:
    """Rigid (with_scale: similarity) least-squares fit of estimate onto target: (map, scale)."""
    estimate_mean, target_mean = estimate.mean(0), target.mean(0)
    left_singular_vectors, singular_values, vt = np.linalg.svd(
        (estimate - estimate_mean).T @ (target - target_mean)
    )
    sign = np.diag([1, 1, np.sign(np.linalg.det(left_singular_vectors @ vt))])
    rotation = (left_singular_vectors @ sign @ vt).T
    scale = (
        (singular_values * np.diag(sign)).sum() / ((estimate - estimate_mean) ** 2).sum()
        if with_scale
        else 1.0
    )
    return (lambda points: scale * (rotation @ (points - estimate_mean).T).T + target_mean), scale


def fit_yaw(
    estimate: np.ndarray, target: np.ndarray, with_scale: bool
) -> Callable[[np.ndarray], np.ndarray]:
    """Gravity-aligned fit (yaw + shift, with_scale: + scale) of estimate onto target."""
    estimate_mean, target_mean = estimate.mean(0), target.mean(0)
    estimate_xy, target_xy = estimate[:, :2] - estimate_mean[:2], target[:, :2] - target_mean[:2]
    yaw = np.arctan2(
        (estimate_xy[:, 0] * target_xy[:, 1] - estimate_xy[:, 1] * target_xy[:, 0]).sum(),
        (estimate_xy * target_xy).sum(),
    )
    cos_yaw, sin_yaw = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[cos_yaw, -sin_yaw, 0], [sin_yaw, cos_yaw, 0], [0, 0, 1]])
    scale = (
        float(
            ((rotation @ (estimate - estimate_mean).T).T[:, :2] * target_xy).sum()
            / (estimate_xy**2).sum()
        )
        if with_scale
        else 1.0
    )
    return lambda points: scale * (rotation @ (points - estimate_mean).T).T + target_mean


def _published(
    states: list[tuple[float, np.ndarray]], kf: np.ndarray
) -> Iterator[tuple[float, int, R, np.ndarray, np.ndarray]]:
    """Per published state: (ts, newest keyframe, its correction rotation and shift, every keyframe's position then)."""
    raw = kf["raw"][:, :3]
    pos = raw.copy()
    for ts, rec in states:
        ids = rec["id"].astype(int)
        dq = R.from_quat(rec["dq"].astype(float))
        pos[ids] = dq.apply(rec["xyz"].astype(float)) + rec["dt"]
        newest = int(np.argmax(ids))
        rotation = (
            dq[newest]
            * R.from_quat(rec["q"][newest].astype(float))
            * R.from_quat(kf["raw"][ids[newest], 3:]).inv()
        )
        yield (
            ts,
            ids[newest],
            rotation,
            pos[ids[newest]] - rotation.apply(raw[ids[newest]]),
            pos.copy(),
        )


def live_error(
    kf: np.ndarray,
    states: list[tuple[float, np.ndarray]],
    gt: np.ndarray,
    with_scale: bool,
    min_live_keyframes: int,
) -> dict[str, Any]:
    ok = np.isfinite(gt[:, 0])
    raw = kf["raw"][:, :3]
    published = list(_published(states, kf))
    published_ts = np.array([event[0] for event in published])
    robot, whole_map, minute = [], [], []
    for keyframe_index in np.flatnonzero(ok):
        published_index = int(np.searchsorted(published_ts, kf["ts"][keyframe_index], "right")) - 1
        _, newest, rotation, shift, pos = (
            published[published_index]
            if published_index >= 0
            else (None, -1, R.identity(), np.zeros(3), raw)
        )
        current = pos[: keyframe_index + 1].copy()
        if newest < keyframe_index:
            # keyframes newer than the published state ride its newest correction
            current[newest + 1 :] = rotation.apply(raw[newest + 1 : keyframe_index + 1]) + shift
        sel = ok[: keyframe_index + 1]
        if sel.sum() < min_live_keyframes:
            continue
        align = fit_yaw(current[sel], gt[: keyframe_index + 1][sel], with_scale)
        errors = np.linalg.norm(align(current[sel]) - gt[: keyframe_index + 1][sel], axis=1)
        robot.append(errors[-1])
        whole_map.append(np.median(errors))
        minute.append(int((kf["ts"][keyframe_index] - kf["ts"][0]) // 60))
    robot_m, minutes = np.array(robot), np.array(minute)
    return {
        "robot_median_m": round(float(np.median(robot_m)), 3),
        "robot_p95_m": round(float(np.percentile(robot_m, 95)), 3),
        "map_median_m": round(float(np.median(whole_map)), 3),
        "fit": "yaw+shift+scale" if with_scale else "yaw+shift",
        "per_minute": [
            [int(minute_value), round(float(np.median(robot_m[minutes == minute_value])), 2)]
            for minute_value in np.unique(minutes)
        ],
    }


def tag_spread(
    kf: np.ndarray,
    states: list[tuple[float, np.ndarray]],
    db: Path,
    odom_stream: str,
    camera_frame: str,
    moving: list[int],
    visit_gap_s: float,
) -> dict[str, Any]:
    """AprilTag agreement: each tag's visits (one median position per visit) should land on one spot. Per tag, the RMS
    distance of its visit positions to their centroid; mean over tags seen on 2+ visits (m, lower = tighter).
      raw    every visit through the odometry alone
      final  every visit through the finished graph
      live   at each revisit, it and all earlier visits through the graph GSC had right then, averaged over revisits
      belief each visit through the correction GSC had at that moment
    Sightings are in the tf frame `camera_frame` (the recording's camera_frame in recordings.json)."""
    with SqliteStore(path=str(db)) as store:
        odom = _poses(store, odom_stream)
        mount_rotation, mount_translation = chain(
            db, _child_frame(store, odom_stream), camera_frame
        )
        april_tags: Stream[Any] = store.stream("raw_april_tags")
        sightings = [
            (message.ts, int(message.tags["marker_id"]), message.data.position)
            for message in april_tags.order_by("ts")
        ]
    raw_rotation = R.from_quat(kf["raw"][:, 3:])
    final_rotation = R.from_quat(kf["corrected"][:, 3:]) * raw_rotation.inv()
    final_translation = kf["corrected"][:, :3] - final_rotation.apply(kf["raw"][:, :3])
    # every published state's graph as a correction per keyframe it holds, in time order
    graphs: list[tuple[np.ndarray, R, np.ndarray]] = []
    for _, rec in states:
        ids = rec["id"].astype(int)
        delta = R.from_quat(rec["dq"].astype(float))
        rotation = delta * R.from_quat(rec["q"].astype(float)) * raw_rotation[ids].inv()
        translation = (
            delta.apply(rec["xyz"].astype(float)) + rec["dt"] - rotation.apply(kf["raw"][ids, :3])
        )
        order = np.argsort(kf["ts"][ids])
        graphs.append((kf["ts"][ids][order], rotation[order], translation[order]))
    graph_ts = np.array([entry[0] for entry in states])

    def through(state: int, ts: float, xyz: np.ndarray) -> np.ndarray:
        """xyz (raw world) at ts through published state `state`'s nearest keyframe (state < 0: none yet)."""
        if state < 0:
            return xyz
        times, rotation, translation = graphs[state]
        nearest_index = min(int(np.searchsorted(times, ts)), len(times) - 1)
        if nearest_index > 0 and ts - times[nearest_index - 1] < times[nearest_index] - ts:
            nearest_index -= 1
        moved: np.ndarray = rotation[nearest_index].apply(xyz) + translation[nearest_index]
        return moved

    def visits(rows: list[tuple[float, np.ndarray]]) -> list[list[tuple[float, np.ndarray]]]:
        out: list[list[tuple[float, np.ndarray]]] = []
        last: float | None = None
        for ts, xyz in rows:
            if last is None or ts - last > visit_gap_s:
                out.append([])
            out[-1].append((ts, xyz))
            last = ts
        return out

    def rms(centers: list[np.ndarray]) -> float:
        points = np.array(centers)
        return float(np.sqrt(np.mean(np.sum((points - points.mean(0)) ** 2, axis=1))))

    ts = np.array([sighting_ts for sighting_ts, _, _ in sightings])
    keep = np.array([marker_id not in moving for _, marker_id, _ in sightings], bool)
    keep &= (ts >= max(odom[0, 0], kf["ts"][0])) & (ts <= min(odom[-1, 0], kf["ts"][-1]))
    if not keep.any():
        return {
            name: {"mean_spread_m": None, "tags": {}} for name in ("raw", "final", "live", "belief")
        }
    ts, marker_ids = (
        ts[keep],
        [
            marker_id
            for (_, marker_id, _), keep_flag in zip(sightings, keep, strict=True)
            if keep_flag
        ],
    )
    camera = np.array(
        [
            [position.x, position.y, position.z]
            for (_, _, position), keep_flag in zip(sightings, keep, strict=True)
            if keep_flag
        ]
    )
    body_rotation, body_translation = _interp(odom, ts)
    raw = (body_rotation * mount_rotation).apply(camera) + body_rotation.apply(mount_translation)
    raw += body_translation
    final = Slerp(kf["ts"], final_rotation)(ts).apply(raw)
    final += np.stack([np.interp(ts, kf["ts"], final_translation[:, axis]) for axis in range(3)], 1)
    newest = np.searchsorted(graph_ts, ts) - 1
    belief = [
        through(state_index, sighting_ts, xyz)
        for state_index, sighting_ts, xyz in zip(newest, ts, raw, strict=True)
    ]
    positions: dict[str, dict[int, list[tuple[float, np.ndarray]]]] = {
        "raw": {},
        "final": {},
        "belief": {},
    }
    for name, xyzs in (("raw", raw), ("final", final), ("belief", belief)):
        for sighting_ts, marker_id, xyz in zip(ts, marker_ids, xyzs, strict=True):
            positions[name].setdefault(marker_id, []).append((sighting_ts, xyz))

    def spread(
        by_tag: dict[int, list[tuple[float, np.ndarray]]], live: bool = False
    ) -> dict[str, Any]:
        per_tag: dict[int, tuple[int, float]] = {}
        for marker_id, rows in by_tag.items():
            vs = visits(rows)
            if live:
                spreads = []
                for visit_index in range(1, len(vs)):
                    newest = int(np.searchsorted(graph_ts, vs[visit_index][-1][0])) - 1
                    spreads.append(
                        rms(
                            [
                                np.median([through(newest, ts, xyz) for ts, xyz in visit], axis=0)
                                for visit in vs[: visit_index + 1]
                            ]
                        )
                    )
                if spreads:
                    per_tag[marker_id] = (len(vs), float(np.mean(spreads)))
            elif len(vs) >= 2:
                per_tag[marker_id] = (
                    len(vs),
                    rms([np.median([xyz for _, xyz in visit], axis=0) for visit in vs]),
                )
        return {
            "mean_spread_m": round(
                float(np.mean([spread_m for _, spread_m in per_tag.values()])), 3
            )
            if per_tag
            else None,
            "tags": {
                str(marker_id): {"visits": visit_count, "spread_m": round(spread_m, 3)}
                for marker_id, (visit_count, spread_m) in sorted(per_tag.items())
            },
        }

    return {
        "raw": spread(positions["raw"]),
        "final": spread(positions["final"]),
        "live": spread(positions["raw"], live=True),
        "belief": spread(positions["belief"]),
    }


def summarize(log: str) -> dict[str, Any]:
    """The run's size, speed and per-job overshoots from pgo-eval's stderr."""
    summary: dict[str, Any] = {}
    if match := re.search(
        r"(\d+) scans, (\d+) keyframes, (\d+) closures, ([\d.]+)s data in ([\d.]+)s", log
    ):
        scans, keyframes, closures, data_s, wall_s = match.groups()
        summary = {"scans": int(scans), "keyframes": int(keyframes), "closures": int(closures)}
        summary |= {
            "data_s": float(data_s),
            "wall_s": float(wall_s),
            "x_real": round(float(data_s) / float(wall_s), 2),
        }
    if match := re.search(r"overshoots per LET \(jobs\): (.*)", log):
        summary["overshoots"] = {
            job: [int(overshoot_count), int(job_count)]
            for job, overshoot_count, job_count in re.findall(
                r"(\w+) (\d+) / (\d+)", match.group(1)
            )
        }
    return summary


def score_run(
    run: Path, recording: dict[str, Any], db: Path | None, limits: ScoreLimits
) -> dict[str, Any]:
    """Every score of one run dir (a.kf, a.kf.closures, a.json, solve.jsonl, run.log, summary.json)."""
    kf = np.fromfile(run / "a.kf", KEYFRAME)
    states = read_states(run / "a.kf.closures")
    edges = json.loads((run / "a.json").read_text()).get("committed_closure_edges", [])
    solves = (
        [
            json.loads(line)
            for line in (run / "solve.jsonl").read_text().splitlines()
            if line.strip()
        ]
        if (run / "solve.jsonl").is_file()
        else []
    )
    adopted = [solve for solve in solves if solve.get("converged")]
    out: dict[str, Any] = {
        "summary": (
            json.loads((run / "summary.json").read_text())
            if (run / "summary.json").is_file()
            else {}
        )
        | summarize((run / "run.log").read_text() if (run / "run.log").is_file() else ""),
        "committed": len(edges),
        "kept": sum(1 for edge in edges if (edge.get("gnc_weight") or 0) > limits.kept_weight),
        "solves": {
            "total": len(solves),
            "overshoots": sum(1 for solve in solves if solve.get("overshoot")),
            "kept_last": adopted[-1].get("kept") if adopted else None,
        },
    }
    if db is None or not db.is_file():
        return out | {"gt": None}
    scaled = bool(recording.get("fit_scale"))
    found = gt_positions(recording.get("gt", []), db, kf["ts"], kf["raw"], limits.gt_span_slack_s)
    # a GT source whose span misses every keyframe scores like no GT
    if found is not None and np.isfinite(found[0][:, 0]).any():
        gt, source = found
        ok = np.isfinite(gt[:, 0])
        align, scale = fit(kf["corrected"][ok, :3], gt[ok], scaled)
        final = np.linalg.norm(align(kf["corrected"][ok, :3]) - gt[ok], axis=1)
        # raw odometry under its own fit: the error GSC started from
        raw_align, _ = fit(kf["raw"][ok, :3], gt[ok], scaled)
        raw = np.linalg.norm(raw_align(kf["raw"][ok, :3]) - gt[ok], axis=1)
        out["gt"] = {
            "source": source,
            "final": {
                "median_m": round(float(np.median(final)), 3),
                "p95_m": round(float(np.percentile(final, 95)), 3),
                "scale": round(float(scale), 3),
            },
            "raw": {"median_m": round(float(np.median(raw)), 3)},
            "keyframes_with_gt": int(ok.sum()),
        }
        out["live_moment"] = live_error(kf, states, gt, scaled, limits.min_live_keyframes)
        off = [
            (
                abs(
                    np.linalg.norm(gt[edge["source_id"]] - gt[edge["target_id"]])
                    - scale * np.linalg.norm(edge["translation"])
                )
                > limits.closure_off_m,
                (edge.get("gnc_weight") or 0) > limits.kept_weight,
            )
            for edge in edges
            if ok[edge["source_id"]] and ok[edge["target_id"]]
        ]
        out["closure_gt"] = {
            "off_pct": round(100 * sum(off_flag for off_flag, _ in off) / len(off), 1)
            if off
            else None,
            "kept_off": sum(1 for off_flag, kept_flag in off if off_flag and kept_flag),
            "checked": len(off),
            "off_m": limits.closure_off_m,
        }
    if "tags" in recording:
        out["tags"] = tag_spread(
            kf,
            states,
            db,
            recording["odom"],
            recording["camera_frame"],
            recording["tags"].get("moving", []),
            limits.visit_gap_s,
        )
    return out
