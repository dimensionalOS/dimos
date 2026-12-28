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

"""iSAM2 back-end baseline: GSC's keyframes and committed closures re-solved live by GTSAM iSAM2.

Reads a pgo-eval run dir (a.json keyframe_odometry, committed_closure_edges, closure_latency; solve.jsonl's stated
odometry error estimate; a.kf times) and replays it in time order: each keyframe's odometry between-factor when it
arrives, each closure when GSC committed it, at the covariance GSC solved it with (its fit covariance times its pass
group's 1 + sum of shared-scan correlations, re-scaled as later closures join), under a robust kernel on the whitened
residual. One iSAM2 update per event, default ISAM2Params. Writes a run dir the scorer and the replay page read.
Cauchy by default: its pull fades on a closure far off the map; Huber's stays constant, so many such closures
drag the map (huge_l1: Huber 107 m final median, Cauchy 12 m). Width: chi-square(6) at the GNC inlier probability.
gtsam 4.2: the 4.3.0 wheel's Cholesky throws IndeterminateLinearSystem on a plain odometry chain of these keyframes.

    uv run --no-project --python 3.11 --with gtsam==4.2 --with "numpy<2" --with scipy \
        python packages/dimos-navigation/python/dimos/navigation/gsc_pgo/benchmark/isam2_baseline.py <gsc run dir> <out run dir> [--kernel huber]
"""

import argparse
import json
from pathlib import Path
import shutil
import struct
import time
from typing import Any

import gtsam  # type: ignore[import-not-found,import-untyped]
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

KEYFRAME = np.dtype([("ts", "<f8"), ("raw", "<f8", 7), ("corrected", "<f8", 7)])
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
EDGE = np.dtype(
    [
        ("xyz", "<f4", 3),
        ("target_xyz", "<f4", 3),
        ("source_id", "<u4"),
        ("target_id", "<u4"),
        ("state", "<u4"),
        ("confidence", "<f4"),
        ("yank_z", "<f4"),
        ("ts", "<f8"),
    ]
)
COMMITTED, REJECTED, APPLIED = 2, 5, 6
# a pose's degrees of freedom (rotation, translation): the size of every factor's covariance
POSE_DOF = 6
# the first keyframe's prior: pins the map's origin to the odometry's
ANCHOR_SIGMA = 1e-6
# an odometry step's variance floor: keeps a standing-still step's covariance invertible
MIN_VARIANCE = 1e-12


def to_gtsam_frame(cov: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    """GSC's residual has translation in the from-frame; GTSAM's between-factor has it in the measurement's frame."""
    jacobian = np.eye(POSE_DOF)
    jacobian[3:, 3:] = rotation.T
    framed: np.ndarray = jacobian @ cov @ jacobian.T
    return framed


def shared_scans(first: tuple[int, int], second: tuple[int, int], half: int) -> float:
    """solve::shared_scans: correlation of two closures' errors from the scans they share (ends = target, source)."""

    def window(target: int) -> tuple[int, int]:
        return (max(target - half, 0), target + half)

    def inside(scan: int, scan_window: tuple[int, int]) -> bool:
        return scan_window[0] <= scan <= scan_window[1]

    first_window, second_window = window(first[0]), window(second[0])
    overlap = max(
        0, min(first_window[1], second_window[1]) + 1 - max(first_window[0], second_window[0])
    )
    first_alone, second_alone = (
        not inside(first[1], first_window),
        not inside(second[1], second_window),
    )
    both = (
        overlap
        + (first_alone and inside(first[1], second_window))
        + (second_alone and inside(second[1], first_window))
        + (first[1] == second[1] and first_alone and second_alone)
    )

    def size(scan_window: tuple[int, int], alone: bool) -> int:
        return scan_window[1] - scan_window[0] + 1 + alone

    return float(
        both / np.sqrt(size(first_window, first_alone) * size(second_window, second_alone))
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("gsc_run", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--kernel", choices=["huber", "cauchy"], default="cauchy")
    parser.add_argument(
        "--kernel-width",
        type=float,
        help="on the whitened residual norm (default: chi-square(6) at the GNC inlier probability)",
    )
    parser.add_argument(
        "--tail-updates",
        type=int,
        default=30,
        help="empty updates while the robot stands still after the data",
    )
    args = parser.parse_args()
    run, out = args.gsc_run, args.out
    run_output = json.loads((run / "a.json").read_text())
    config = run_output["config"]
    kf = np.fromfile(run / "a.kf", KEYFRAME)
    stated = json.loads((run / "solve.jsonl").read_text().splitlines()[0])[
        "odometry_error_estimate"
    ]
    odometry = [
        gtsam.Pose3(gtsam.Rot3(np.reshape(row[:9], (3, 3))), np.array(row[9:]))
        for row in run_output["keyframe_odometry"]
    ]
    closures = run_output["committed_closure_edges"]
    commit_ts = [lat["commit"][1] for lat in run_output["closure_latency"]]
    assert len(odometry) == len(kf) and len(closures) == len(commit_ts)
    width = args.kernel_width or float(
        np.sqrt(chi2.ppf(config["closure_gnc_inlier_probability"], POSE_DOF))
    )
    kernel = (
        gtsam.noiseModel.mEstimator.Huber
        if args.kernel == "huber"
        else gtsam.noiseModel.mEstimator.Cauchy
    ).Create(width)
    half = (
        int(np.ceil(1 + config["closure_target_extra_fraction"]))
        + config["closure_target_extra_keyframes"]
    )
    min_shift, min_turn = config["event_min_shift_m"], config["event_min_turn_rad"]

    events = sorted(
        [(float(timestamp), 0, keyframe_index) for keyframe_index, timestamp in enumerate(kf["ts"])]
        + [(timestamp, 1, closure_index) for closure_index, timestamp in enumerate(commit_ts)]
    )
    isam = gtsam.ISAM2(gtsam.ISAM2Params())
    estimate: Any = None
    added = 0
    factor_index: dict[int, int] = {}
    ends: list[tuple[int, tuple[int, int]]] = []
    scales: dict[int, float] = {}
    gaussian: dict[int, Any] = {}
    heard = np.zeros((0, 12))
    states: list[tuple[float, np.ndarray]] = []
    edge_records: list[tuple[float, int, int, float]] = []
    update_s: list[float] = []
    weights = [float("nan")] * len(closures)
    shown: list[int | None] = [None] * len(closures)

    def closure_factor(closure_index: int, scale: float) -> Any:
        closure = closures[closure_index]
        rotation = np.array(closure["rotation"])
        noise = gtsam.noiseModel.Gaussian.Covariance(
            to_gtsam_frame(np.array(closure["covariance"]) * scale, rotation)
        )
        measured = gtsam.Pose3(gtsam.Rot3(rotation), np.array(closure["translation"]))
        gaussian[closure_index] = noise
        return gtsam.BetweenFactorPose3(
            closure["target_id"],
            closure["source_id"],
            measured,
            gtsam.noiseModel.Robust.Create(kernel, noise),
        )

    def weight(closure_index: int) -> float:
        """The kernel's weight at the closure's whitened residual norm (its Mahalanobis distance) now."""
        factor = isam.getFactorsUnsafe().at(factor_index[closure_index])
        whitened = gaussian[closure_index].whiten(factor.unwhitenedError(estimate))
        return float(kernel.weight(np.linalg.norm(whitened)))

    def update(graph: Any, values: Any, remove: list[int]) -> Any:
        nonlocal estimate
        started = time.perf_counter()
        result = isam.update(graph, values, remove)
        estimate = isam.calculateEstimate()
        update_s.append(time.perf_counter() - started)
        return result

    def publish(ts: float, last: bool = False) -> None:
        """pgo-eval's dump: a state once any keyframe moved past the event thresholds since last published."""
        nonlocal heard
        poses = gtsam.utilities.extractPose3(estimate)[:added]
        shift = np.linalg.norm(poses[:, 9:] - heard[:, 9:], axis=1)
        turn = np.arccos(np.clip(((heard[:, :9] * poses[:, :9]).sum(1) - 1) / 2, -1, 1))
        if last or (len(poses) and (shift.max() > min_shift or turn.max() > min_turn)):
            states.append((ts, poses.copy()))
            heard = poses.copy()
        for closure_index in factor_index:
            weight_value = weight(closure_index)
            weights[closure_index] = weight_value
            state = APPLIED if weight_value >= 0.5 else REJECTED
            if shown[closure_index] != state:
                shown[closure_index] = state
                edge_records.append((ts, closure_index, state, weight_value))

    for ts, kind, idx in events:
        graph, values = gtsam.NonlinearFactorGraph(), gtsam.Values()
        remove: list[int] = []
        if kind == 0:
            keyframe_index = idx
            if keyframe_index == 0:
                graph.add(
                    gtsam.PriorFactorPose3(
                        0, odometry[0], gtsam.noiseModel.Isotropic.Sigma(POSE_DOF, ANCHOR_SIGMA)
                    )
                )
                values.insert(0, odometry[0])
            else:
                step = odometry[keyframe_index - 1].between(odometry[keyframe_index])
                distance = float(np.linalg.norm(step.translation()))
                turn = float(np.linalg.norm(gtsam.Rot3.Logmap(step.rotation())))
                # solve::motion_variances: (xy, z, yaw, tilt) of one keyframe step
                xy, z_variance, yaw, tilt = (
                    per_m * per_m * distance + per_rad * per_rad * turn for per_m, per_rad in stated
                )
                cov = to_gtsam_frame(
                    np.diag(np.maximum([tilt, tilt, yaw, xy, xy, z_variance], MIN_VARIANCE)),
                    step.rotation().matrix(),
                )
                graph.add(
                    gtsam.BetweenFactorPose3(
                        keyframe_index - 1,
                        keyframe_index,
                        step,
                        gtsam.noiseModel.Gaussian.Covariance(cov),
                    )
                )
                values.insert(keyframe_index, estimate.atPose3(keyframe_index - 1).compose(step))
            heard = np.vstack([heard, gtsam.utilities.extractPose3(values)])
            added += 1
        else:
            closure = closures[idx]
            assert max(closure["source_id"], closure["target_id"]) < added, (
                "closure committed before its keyframes"
            )
            ends.append((idx, (closure["target_id"], closure["source_id"])))
            edge_records.append((ts, idx, COMMITTED, float("nan")))
            # pass groups: every committed closure's covariance times 1 + its shared-scan correlations with the others
            readded = []
            for closure_index, scan_ends in ends:
                scale = 1.0 + sum(
                    shared_scans(scan_ends, other_scan_ends, half)
                    for other_closure_index, other_scan_ends in ends
                    if other_closure_index != closure_index
                )
                if scales.get(closure_index) != scale:
                    if closure_index in factor_index:
                        remove.append(factor_index[closure_index])
                    scales[closure_index] = scale
                    readded.append(closure_index)
                    graph.add(closure_factor(closure_index, scale))
        result = update(graph, values, remove)
        new_indices = list(result.getNewFactorsIndices())
        if kind == 1:
            for closure_index, new_factor_index in zip(readded, new_indices, strict=False):
                factor_index[closure_index] = new_factor_index
        publish(ts)

    # the robot stands still after the data (pgo-eval's stationary tail): iSAM2 keeps relinearizing
    for tail_update_index in range(args.tail_updates):
        update(gtsam.NonlinearFactorGraph(), gtsam.Values(), [])
        publish(
            kf["ts"][-1] + tail_update_index + 1,
            last=tail_update_index == args.tail_updates - 1,
        )
    write_run(run, out, run_output, kf, states, edge_records, weights, args, width, update_s)


def quaternions(poses: np.ndarray) -> np.ndarray:
    xyzw: np.ndarray = Rotation.from_matrix(poses[:, :9].reshape(-1, 3, 3)).as_quat()  # x, y, z, w
    return xyzw


def write_run(
    run: Path,
    out: Path,
    run_output: dict[str, Any],
    kf: np.ndarray,
    states: list[tuple[float, np.ndarray]],
    edge_records: list[tuple[float, int, int, float]],
    weights: list[float],
    args: argparse.Namespace,
    width: float,
    update_s: list[float],
) -> None:
    out.mkdir(parents=True, exist_ok=True)
    final = states[-1][1]
    corrected = kf.copy()
    corrected["corrected"] = np.hstack([final[:, 9:], quaternions(final)])
    corrected.tofile(out / "a.kf")
    with open(out / "a.kf.closures", "wb") as closures_file:
        for ts, poses in states:
            rec = np.zeros(len(poses), CLOSURE_RECORD)
            rec["xyz"], rec["id"], rec["ts"] = (
                poses[:, 9:],
                np.arange(len(poses)),
                kf["ts"][: len(poses)],
            )
            rec["q"], rec["dq"] = quaternions(poses), [0, 0, 0, 1]
            closures_file.write(struct.pack("<dI", ts, len(rec)) + rec.tobytes())
    closures = run_output["committed_closure_edges"]
    times = np.array([published_state[0] for published_state in states])
    edges = np.zeros(len(edge_records), EDGE)
    for edge_row, (ts, closure_index, state, weight_value) in zip(edges, edge_records, strict=True):
        poses = states[max(0, int(np.searchsorted(times, ts, "right")) - 1)][1]
        source, target = closures[closure_index]["source_id"], closures[closure_index]["target_id"]
        edge_row["xyz"] = poses[source, 9:] if source < len(poses) else np.nan
        edge_row["target_xyz"] = poses[target, 9:] if target < len(poses) else np.nan
        edge_row["source_id"], edge_row["target_id"], edge_row["state"] = (
            closures[closure_index]["source_id"],
            closures[closure_index]["target_id"],
            state,
        )
        edge_row["confidence"], edge_row["yank_z"], edge_row["ts"] = (
            1.0 if np.isnan(weight_value) else weight_value,
            np.nan,
            ts,
        )
    edges.tofile(out / "a.kf.edges")
    head = {
        key: run_output[key]
        for key in ("db", "odom_stream", "lidar_stream", "odom_frame", "lidar_frame")
    }
    isam2 = dict(
        kernel=args.kernel,
        kernel_width=width,
        relinearize_threshold="default",
        relinearize_skip="default",
        tail_updates=args.tail_updates,
        from_run=str(run),
        update_median_s=float(np.median(update_s)),
        update_max_s=float(np.max(update_s)),
        update_total_s=float(np.sum(update_s)),
    )
    edges_out = [
        dict(closure, gnc_weight=weight_value, robust_weight=weight_value)
        for closure, weight_value in zip(closures, weights, strict=True)
    ]
    (out / "a.json").write_text(
        json.dumps(
            head
            | dict(
                isam2=isam2,
                committed_closure_edges=edges_out,
                keyframes=len(kf),
                closures=len(closures),
            )
        )
    )
    summary = json.loads((run / "summary.json").read_text())
    (out / "summary.json").write_text(
        json.dumps(dict(summary, command=summary["command"] + ["# isam2_baseline"]), indent=1)
    )
    log = [
        line for line in (run / "run.log").read_text().splitlines() if "base_link from tf" in line
    ]
    data_s = float(kf["ts"][-1] - kf["ts"][0])
    log.append(
        f"isam2: 0 scans, {len(kf)} keyframes, {len(closures)} closures, {data_s:.1f}s data in {np.sum(update_s):.2f}s "
        f"(iSAM2 updates only; median {np.median(update_s) * 1e3:.1f} ms, max {np.max(update_s) * 1e3:.0f} ms)"
    )
    log.append(
        f"isam2: {args.kernel} k={width:.3f}, {sum(weight_value >= 0.5 for weight_value in weights)} of {len(weights)} closures at weight >= 0.5, "
        f"{len(states)} published states"
    )
    (out / "run.log").write_text("\n".join(log) + "\n")
    print("\n".join(log[-2:]))
    shutil.copy(run / "config.json", out / "config.json")


if __name__ == "__main__":
    main()
