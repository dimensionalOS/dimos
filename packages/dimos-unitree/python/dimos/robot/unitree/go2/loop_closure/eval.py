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

"""Loop-closure tuning eval over the hk_village recordings; both totals are minimized.

- TOTAL_PGO_TIME (s): PGO wall-clock across all recordings
- TOTAL_SPREAD (m): sum of pairwise distances between PGO-corrected final
  marker positions sharing a marker_id, over all markers and recordings

Usage:
    uv run python -m dimos.robot.unitree.go2.loop_closure.eval
    uv run python -m dimos.robot.unitree.go2.loop_closure.eval b22392beae1b055743a00090317dc419/hk_village1
"""

from __future__ import annotations

import time
from typing import Any

import typer

from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.stream import Stream
from dimos.memory.transform import QualityWindow, SpeedLimit
from dimos.memory.type.observation import Observation
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image
from dimos.navigation.go2.loop_closure.pgo import PGO
from dimos.perception.fiducial.marker_transformer import DetectMarkers
from dimos.robot.unitree.go2.connection import _camera_info_static
from dimos.utils.data import get_data

DEFAULT_DATASETS = [
    "b22392beae1b055743a00090317dc419/hk_village1",
    "58acf7449bb1e9a0258f842113781ab7/hk_village2",
    "d575b524bf95a0f5c505d31d4b5eaac0/hk_village3",
    "7f63d0c2f642e4b2463ae9ed7a1c3faa/hk_village4",
    "0a9970fae362220d1e2d67ccb81ea0ec/hk_village5",
    "9637f2c78025d2eec238396a3697334a/hk_village6",
]


def _pairwise_sum(pts: list[tuple[float, float, float]]) -> float:
    """Sum of euclidean distances over all unordered pairs."""
    total = 0.0
    for i, a in enumerate(pts):
        for b in pts[i + 1 :]:
            dx, dy, dz = a[0] - b[0], a[1] - b[1], a[2] - b[2]
            total += (dx * dx + dy * dy + dz * dz) ** 0.5
    return total


def _eval_recording(
    name: str,
    *,
    marker_size: float,
    marker_max_speed: float,
    marker_max_rot_rate: float,
    marker_quality_window: float,
    marker_smoothing: float,
) -> tuple[float, float]:
    """Returns (pgo_time_s, spread_m) for one recording."""
    db_path = get_data(f"{name}.db")
    with SqliteStore(path=db_path, read_only=True) as store:
        lidar = store.streams.lidar

        t0 = time.perf_counter()
        graph = lidar.transform(PGO()).last().data
        pgo_time = time.perf_counter() - t0

        if "color_image" not in store.streams:
            return pgo_time, 0.0
        color_image = store.stream("color_image", Image)
        xf = DetectMarkers(
            camera_info=_camera_info_static(),
            marker_length_m=marker_size,
            smoothing_window=marker_smoothing,
        )
        pipeline: Stream[Image] = color_image.transform(
            QualityWindow(lambda img: img.sharpness, window=marker_quality_window)
        )
        if marker_max_speed > 0:
            pipeline = pipeline.transform(
                SpeedLimit(
                    max_mps=marker_max_speed,
                    max_dps=marker_max_rot_rate if marker_max_rot_rate > 0 else None,
                )
            )
        all_dets = pipeline.transform(xf).to_list()

        # Last (smoothed) detection per track.
        by_track: dict[int, Observation[Any]] = {}
        for d in all_dets:
            by_track[d.data.track_id] = d
        tracks = list(by_track.values())

        # PGO-correct each track's pose; group by marker_id.
        by_marker: dict[int, list[tuple[float, float, float]]] = {}
        for d in tracks:
            raw_tf = Transform(
                translation=d.data.center,
                rotation=d.data.orientation,
                frame_id="world",
                child_frame_id=f"marker_{d.data.marker_id}",
                ts=d.ts,
            )
            corrected = graph.correct(raw_tf)
            t = corrected.translation
            by_marker.setdefault(d.data.marker_id, []).append((t.x, t.y, t.z))

        spread = sum(_pairwise_sum(v) for v in by_marker.values())
        return pgo_time, spread


def main(
    datasets: list[str] = typer.Argument(
        None, help="Recordings to eval; defaults to hk_village1..6"
    ),
    marker_size: float = typer.Option(0.1, "--marker-size"),
    marker_max_speed: float = typer.Option(0.5, "--marker-max-speed"),
    marker_max_rot_rate: float = typer.Option(50.0, "--marker-max-rot-rate"),
    marker_quality_window: float = typer.Option(0.1, "--marker-quality-window"),
    marker_smoothing: float = typer.Option(7.5, "--marker-smoothing"),
) -> None:
    names = datasets or DEFAULT_DATASETS

    # Sequential: PGO and marker detection already saturate the cores.
    wall_start = time.perf_counter()
    results: dict[str, tuple[float, float]] = {}
    for name in names:
        print(f"eval {name}...")
        results[name] = _eval_recording(
            name,
            marker_size=marker_size,
            marker_max_speed=marker_max_speed,
            marker_max_rot_rate=marker_max_rot_rate,
            marker_quality_window=marker_quality_window,
            marker_smoothing=marker_smoothing,
        )
    wall = time.perf_counter() - wall_start

    total_pgo = 0.0
    total_spread = 0.0
    print()
    print(f"{'recording':<14}  {'pgo_time_s':>10}  {'spread_m':>10}")
    print("-" * 40)
    for name in names:
        pgo_time, spread = results[name]
        print(f"{name:<14}  {pgo_time:>10.2f}  {spread:>10.3f}")
        total_pgo += pgo_time
        total_spread += spread
    print("-" * 40)
    print(f"{'TOTAL':<14}  {total_pgo:>10.2f}  {total_spread:>10.3f}")
    print()
    print(f"TOTAL_PGO_TIME={total_pgo:.2f}")
    print(f"TOTAL_SPREAD={total_spread:.3f}")
    print(f"WALL_TIME={wall:.2f}")


if __name__ == "__main__":
    typer.run(main)
