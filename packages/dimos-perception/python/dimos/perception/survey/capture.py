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

"""Inspect a closed DimOS Mid360 / Point-LIO walk without starting an actuator."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from pydantic import BaseModel, ConfigDict

from dimos.core.packages import name_missing_package
from dimos.memory.cli.dataset import open_store
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


class Coverage(BaseModel):
    model_config = ConfigDict(frozen=True, allow_inf_nan=False)
    source: str
    frame: str
    count: int
    first_s: float
    last_s: float
    largest_gap_s: float
    mean_hz: float


class WalkReport(BaseModel):
    """All times are sensor stamps, not arrival times or phone time."""

    model_config = ConfigDict(frozen=True, allow_inf_nan=False)
    streams: dict[str, Coverage]
    overlap_s: float
    horizontal_span_m: float
    map_points: int
    map_extent_m: tuple[float, float, float]
    map_end_lag_s: float


def inspect_walk(
    recording: Path,
    *,
    prefix: str = "",
    odometry_stream: str = "odometry",
    max_gap_s: float | None = None,
) -> WalkReport:
    """Read original sensor stamps one frame at a time. Keep only the last map.

    Set odometry_stream to the recorded sensor pose channel under prefix.
    The optional maximum gap bounds each live sensor stream, not the decimated
    global map. The caller chooses tolerances for their recording profile.
    """
    if max_gap_s is not None and not 0 < max_gap_s < float("inf"):
        raise ValueError("A finite positive maximum sensor gap is required")
    streams: dict[str, Coverage] = {}
    low = np.full(2, np.inf)
    high = -low
    cloud: PointCloud2 | None = None
    child = None
    with name_missing_package("inspect a survey recording"):
        from dimos.mapping.relocalization.utils import find_stream

    with open_store(recording.resolve(strict=True), decode_metadata=True) as store:
        names = store.list_streams()
        for role, kind in (
            ("lidar_raw", PointCloud2),
            ("imu_raw", Imu),
            ("odometry", Odometry),
            ("global_map", PointCloud2),
        ):
            channel = odometry_stream if role == "odometry" else role
            key = find_stream(names, f"{prefix}/{channel}" if prefix else channel)
            if key is None:
                raise ValueError(f"Missing {channel}, recorded streams are {names}")
            frame = None
            first = last = gap = 0.0
            count = 0
            for row in store.streams[key]:
                msg = row.data
                if not isinstance(msg, kind) or not np.isfinite(msg.ts) or msg.ts <= 0:
                    raise ValueError(f"Invalid {role} sample or capture time")
                if not count:
                    frame, first = msg.frame_id, msg.ts
                elif msg.ts <= last:
                    raise ValueError(f"Non-increasing capture time on {role}")
                else:
                    gap = max(gap, msg.ts - last)
                if not frame or frame != msg.frame_id:
                    raise ValueError(f"Missing or changing frame on {role}")
                last = msg.ts
                count += 1
                if isinstance(msg, Odometry):
                    if child is None:
                        child = msg.child_frame_id
                    pos = msg.position.to_numpy()
                    q = msg.orientation
                    if (
                        not child
                        or child != msg.child_frame_id
                        or not np.isfinite(pos).all()
                        or not np.isclose(np.linalg.norm([q.w, q.x, q.y, q.z]), 1.0, atol=0.01)
                    ):
                        raise ValueError("Invalid odometry or changing sensor frame")
                    low = np.minimum(low, pos[:2])
                    high = np.maximum(high, pos[:2])
                elif isinstance(msg, Imu):
                    if not np.isfinite(
                        [msg.angular_velocity.to_numpy(), msg.linear_acceleration.to_numpy()]
                    ).all():
                        raise ValueError("Invalid inertial sample")
                elif isinstance(msg, PointCloud2):
                    if not len(msg):
                        raise ValueError(f"Empty {role} frame")
                    if role == "global_map":
                        cloud = msg
            if not frame or count < 2:
                raise ValueError(f"Need two or more {role} frames to check timing")
            if role != "global_map" and max_gap_s is not None and gap > max_gap_s:
                raise ValueError(f"{role} gap {gap:.4f} s exceeds {max_gap_s} s")
            streams[role] = Coverage(
                source=key,
                frame=frame,
                count=count,
                first_s=first,
                last_s=last,
                largest_gap_s=gap,
                mean_hz=(count - 1) / (last - first),
            )
    if cloud is None or cloud.frame_id != streams["odometry"].frame:
        raise ValueError("Expected a global map in the odometry frame")
    points = cloud.points_f32()
    if not np.isfinite(points).all():
        raise ValueError("Nonfinite global map")
    overlap = min(r.last_s for r in streams.values()) - max(r.first_s for r in streams.values())
    if overlap <= 0:
        raise ValueError("No shared capture interval. Check stream clocks")
    span = float(np.linalg.norm(high - low))
    if span <= 0:
        raise ValueError("No horizontal motion in the recording")
    return WalkReport(
        streams=streams,
        overlap_s=overlap,
        horizontal_span_m=span,
        map_points=len(points),
        map_extent_m=tuple(np.ptp(points, axis=0)),
        map_end_lag_s=streams["odometry"].last_s - cloud.ts,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--prefix", default="")
    parser.add_argument("--odometry-stream", default="odometry")
    parser.add_argument("--max-gap-s", type=float)
    args = parser.parse_args()
    print(
        inspect_walk(
            args.recording,
            prefix=args.prefix,
            odometry_stream=args.odometry_stream,
            max_gap_s=args.max_gap_s,
        ).model_dump_json(indent=2)
    )


if __name__ == "__main__":
    main()
