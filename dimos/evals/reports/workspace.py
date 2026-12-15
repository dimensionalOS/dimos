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

"""Inspect a trusted Desktop recording. A provider receipt is not a physical grade."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np

from dimos.evals.environments.lib.recorded_actions import recorded_actions
from dimos.imitation.dataprep.schema import Episode
from dimos.memory.cli.dataset import open_store
from dimos.memory.store.base import Store


def inspect_actions(store: Store, episode: Episode) -> dict[str, Any]:
    """Match receipts and rates by recording time. Keep gaps and partial events visible."""
    actions = recorded_actions(store, episode)
    names = set(store.list_streams())
    rows = []
    for a in actions:
        entry: dict[str, Any] = dict(
            run_id=a.run_id,
            step=a.step,
            request_id=a.request_id,
            source=a.source,
            candidate_sha256=a.candidate_sha256,
            result=a.result.model_dump(mode="json"),
            start_window_s=a.start_window_s,
            end_window_s=a.end_window_s,
            max_menu_gap_s=a.max_gap_s,
            streams=None,
        )
        rows.append(entry)
        if not a.start_window_s or not a.end_window_s:
            continue
        start = episode.start_ts + a.start_window_s[1]
        end = episode.start_ts + a.end_window_s[0]
        if end <= start:
            continue
        rates: dict[str, Any] = {}
        for key in (
            "workspace_estimate",
            "odom",
            "lio_sensor_odometry",
            "comparison_odom",
            "imu",
            "joint_state",
            "motor_command",
            "policy_command_record",
            "color_image",
            "left_wrist_image",
            "right_wrist_image",
            "workspace_depth",
            "lidar",
            "lidar_imu",
        ):
            if key not in names:
                continue
            window = store.streams[key].time_range(start, end)
            times = np.array([r.ts for r in window], dtype=np.float64)
            if not np.isfinite(times).all() or np.any(np.diff(times) < 0):
                raise ValueError(f"Invalid recording times on {key}")
            rates[key] = dict(
                samples=len(times),
                hz=len(times) / (end - start),
                max_gap_ms=float(np.diff(np.r_[start, times, end]).max() * 1000),
            )
        entry.update(streams=rates, observed_s=end - start)
    return dict(
        episode=episode.model_dump(mode="json", exclude={"success"}),
        available=sorted(names),
        actions=rows,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--start", type=float, help="Inclusive absolute recording time")
    parser.add_argument("--end", type=float, help="Inclusive absolute recording time")
    args = parser.parse_args()
    with open_store(args.recording.resolve(strict=True), decode_metadata=True) as store:
        if "action_menu" not in store.list_streams():
            raise ValueError("Expected the action_menu stream from a contextual task")
        menu = store.streams["action_menu"]
        episode = Episode(
            id=args.recording.stem,
            start_ts=menu.first().ts if args.start is None else args.start,
            end_ts=menu.last().ts if args.end is None else args.end,
        )
        report = inspect_actions(store, episode)
    print(json.dumps(report, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
