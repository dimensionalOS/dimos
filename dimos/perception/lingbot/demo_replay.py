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

"""Run the actual replay stack through the GPU, native mapper and native planner."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from dataclasses import replace
import json
from pathlib import Path
import threading
import time
from typing import Any

from dimos_lcm.actionlib_msgs import GoalStatus
import numpy as np

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.transport_factory import make_transport
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Path import Path as NavPath
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.perception.lingbot.module import LingBotDepth
from dimos.perception.lingbot.replay import LingBotReplay
from dimos.robot.galaxea.r1pro.blueprints.navigation.r1pro_lingbot_replay import (
    r1pro_lingbot_replay,
)


class ReplayMeasurements:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._counts: dict[str, int] = {}
        self._latencies: list[float] = []
        self._latest_map = np.empty((0, 3), dtype=np.float32)
        self._max_path_length = 0
        self._nonzero_commands = 0
        self._statuses: list[int] = []
        self._last_command = [0.0, 0.0, 0.0]

    def cloud(self, cloud: PointCloud2) -> None:
        with self._lock:
            self._counts[cloud.frame_id] = self._counts.get(cloud.frame_id, 0) + 1
            self._latencies.append(time.time() - cloud.ts)

    def map(self, cloud: PointCloud2) -> None:
        points = cloud.points_f32().copy()
        with self._lock:
            self._latest_map = points

    def path(self, path: NavPath) -> None:
        with self._lock:
            self._max_path_length = max(self._max_path_length, len(path.poses))

    def command(self, twist: Twist) -> None:
        values = [twist.linear.x, twist.linear.y, twist.angular.z]
        with self._lock:
            self._last_command = values
            self._nonzero_commands += int(any(abs(value) > 1e-6 for value in values))

    def nav_status(self, status: GoalStatus) -> None:
        with self._lock:
            self._statuses.append(status.status)

    def save(self, output: Path, status: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            result = {
                "lingbot": status,
                "inferred_clouds_by_frame": dict(self._counts),
                "cloud_latency_p50_p95_s": np.quantile(self._latencies, [0.5, 0.95]).tolist()
                if self._latencies
                else [],
                "final_global_map_points": len(self._latest_map),
                "longest_path_points": self._max_path_length,
                "nonzero_follower_commands": self._nonzero_commands,
                "last_command_after_cancel": self._last_command,
                "navigation_statuses": self._statuses,
            }
            output.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(output / "final_map.npz", points=self._latest_map)
            (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
            return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--worker-python", required=True)
    parser.add_argument("--source-dir")
    parser.add_argument("--cuda-home")
    parser.add_argument("--native-bin-dir", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-frames", type=int, default=256)
    parser.add_argument("--goal", type=float, nargs=2, metavar=("X", "Y"))
    args = parser.parse_args()
    blueprint = r1pro_lingbot_replay.solidify().global_config(
        viewer="none",
        serve_coordinator_rpc=False,
    )
    overrides: dict[str, dict[str, Any]] = {
        "lingbotdepth": {
            "checkpoint": str(args.checkpoint.resolve()),
            "worker_python": args.worker_python,
            "source_dir": args.source_dir,
            "cuda_home": args.cuda_home,
            "max_frames": args.max_frames,
        },
        "lingbotreplay": {"dataset": str(args.dataset.resolve())},
        "raytracingvoxelmap": {"global_emit_every": 1},
    }
    if args.native_bin_dir:
        for module, binary in (
            ("raytracingvoxelmap", "voxel_ray_tracing"),
            ("mlsplannernative", "mls_planner"),
        ):
            overrides.setdefault(module, {}).update(
                source_dir=None,
                build_command=None,
                executable=str((args.native_bin_dir / binary).resolve()),
            )
    blueprint = replace(
        blueprint,
        blueprints=tuple(
            replace(atom, kwargs={**atom.kwargs, **overrides.get(atom.module.name, {})})
            for atom in blueprint.blueprints
        ),
    )
    measurements = ReplayMeasurements()
    with ExitStack() as cleanup:
        coordinator = ModuleCoordinator.build(blueprint)
        cleanup.callback(coordinator.stop)
        for topic, message, callback in (
            ("inferred_cloud", PointCloud2, measurements.cloud),
            ("global_map", PointCloud2, measurements.map),
            ("path", NavPath, measurements.path),
            ("cmd_vel", Twist, measurements.command),
            ("nav_status", GoalStatus, measurements.nav_status),
        ):
            transport = make_transport(f"lingbot_replay/{topic}", message)
            transport.start()
            cleanup.callback(transport.stop)
            cleanup.callback(transport.subscribe(callback))
        source = coordinator.get_instance(LingBotReplay)
        mapper = coordinator.get_instance(LingBotDepth)
        planner = coordinator.get_instance(MLSPlannerNative)
        source.play()
        deadline = time.monotonic() + 180
        goal_sent = False
        while time.monotonic() < deadline:
            status = source.status()
            if status["error"]:
                raise RuntimeError(status["error"])
            if args.goal and not goal_sent and status["images"] >= 45:
                planner.go_to(PoseStamped(frame_id="odom", position=[*args.goal, 0.0]))
                goal_sent = True
            if status["finished"]:
                break
            time.sleep(0.2)
        else:
            raise TimeoutError("Replay did not finish in 180 seconds")
        # Allow the final inference and cancellation to drain before measuring.
        time.sleep(1.0)
        planner.stop_navigation()
        time.sleep(0.5)
        result = measurements.save(args.output, mapper.status())
        result["replay"] = status
        (args.output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
        if not result["inferred_clouds_by_frame"] or not result["final_global_map_points"]:
            raise RuntimeError("Replay produced no LingBot clouds or no native map")


if __name__ == "__main__":
    main()
