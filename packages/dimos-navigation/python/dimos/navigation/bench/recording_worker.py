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

"""Run from the checkout under test, including revisions predating this benchmark."""

from __future__ import annotations

import os
from pathlib import Path
import sys
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner


def _route(
    planner: GlobalPlanner, start: PoseStamped, target: PoseStamped
) -> list[tuple[float, float]]:
    calculate = getattr(planner, "_calculate_path", None)
    if calculate is not None:
        path = calculate(target, start)
    else:
        # Older planners combined planning and motion. Stop before controller dispatch.
        from dimos.mapping.occupancy.path_resampling import smooth_resample_path

        goal = planner._find_safe_goal(target.position)
        raw = planner._find_wide_path(goal, start.position) if goal else None
        path = smooth_resample_path(raw, target, 0.1) if raw else None
    if path is None or isinstance(path, str):
        return []
    return [(p.x, p.y) for p in path.poses]


def _replay(source: Path, output: Path) -> None:
    # Load the revision's numeric stack only after setting CPU affinity.
    import numpy as np

    from dimos.core.coordination.blueprints import Blueprint
    from dimos.core.global_config import GlobalConfig
    from dimos.mapping.costmapper import Config, CostMapper
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.navigation.go2.loop_closure.module import PGOVoxelMapper, PGOVoxelMapperConfig
    from dimos.navigation.go2.loop_closure.pgo_map import PGOMap
    from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner
    from dimos.navigation.go2.replanning_a_star.module import (
        ReplanningAStarPlanner,
        ReplanningAStarPlannerConfig,
    )
    from dimos.robot.get_all_blueprints import get_blueprint_by_name

    blueprint = get_blueprint_by_name("unitree-go2")
    if not isinstance(blueprint, Blueprint):
        blueprint = blueprint.solidify()
    settings = GlobalConfig(**blueprint.global_config_overrides)
    args = {atom.module: atom.kwargs for atom in blueprint.active_blueprints}
    cfg = PGOVoxelMapperConfig(g=settings, **args[PGOVoxelMapper])
    nav = ReplanningAStarPlannerConfig(g=settings, **args[ReplanningAStarPlanner])
    # Use the actual costmap method without starting Module's RPC transport.
    cost = object.__new__(CostMapper)
    cost.config = Config(g=settings, **args[CostMapper])
    planner = GlobalPlanner(
        robot_width=nav.robot_width,
        robot_rotation_diameter=nav.robot_rotation_diameter,
        nerf_speed=nav.nerf_speed,
    )
    output.mkdir(parents=True, exist_ok=True)
    world = PGOMap(
        voxel_size=cfg.voxel_size,
        frame_id=cfg.frame_id,
        rebuild_cooldown_s=cfg.rebuild_cooldown_s,
        pgo=cfg.pgo,
    )
    try:
        with np.load(source / "frames.npz") as frames, (source / "points.bin").open("rb") as data:
            scans = zip(
                frames["ts"], frames["poses"], frames["lengths"], frames["goals"], strict=True
            )
            grid = None
            for i, (ts, pose, count, goals) in enumerate(scans):
                xyz = np.fromfile(data, "<f4", 3 * int(count)).reshape(int(count), 3)
                start = (
                    PoseStamped(*pose.tolist(), ts=float(ts)) if np.isfinite(pose).all() else None
                )
                rebuilt = world.add(PointCloud2.from_numpy(xyz, timestamp=float(ts)), start)
                if (rebuilt or (i + 1) % cfg.emit_every == 0) and world.pgo.n_keyframes:
                    grid = cost._calculate_costmap(world.global_map())
                    planner.handle_global_costmap(grid)
                valid = np.flatnonzero(np.isfinite(goals).all(axis=1))
                if not len(valid):
                    continue
                if start is None:
                    raise ValueError(f"Missing odometry for goal at scan {i}")
                if grid is None:
                    raise ValueError(f"No costmap published by scan {i + 1}")
                routes = {}
                for k in valid:
                    target = PoseStamped(*goals[k].tolist(), 0.0, ts=float(ts))
                    routes[str(k)] = np.asarray(_route(planner, start, target)).reshape(-1, 2)
                np.savez(
                    output / f"{i}.npz",
                    grid=grid.grid.astype(np.int8),
                    origin=[grid.origin.position.x, grid.origin.position.y],
                    resolution=grid.resolution,
                    **routes,
                )
    finally:
        world.dispose()


def main(cpu: int, output: Path, sources: list[Path]) -> None:
    # Open3D uses TBB, which sizes its thread pool from the available CPUs.
    if cpu >= 0:
        os.sched_setaffinity(0, {cpu})
    import dimos

    if not Path(dimos.__file__).resolve().is_relative_to(Path.cwd()):
        raise ImportError(f"Expected dimos from {Path.cwd()}, got {dimos.__file__}")
    # Prefer this build's message bindings and native A* over ignored checkout artifacts.
    build = Path(os.environ["PYTHONPATH"].split(os.pathsep)[0]) / "dimos"
    if (Path.cwd() / "packages/dimos-core").is_dir():
        dimos.__path__.remove(str(build))
        dimos.__path__.insert(0, str(build))
        from dimos.navigation.go2.replanning_a_star import min_cost_astar_ext

        if not Path(min_cost_astar_ext.__file__).resolve().is_relative_to(build):
            raise ImportError(f"Expected native A* from {build}, got {min_cost_astar_ext.__file__}")
    for source in sources:
        _replay(source, output / source.name)


if __name__ == "__main__":
    main(int(sys.argv[1]), Path(sys.argv[2]), list(map(Path, sys.argv[3:])))
