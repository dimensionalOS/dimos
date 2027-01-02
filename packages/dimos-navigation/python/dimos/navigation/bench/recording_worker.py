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

from copy import deepcopy
import json
import os
from pathlib import Path
import sys
from typing import TYPE_CHECKING, BinaryIO
from zlib import crc32

if TYPE_CHECKING:
    import numpy as np
    from numpy.typing import NDArray

    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
    from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner


# How far to move the map, in meters, to show how much a tiny change of the input alone does.
SHIFTS = ((0.0, 0.01),)


def shifted(grid: OccupancyGrid, dx: float, dy: float) -> OccupancyGrid:
    moved = deepcopy(grid)
    moved.origin.position.x += dx
    moved.origin.position.y += dy
    return moved


def _route(
    planner: GlobalPlanner, start: PoseStamped, target: PoseStamped
) -> list[tuple[float, float]]:
    path = planner._calculate_path(target, start)
    if path is None or isinstance(path, str):
        return []
    return [(pose.x, pose.y) for pose in path.poses]


def plans(
    planners: list[GlobalPlanner], start: PoseStamped, goals: NDArray[np.float64]
) -> dict[str, NDArray[np.float64]]:
    import numpy as np

    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

    routes = {}
    for horizon in np.flatnonzero(np.isfinite(goals).all(axis=1)):
        for shift, planner in enumerate(planners):
            target = PoseStamped(*goals[horizon].tolist(), 0.0, ts=start.ts)
            key = str(horizon) if shift == 0 else f"shift{shift}_{horizon}"
            routes[key] = np.asarray(_route(planner, start, target)).reshape(-1, 2)
    return routes


def read_scan(pipe: BinaryIO, checksum: int, scan: int) -> NDArray[np.float32]:
    import numpy as np

    size = pipe.read(4)
    length = int.from_bytes(size, "little")
    data = pipe.read(length)
    if len(size) != 4 or len(data) != length or crc32(data) != checksum:
        raise ValueError(f"Lidar differs from the reference input at scan {scan}")
    return np.frombuffer(data, dtype=np.float32).reshape(-1, 3).copy()


def _replay(source: Path, output: Path, noise: bool) -> None:
    # Load the revision's numeric stack only after setting CPU affinity.
    import numpy as np

    from dimos.core.coordination.blueprints import Blueprint
    from dimos.core.global_config import GlobalConfig
    from dimos.mapping.costmapper import Config, CostMapper
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.navigation.go2.loop_closure.module import (
        PGOVoxelMapper,
        PGOVoxelMapperConfig,
        _pgo_config,
    )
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
    settings = GlobalConfig(_env_file=None, **blueprint.global_config_overrides)
    args = {atom.module: atom.kwargs for atom in blueprint.active_blueprints}
    cfg = PGOVoxelMapperConfig(g=settings, **args[PGOVoxelMapper])
    nav = ReplanningAStarPlannerConfig(g=settings, **args[ReplanningAStarPlanner])
    # Use the actual costmap method without starting Module's RPC transport.
    cost = object.__new__(CostMapper)
    cost.config = Config(g=settings, **args[CostMapper])
    planners = [
        GlobalPlanner(
            robot_width=nav.robot_width,
            robot_rotation_diameter=nav.robot_rotation_diameter,
            nerf_speed=nav.nerf_speed,
        )
        for _ in range(1 + (len(SHIFTS) if noise else 0))
    ]
    output.mkdir(parents=True, exist_ok=True)
    world = PGOMap(
        voxel_size=cfg.voxel_size,
        frame_id=cfg.frame_id,
        rebuild_cooldown_s=cfg.rebuild_cooldown_s,
        pgo=_pgo_config(cfg),
    )
    try:
        with np.load(source / "frames.npz") as frames:
            scans = zip(
                frames["ts"],
                frames["poses"],
                frames["checksums"],
                frames["goals"],
                strict=True,
            )
            grid = None
            for scan, (ts, pose, checksum, goals) in enumerate(scans):
                xyz = read_scan(sys.stdin.buffer, checksum, scan + 1)
                start = (
                    PoseStamped(*pose.tolist(), ts=float(ts)) if np.isfinite(pose).all() else None
                )
                rebuilt = world.add(PointCloud2.from_numpy(xyz, timestamp=float(ts)), start)
                if (rebuilt or (scan + 1) % cfg.emit_every == 0) and world.pgo.n_keyframes:
                    grid = cost._calculate_costmap(world.global_map())
                    planners[0].handle_global_costmap(grid)
                    for planner, offset in zip(planners[1:], SHIFTS, strict=False):
                        planner.handle_global_costmap(shifted(grid, *offset))
                if not np.isfinite(goals).all(axis=1).any():
                    continue
                if start is None:
                    raise ValueError(f"Missing odometry for goal at scan {scan + 1}")
                # Before the first map the live planner returns no route for this trip.
                routes = plans(planners, start, goals)
                if grid is None:
                    np.savez_compressed(output / f"{scan}.npz", allow_pickle=False, **routes)
                else:
                    np.savez_compressed(
                        output / f"{scan}.npz",
                        grid=grid.grid.astype(np.int8),
                        origin=[grid.origin.position.x, grid.origin.position.y],
                        resolution=grid.resolution,
                        allow_pickle=False,
                        **routes,
                    )
            if sys.stdin.buffer.read(1):
                raise ValueError("Extra lidar scans after the last expected frame")
    finally:
        world.dispose()


def main(cpu: int, output: Path, source: Path, *, noise: bool) -> None:
    # Open3D uses TBB, which sizes its thread pool from the available CPUs.
    if cpu >= 0 and hasattr(os, "sched_setaffinity"):
        os.sched_setaffinity(0, {cpu})
    import dimos

    if not Path(dimos.__file__).resolve().is_relative_to(Path.cwd()):
        raise ImportError(f"Expected dimos from {Path.cwd()}, got {dimos.__file__}")
    # Prefer this build's message bindings and native A* over ignored checkout artifacts.
    build = Path(os.environ["PYTHONPATH"].split(os.pathsep)[0]) / "dimos"
    # Temporary folders can live under a symlink, e.g. /var on macOS.
    build = build.resolve()
    # Archives have no .git, so exclude any other editable checkout explicitly.
    dimos.__path__[:] = [
        str(build),
        *(folder for folder in dimos.__path__ if Path(folder).resolve().is_relative_to(Path.cwd())),
    ]
    from dimos.navigation.go2.replanning_a_star import min_cost_astar_ext

    if not Path(min_cost_astar_ext.__file__).resolve().is_relative_to(build):
        raise ImportError(f"Expected native A* from {build}, got {min_cost_astar_ext.__file__}")
    folder = output / source.name
    _replay(source, folder, noise)
    root = Path.cwd()
    imported = set()
    for module in tuple(sys.modules.values()):
        name = getattr(module, "__file__", None)
        if name:
            path = Path(name).resolve()
            if path.is_relative_to(root):
                imported.add(path.relative_to(root).as_posix())
    (folder / "imports.json").write_text(json.dumps(sorted(imported)), encoding="utf-8")


if __name__ == "__main__":
    main(
        int(sys.argv[1]),
        Path(sys.argv[2]),
        Path(sys.argv[3]),
        noise="--noise" in sys.argv[4:],
    )
