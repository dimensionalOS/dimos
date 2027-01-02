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

"""The AIC loop's premap for the sim, built once (``python -m dimos.robot.deeprobotics.m20.sim2.scenes.aic_premap``, into dimos's generated data folder, never git): the sim scene mapped by rays cast from the recording's own walk, as a lidar map of it is made, with the patrol's named locations on that walk at the ground's height."""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field, replace
from itertools import repeat
import os
from pathlib import Path
import shutil
import tempfile

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization.utils import map_cloud_stream, named_map_frame, stream_key
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.visualization_msgs.InteractiveMarkerUpdate import (
    InteractiveMarkerUpdate,
    named_pose,
)
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.sim2.constants import SQLITE_SIDECARS
from dimos.robot.deeprobotics.m20.sim2.scenes.aic_locations import (
    Location,
    load_aic_locations,
    walk_in_scene,
)
from dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop import (
    AIC_SCENES,
    AIC_WALK,
    AIRY_DIM_RANGE_M,
    PIM_AIC,
    AicScene,
)
from dimos.robot.deeprobotics.m20.sim2.scenes.premap_rays import PremapRaycaster
from dimos.robot.deeprobotics.m20.sim2.scenes.simplify import SCENE
from dimos.simulation.m20_sim.world import STAND_HEIGHT as M20_STAND_HEIGHT
from dimos.simulation.sensors.airy.pattern import AZIMUTH_STEPS, BEAMS, AiryPattern
from dimos.simulation.sim_world.body import COLLISION_GROUP
from dimos.utils.data import get_data, get_generated_data_dir
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

AIC_MAP_NAME = "aic_loop1"


def aic_premap(scene: AicScene) -> str:
    """Named after the scene's built folder, so each scene (and a rebuilt scene of a new version) has its own premap: of the colliders its scene module and the default lidar serve."""
    return f"{scene.colliders_only_dir}_premap.db"


# The default scene's (Pim's AIC).
AIC_PREMAP = aic_premap(PIM_AIC)


def airy_elevation_deg() -> tuple[float, float]:
    """The lowest and highest elevations (deg over the body's horizon) the M20's two Airys see: a sweep's beams turned by each lidar's mount."""
    beams = AiryPattern().directions(0, BEAMS * AZIMUTH_STEPS)
    up = np.concatenate(
        [
            Rotation.from_euler("xyz", mount).apply(beams)[:, 2]
            for mount in (constants.FRONT_LIDAR_RPY, constants.REAR_LIDAR_RPY)
        ]
    )
    low, high = np.degrees(np.arcsin([up.min(), up.max()]))
    return float(low), float(high)


@dataclass(frozen=True)
class MappingConfig:
    """How the scene is mapped: from every ``spacing_m`` of the walk at ``height_m`` over it, rays every ``step_deg`` out to ``range_m``, kept one point per ``voxel_m``; the defaults are the M20's Airys."""

    # How far apart the mapped viewpoints are along the walk; denser follows it more closely, at more casts.
    spacing_m: float = 1.0
    # The Airys' height over the ground, the M20 standing.
    height_m: float = M20_STAND_HEIGHT + constants.FRONT_LIDAR_XYZ_M[2]
    # The Airy's own azimuth resolution (deg): one turn over its azimuth steps.
    step_deg: float = field(default_factory=lambda: np.degrees(2 * np.pi / AZIMUTH_STEPS))
    elevation_deg: tuple[float, float] = field(default_factory=airy_elevation_deg)
    range_m: float = AIRY_DIM_RANGE_M
    # One point kept per voxel of the nav stack's map, on its grid: 0.1 m points binned into its 0.08 m cells left empty columns and doubled cells on slopes, which the MLS planner read as edges.
    voxel_m: float = constants.VOXEL_SIZE_M
    # Every Nth azimuth and elevation step cast for the premap's own map (never the live lidar's, which keeps its full resolution); raise it only once a relocalization run confirms that coarser map still localizes.
    ray_subsample: int = 1


def walk_viewpoints(
    trajectory: Path,
    mapping: MappingConfig,
    caster: PremapRaycaster,
    walk_to_scene: NDArray[np.float64] | None = None,
) -> NDArray[np.float64]:
    """The recording's walk (the sim scene is kept along it) moved into the scene's frame by ``walk_to_scene``, every ``spacing_m``, at the lidar's height over the floor under it in the scene."""
    poses = walk_in_scene(trajectory, np.eye(4) if walk_to_scene is None else walk_to_scene)[
        :, :3, 3
    ]
    kept: list[NDArray[np.float64]] = []
    for point in poses:
        if not kept or np.linalg.norm(point[:2] - kept[-1][:2]) >= mapping.spacing_m:
            kept.append(point.copy())
    viewpoints = np.asarray(kept)
    # How far each pose is over the floor: a ray straight down (the scene casts from one origin at a time).
    down = np.array([[0.0, 0.0, -1.0]])
    drop = np.array([caster.cast(at[None], down)[0][0] for at in viewpoints])
    if (drop < 0).any():
        raise ValueError(
            f"{int((drop < 0).sum())} walk poses have no floor under them in the scene"
        )
    viewpoints[:, 2] += mapping.height_m - drop
    return viewpoints


def _cast_chunk_with(
    caster: PremapRaycaster,
    viewpoints: NDArray[np.float64],
    directions: NDArray[np.float64],
    range_m: float,
    voxel_m: float,
) -> set[tuple[int, int, int]]:
    """Every voxel ``caster`` sees from each of ``viewpoints``, cast in ``directions``."""
    voxels: set[tuple[int, int, int]] = set()
    for origin in viewpoints:
        distance, _ = caster.cast(np.broadcast_to(origin, directions.shape).copy(), directions)
        hit = (distance >= 0) & (distance <= range_m)
        points = origin + directions[hit] * distance[hit, None]
        voxels.update(map(tuple, np.floor(points / voxel_m).astype(np.int64)))
    return voxels


# One PremapRaycaster per pool worker process, loaded once and reused for every chunk that process is given.
_pool_caster: PremapRaycaster | None = None


def _init_pool_worker(scene: Path, cast_group: int) -> None:
    global _pool_caster
    caster = PremapRaycaster()
    caster.load(UsdModel.from_file(scene), cast_group=cast_group)
    _pool_caster = caster


def _cast_chunk(
    viewpoints: NDArray[np.float64],
    directions: NDArray[np.float64],
    range_m: float,
    voxel_m: float,
) -> set[tuple[int, int, int]]:
    assert _pool_caster is not None, "_init_pool_worker must run in this process first"
    return _cast_chunk_with(_pool_caster, viewpoints, directions, range_m, voxel_m)


def map_scene(
    caster: PremapRaycaster,
    viewpoints: NDArray[np.float64],
    mapping: MappingConfig,
    scene: Path | None = None,
    cast_group: int = COLLISION_GROUP,
    workers: int = 1,
) -> NDArray[np.float32]:
    """The points rays from ``viewpoints`` hit in the scene ``caster`` holds, one per voxel; ``workers`` > 1 splits them over a process pool instead (each worker loads its own copy of ``scene`` and ``cast_group``), since every viewpoint's cast is independent of the rest."""
    azimuth = np.arange(0.0, 2 * np.pi, np.radians(mapping.step_deg))[:: mapping.ray_subsample]
    elevation = np.radians(np.arange(*mapping.elevation_deg, mapping.step_deg))[
        :: mapping.ray_subsample
    ]
    az, el = (grid.ravel() for grid in np.meshgrid(azimuth, elevation))
    directions = np.column_stack((np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)))
    if workers <= 1 or len(viewpoints) <= 1:
        voxels = _cast_chunk_with(caster, viewpoints, directions, mapping.range_m, mapping.voxel_m)
    else:
        if scene is None:
            raise ValueError("workers > 1 needs scene, so each worker can load its own caster")
        chunks = np.array_split(viewpoints, min(workers, len(viewpoints)))
        voxels = set()
        with ProcessPoolExecutor(
            max_workers=len(chunks), initializer=_init_pool_worker, initargs=(scene, cast_group)
        ) as pool:
            for chunk_voxels in pool.map(
                _cast_chunk,
                chunks,
                repeat(directions),
                repeat(mapping.range_m),
                repeat(mapping.voxel_m),
            ):
                voxels.update(chunk_voxels)
    return ((np.array(sorted(voxels), dtype=np.float64) + 0.5) * mapping.voxel_m).astype(np.float32)


def _remove_db(path: Path) -> None:
    """``path``'s SQLite database and its sidecar files, nothing else beside it."""
    for suffix in ("", *SQLITE_SIDECARS):
        Path(f"{path}{suffix}").unlink(missing_ok=True)


def write_premap(out: Path, points: NDArray[np.float32], locations: dict[str, Location]) -> None:
    """A premap of ``points`` and ``locations`` at ``out``, written beside it first, so a failed write leaves the last good map."""
    frame = named_map_frame(AIC_MAP_NAME)
    out.parent.mkdir(parents=True, exist_ok=True)
    # a folder of its own per build, so builds running at once never touch each other's files
    staging = Path(tempfile.mkdtemp(prefix=f"{out.name}.building-", dir=out.parent))
    try:
        _write_and_publish(staging / out.name, out, points, locations, frame)
    finally:
        shutil.rmtree(staging, ignore_errors=True)


def _write_and_publish(
    building: Path,
    out: Path,
    points: NDArray[np.float32],
    locations: dict[str, Location],
    frame: str,
) -> None:
    with SqliteStore(path=str(building)) as store:
        cloud = PointCloud2.from_numpy(points, frame_id=frame, timestamp=0.0)
        store.stream(stream_key(map_cloud_stream(AIC_MAP_NAME)), PointCloud2).append(cloud, ts=0.0)
        named = InteractiveMarkerUpdate(
            [named_pose(name, where.pose(frame)) for name, where in locations.items()],
            server_id="aic_premap",
            seq_num=1,
        )
        store.stream(stream_key(f"{frame}/named_locations"), InteractiveMarkerUpdate).append(
            named, ts=0.0
        )
    # the last good map is replaced only once the new one is written
    _remove_db(out)
    for suffix in ("", *SQLITE_SIDECARS):
        written = Path(f"{building}{suffix}")
        if written.exists():
            written.replace(f"{out}{suffix}")


def build_aic_premap(
    scene: Path,
    trajectory: Path,
    out: Path,
    locations: dict[str, Location],
    mapping: MappingConfig | None = None,
    cast_group: int = COLLISION_GROUP,
    workers: int = 1,
    walk_to_scene: NDArray[np.float64] | None = None,
) -> dict[str, int]:
    """Map ``scene`` from the walk in ``trajectory`` into a new premap at ``out``, with ``locations`` as its named locations. ``cast_group`` must match what the live lidar casts on, or relocalization sees a map of surfaces it cannot hit. ``workers`` > 1 casts over a process pool (see ``map_scene``)."""
    mapping = mapping or MappingConfig()
    # MuJoCo's own ray casts a heightfield (ColliderPolicy's ground); Embree's RayScene cannot.
    caster = PremapRaycaster()
    caster.load(UsdModel.from_file(scene), cast_group=cast_group)
    viewpoints = walk_viewpoints(trajectory, mapping, caster, walk_to_scene)
    points = map_scene(
        caster, viewpoints, mapping, scene=scene, cast_group=cast_group, workers=workers
    )
    write_premap(out, points, locations)
    return {"viewpoints": len(viewpoints), "points": len(points), "locations": len(locations)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene",
        choices=sorted(AIC_SCENES),
        default="pim",
        help="which built scene of the block to map: pim (Pim's AIC, the default), pim_upgraded (its upgrade, with traffic) or v3966 (ours)",
    )
    parser.add_argument(
        "--trajectory",
        type=Path,
        default=None,
        help=f"the walk to map from (default: {AIC_WALK} in dimos's data folder)",
    )
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument(
        "--locations",
        type=Path,
        default=None,
        help="the named locations (patrol stops, charger) the premap carries and the walk's move into the scene's frame, as a TOML file (default: the scene's own)",
    )
    parser.add_argument(
        "--spacing",
        type=float,
        default=MappingConfig().spacing_m,
        help="metres between mapped viewpoints along the walk: denser follows it more closely, at more casts",
    )
    parser.add_argument(
        "--ray-subsample",
        type=int,
        default=MappingConfig().ray_subsample,
        help="cast only every Nth azimuth and elevation step for the premap's own map, never the live lidar's: "
        "check a relocalization run still works before raising this past 1",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=(os.cpu_count() or 2) // 2,
        help="process pool workers for the ray casts (1 runs serially); each loads its own copy of the scene, "
        "so leave cores free for whatever else shares the machine",
    )
    args = parser.parse_args()
    chosen = AIC_SCENES[args.scene]
    located = load_aic_locations(
        args.locations.expanduser() if args.locations else chosen.locations_file
    )
    out = args.out or get_generated_data_dir(aic_premap(chosen))
    scene = get_generated_data_dir(chosen.colliders_only_dir) / SCENE
    logger.info(
        "AIC premap built",
        out=str(out),
        workers=args.workers,
        **build_aic_premap(
            scene,
            args.trajectory.expanduser() if args.trajectory else get_data(AIC_WALK),
            out,
            located.locations,
            mapping=replace(
                MappingConfig(), spacing_m=args.spacing, ray_subsample=args.ray_subsample
            ),
            workers=args.workers,
            walk_to_scene=located.walk_to_scene,
        ),
    )


if __name__ == "__main__":
    main()
