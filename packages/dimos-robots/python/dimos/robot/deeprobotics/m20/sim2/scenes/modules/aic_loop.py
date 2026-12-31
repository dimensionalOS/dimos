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

"""The AIC loop (the city block of recording aic_loop1, rebuilt as a sim scene) as sim2 scene hardware. The scene is built once from the checkpoint ``.usdz`` with ``python -m dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop`` (see ``simplify.py`` for what is kept): MuJoCo's USD reader cannot load the whole block. The result lives in dimos's generated data folder, never in git."""

from __future__ import annotations

import argparse
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.hardware.hardware_module import Mounts
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20.sim2.scenes.aic_locations import (
    AIC_LOCATIONS,
    AIC_LOCATIONS_FILE,
    load_aic_locations,
)
from dimos.robot.deeprobotics.m20.sim2.scenes.colliders import ColliderPolicy
from dimos.robot.deeprobotics.m20.sim2.scenes.simplify import SCENE, Simplification, simplify_scene
from dimos.sim2.modules.scene import SimScene, SimSceneConfig
from dimos.sim2.scene import scene_usd
from dimos.simulation.sensors.airy.lidar import RETURNS as AIRY_RETURNS
from dimos.utils.data import get_data, get_generated_data_dir
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# How far (m) the Airy sees a dim (reference-reflectivity) target.
AIRY_DIM_RANGE_M = float(AIRY_RETURNS.detection_range(AIRY_RETURNS.reference_reflectivity))

# The aic_loop1 recording's dataset folder in dimos's data folder (get_data), which the walk comes from.
AIC_LOOP_DATASET = Path("lite_recorder/aic_loop1")
# The recording's sim scene checkpoint, published (bin/data-push) at version 3966 (2026-12-30: Jeff's bench and planter edits, looks published alongside it), every layer and asset its scene.usda names copied as they were. Same frame as the earlier v3189, v3692 and v3831 checkpoints.
AIC_LOOP_SOURCE = Path("6f4909e1a7f0607fd05c898782e82962/aic_loop1_v3966") / "scene.usda"
# The live scene's looks layers (textures, lamps, sky and RenderSettings, the files its scene.usda reaches, published with bin/data-push), what usdcam draws where the checkpoint draws flat: the same v3966 folder, its looks published alongside it.
AIC_LOOP_LOOKS = "6f4909e1a7f0607fd05c898782e82962/aic_loop1_v3966"
# The full visual scene, loaded only where a CameraRenderer choice needs it (the MuJoCo renderer; usdcam draws AIC_LOOP_LOOKS instead).
AIC_LOOP_DIR = "m20_sim2/aic_loop1_v3966"
# --colliders-only's output: the same square with every visual mesh and light dropped, what AicLoop serves by default (physics and the default lidar need no visuals).
AIC_LOOP_COLLIDERS_ONLY_DIR = "m20_sim2/aic_loop1_v3966_colliders_only"
# The recording's walk around the block (its camera's poses, in the scene's frame): the scene is kept along it, and mapped from it.
AIC_WALK = AIC_LOOP_DATASET / "sim_live" / "traj.npz"

# The spawn, from the scene's locations file (aic_loop_locations.toml); main() takes another with --locations.
ROBOT_OPEN = AIC_LOCATIONS.spawn


def m20_spawn_volume(
    margin_m: float,
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """The M20 body's bounds (its frame, meshes resolved), ``margin_m`` wider on every side."""
    from dimos.robot.deeprobotics.m20.sim2.modules.robot import M20BodyConfig
    from dimos.utils.usd_utils.pxr import layer_from, load_pxr

    pxr = load_pxr()
    body = M20BodyConfig().usd
    stage = pxr.Usd.Stage.Open(layer_from(pxr, body.usd, "the M20", body.asset_root))
    cache = pxr.UsdGeom.BBoxCache(
        pxr.Usd.TimeCode.Default(),
        [pxr.UsdGeom.Tokens.default_, pxr.UsdGeom.Tokens.render, pxr.UsdGeom.Tokens.proxy],
    )
    box = pxr.Gf.Range3d()
    for prim in stage.GetPseudoRoot().GetChildren():
        box.UnionWith(cache.ComputeWorldBound(prim).ComputeAlignedRange())
    lo, hi = box.GetMin(), box.GetMax()
    return (
        (lo[0] - margin_m, lo[1] - margin_m, lo[2] - margin_m),
        (hi[0] + margin_m, hi[1] + margin_m, hi[2] + margin_m),
    )


# The ground heightfield's sample spacing (m), coarser than colliders.py's default: raise it for an even lighter file (curbs smear over a wider slope), lower it for a robot that must feel a narrower curb.
AIC_LOOP_GROUND_SAMPLE_M = 0.2
# How many ground samples make one heightfield tile's side; a bigger tile means fewer tile prims for the same samples.
AIC_LOOP_GROUND_TILE_SAMPLES = 160

AIC_LOOP = Simplification(
    center=(ROBOT_OPEN.translate[0], ROBOT_OPEN.translate[1]),
    # the patrol's stops within one Airy range of robot_open, and the buildings a further Airy range out that the lidars and relocalization see from them
    half_size_m=2 * AIRY_DIM_RANGE_M,
    # visual meshes merged per material in squares an Airy range across, so its rays and the renderer test few meshes
    merge_cell_m=AIRY_DIM_RANGE_M,
    spawns=(ROBOT_OPEN,),
    spawns_root="/dimpi5_loop/spawns",
    # Moving cars and people are a later scene's (they are parked props here); the far skyline is past the square.
    drop=("/dimpi5_loop/far",),
    # The street, the lots and the dock become a coarse ground heightfield; every tree two boxes (trunk, canopy); every other car, pole, lamp, bench, planter, prop, building or wall one box each (etc.: anything else under /things or /buildings too), so almost nothing stays a hull.
    colliders=ColliderPolicy(
        rules=(
            ("/dimpi5_loop/ground/street/collision/*", "support"),
            ("/dimpi5_loop/ground/laid/collision/*", "support"),
            ("/dimpi5_loop/ground/dock/collision/*", "support"),
            ("/dimpi5_loop/things/tree_obj*/collision/*", "tree"),
            ("/dimpi5_loop/things/*", "box"),
            ("/dimpi5_loop/buildings/*", "box"),
        ),
        support_sample_m=AIC_LOOP_GROUND_SAMPLE_M,
        # A fixed sample count per tile side, so the tile stays the coarse one AIC_LOOP_GROUND_SAMPLE_M picked.
        support_tile_m=AIC_LOOP_GROUND_SAMPLE_M * AIC_LOOP_GROUND_TILE_SAMPLES,
    ),
)


def _aic_loop_path(scene_dir: str, build_hint: str) -> Path:
    path = get_generated_data_dir(scene_dir) / SCENE
    if not path.exists():
        raise FileNotFoundError(
            f"{path} is not built: run `python -m dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop{build_hint}` "
            f"(it reads {AIC_LOOP_SOURCE} in dimos's data folder)"
        )
    return path


def aic_loop_visual_path() -> Path:
    """The full visual scene's file: every CameraRenderer choice resolves this (cheap, no fetch), but only a chosen MuJoCo renderer reads it, so a missing file is not checked here (it surfaces, read, where that choice loads it)."""
    return get_generated_data_dir(AIC_LOOP_DIR) / SCENE


class AicLoopConfig(SimSceneConfig):
    # Physics and the default lidar cast on this: colliders only, lighter and faster to load than the full visual scene.
    usd: UsdModel = Field(
        default_factory=lambda: scene_usd(
            _aic_loop_path(AIC_LOOP_COLLIDERS_ONLY_DIR, " --colliders-only")
        ).with_hashes()
    )


class AicLoop(SimScene):
    """The AIC loop's square around robot_open: its streets, buildings, props and lamps, one spawn point (``robot_open``)."""

    config: AicLoopConfig
    # Named here, not read from the scene file, so a blueprint imports without the scene built.
    mounts = Mounts(robot_open=ROBOT_OPEN.path.lstrip("/"))


def walk_xy(trajectory: Path, spacing_m: float) -> NDArray[np.float64]:
    """The walk's points (x, y), one every ``spacing_m`` along it."""
    points = np.load(trajectory)["T_map_cam"][:, :2, 3]
    kept = [points[0]]
    for point in points[1:]:
        if np.linalg.norm(point - kept[-1]) >= spacing_m:
            kept.append(point)
    return np.asarray(kept)


def along_walk(how: Simplification, trajectory: Path) -> Simplification:
    """``how`` kept along the walk in ``trajectory``: everything within one Airy range of it (what the lidars see from it), in the square holding that."""
    walk = walk_xy(trajectory, how.walk_spacing_m or how.merge_cell_m / 2)
    low, high = walk.min(0) - AIRY_DIM_RANGE_M, walk.max(0) + AIRY_DIM_RANGE_M
    return replace(
        how,
        center=tuple((low + high) / 2),
        half_size_m=float((high - low).max() / 2),
        corridor=tuple(map(tuple, walk)),
        corridor_m=AIRY_DIM_RANGE_M,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source",
        type=Path,
        default=None,
        help=f"the scene checkpoint (default: {AIC_LOOP_SOURCE} in dimos's data folder)",
    )
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument(
        "--walk",
        type=Path,
        default=None,
        help=f"keep the scene along this walk (default: {AIC_WALK} in dimos's data folder)",
    )
    parser.add_argument(
        "--locations",
        type=Path,
        default=AIC_LOCATIONS_FILE,
        help="the scene's spawn (and named locations), as a TOML file",
    )
    parser.add_argument(
        "--spawn-margin",
        type=float,
        default=0.1,
        help="room (m) around the M20's own bounds in its spawn volume, so it fits as it settles and its legs swing",
    )
    parser.add_argument(
        "--colliders-only",
        action="store_true",
        help=f"drop every visual mesh and light, writing to {AIC_LOOP_COLLIDERS_ONLY_DIR} "
        "instead: what AicLoop serves by default, built for physics and the default (collider-cast) lidar",
    )
    parser.add_argument(
        "--ground-sample-m",
        type=float,
        default=AIC_LOOP_GROUND_SAMPLE_M,
        help="the ground heightfield's sample spacing (m): coarser is a lighter file, finer follows curbs closer",
    )
    parser.add_argument(
        "--ground-tile-samples",
        type=int,
        default=AIC_LOOP_GROUND_TILE_SAMPLES,
        help="ground samples per heightfield tile's side: more means fewer tile prims for the same samples",
    )
    args = parser.parse_args()
    out = args.out or get_generated_data_dir(
        AIC_LOOP_COLLIDERS_ONLY_DIR if args.colliders_only else AIC_LOOP_DIR
    )
    spawn = load_aic_locations(args.locations).spawn
    if spawn.path != ROBOT_OPEN.path:
        parser.error(
            f"{args.locations}'s spawn path {spawn.path} is not {ROBOT_OPEN.path}, "
            "the one AicLoop mounts the M20 at: move the spawn, keep its path"
        )
    low, high = m20_spawn_volume(args.spawn_margin)
    how = replace(
        along_walk(AIC_LOOP, args.walk.expanduser() if args.walk else get_data(AIC_WALK)),
        spawns=(replace(spawn, low=low, high=high),),
        visuals=not args.colliders_only,
        colliders=replace(
            AIC_LOOP.colliders,
            support_sample_m=args.ground_sample_m,
            # A fixed sample count per tile side, so the tile stays the coarse one --ground-sample-m picked.
            support_tile_m=args.ground_sample_m * args.ground_tile_samples,
        ),
    )
    source = args.source.expanduser() if args.source else get_data(AIC_LOOP_SOURCE)
    # a pinned checkpoint names its version and content hash beside its root layer
    manifest = source.parent / "MANIFEST.json"
    pinned = json.loads(manifest.read_text()) if manifest.exists() else {}
    logger.info(
        "AIC loop scene built",
        out=str(out),
        source=str(source),
        source_version=pinned.get("version"),
        source_sha256=pinned.get("sha256"),
        **simplify_scene(source, out, how),
    )


if __name__ == "__main__":
    main()
