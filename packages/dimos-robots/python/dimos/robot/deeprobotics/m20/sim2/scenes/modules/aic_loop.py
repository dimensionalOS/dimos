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

"""The AIC block (the city block of recording aic_loop1) as sim2 scene hardware, from one of its published scenes: Pim's AIC (the default) or our v3966 rebuild. A scene is built once with ``python -m dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop --scene <pim|v3966>`` (see ``simplify.py`` for what is kept): MuJoCo's USD reader cannot load the whole block. The result lives in dimos's generated data folder, never in git."""

from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
import json
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.hardware.hardware_module import Mounts
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20.sim2.scenes.aic_locations import (
    AIC_LOCATIONS_FILE,
    AIC_LOOP_V3966_LOCATIONS_FILE,
    PIM_AIC_UPGRADED_LOCATIONS_FILE,
    AicLocations,
    load_aic_locations,
    walk_in_scene,
)
from dimos.robot.deeprobotics.m20.sim2.scenes.colliders import ColliderKind, ColliderPolicy
from dimos.robot.deeprobotics.m20.sim2.scenes.simplify import SCENE, Simplification, simplify_scene
from dimos.robot.deeprobotics.m20.sim2.scenes.spawn import Spawn
from dimos.sim2.modules.scene import SimScene, SimSceneConfig
from dimos.sim2.scene import scene_usd
from dimos.simulation.sensors.airy.lidar import RETURNS as AIRY_RETURNS
from dimos.utils.data import get_data, get_generated_data_dir
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# How far (m) the Airy sees a dim (reference-reflectivity) target.
AIRY_DIM_RANGE_M = float(AIRY_RETURNS.detection_range(AIRY_RETURNS.reference_reflectivity))

# The aic_loop1 recording's walk around the block (its camera's poses, in the recording's frame; a scene's locations file moves it into the scene's), published (bin/data-push): a scene is kept along it, and mapped from it.
AIC_WALK = Path("9d8a4af021344b0d37a60d719067b6c3/aic_loop1_walk") / "traj.npz"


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


@dataclass(frozen=True)
class AicScene:
    """One published scene of the AIC block: where it is, what usdcam draws, its locations file, and which of its own colliders become ground (the rest become boxes and hulls, colliders.py's ``auto``)."""

    # Names its builds in dimos's generated data folder.
    name: str
    # The published scene.usda (bin/data-push).
    source: Path
    # The published folder usdcam draws.
    looks: str
    locations_file: Path
    colliders: ColliderPolicy
    # Prims (and everything under them) left out of the build.
    drop: tuple[str, ...] = ()
    # The built scene's top prim name, when the source's collides with a nav frame (see Simplification.root_name).
    root_name: str = ""
    # The source's own spawn points (prim paths) the build keeps beside the robot's, where they are (the traffic's).
    kept_spawns: tuple[str, ...] = ()

    @property
    def visual_dir(self) -> str:
        """The full visual scene, built without --colliders-only (usdcam draws ``looks`` instead)."""
        return f"m20_sim2/{self.name}"

    @property
    def colliders_only_dir(self) -> str:
        """--colliders-only's output: every visual mesh and light dropped, what the scene module serves (physics and the default lidar need no visuals)."""
        return f"m20_sim2/{self.name}_colliders_only"

    @property
    def locations(self) -> AicLocations:
        return load_aic_locations(self.locations_file)


def _ground_policy(rules: tuple[tuple[str, ColliderKind], ...]) -> ColliderPolicy:
    # A fixed sample count per tile side, so the tile stays the coarse one AIC_LOOP_GROUND_SAMPLE_M picked.
    return ColliderPolicy(
        rules=rules,
        support_sample_m=AIC_LOOP_GROUND_SAMPLE_M,
        support_tile_m=AIC_LOOP_GROUND_SAMPLE_M * AIC_LOOP_GROUND_TILE_SAMPLES,
    )


# Pim's AIC (AIC.usdz, 2027-01-01), brightened for usdcam 0.2.25's lamps plus two lamps where real frames are brighter, no moving cars or people, published as one folder. Its colliders are its own simple guide shapes; its pavement becomes the ground heightfield.
PIM_AIC = AicScene(
    name="pim_aic_lit2",
    source=Path("05250c8b6750ed64ad2799e1b8f04d80/pim_aic_lit2") / "scene.usda",
    # The same scene with a RenderSettings for usdcam: its seven night suns cast no shadow, which kept two 720p cameras under 45 fps.
    looks="94443bb6ec390335772b72e051d39b76/pim_aic_lit2_looks",
    locations_file=AIC_LOCATIONS_FILE,
    colliders=_ground_policy((("/world/Pavement/*", "support"),)),
    # Its own top prim is "world", the nav stack's world frame.
    root_name="pim_aic",
)

# Our rebuild of the block, the recording's sim scene checkpoint at version 3966 (2026-12-30: Jeff's bench and planter edits, looks published alongside it), in the recording's own frame. Its street, lots and dock become the ground heightfield; every tree two boxes (trunk, canopy); every other thing or building one box each; the far skyline is left out.
AIC_LOOP_V3966 = AicScene(
    name="aic_loop1_v3966",
    source=Path("6f4909e1a7f0607fd05c898782e82962/aic_loop1_v3966") / "scene.usda",
    looks="6f4909e1a7f0607fd05c898782e82962/aic_loop1_v3966",
    locations_file=AIC_LOOP_V3966_LOCATIONS_FILE,
    colliders=_ground_policy(
        (
            ("/dimpi5_loop/ground/street/collision/*", "support"),
            ("/dimpi5_loop/ground/laid/collision/*", "support"),
            ("/dimpi5_loop/ground/dock/collision/*", "support"),
            ("/dimpi5_loop/things/tree_obj*/collision/*", "tree"),
            ("/dimpi5_loop/things/*", "box"),
            ("/dimpi5_loop/buildings/*", "box"),
        )
    ),
    drop=("/dimpi5_loop/far",),
)

PIM_AIC_UPGRADED = AicScene(
    name="pim_aic_upgraded_v2",
    source=Path("aefb11ad3fe4d43e330915c79aa9f1e7/pim_aic_upgraded_v2") / "scene.usda",
    # Self-contained (its looks, lights and the traffic's car and walker library), so usdcam draws the published scene itself.
    looks="aefb11ad3fe4d43e330915c79aa9f1e7/pim_aic_upgraded_v2",
    locations_file=PIM_AIC_UPGRADED_LOCATIONS_FILE,
    colliders=_ground_policy((("/aic/Pavement/*", "support"),)),
    # Its M20 spawn moves under the spawns folder (the locations file's), Pim's SidewalkStart is no spawn of ours, and the traffic map is read from the source.
    drop=("/aic/m20_sidewalk", "/aic/SidewalkStart", "/aic/traffic"),
    kept_spawns=("/aic/spawns/traffic",),
)

AIC_SCENES = {"pim": PIM_AIC, "pim_upgraded": PIM_AIC_UPGRADED, "v3966": AIC_LOOP_V3966}


def kept_spawns(scene: AicScene, source: Path) -> tuple[Spawn, ...]:
    """``scene``'s kept spawn points as the ``source`` has them: each one's place, heading and volume."""
    from dimos.sim2.scene import spawn_points
    from dimos.utils.usd_utils.pxr import load_pxr

    if not scene.kept_spawns:
        return ()
    pxr = load_pxr()
    # Payloads unloaded: the spawn points compose, the meshes never load.
    stage = pxr.Usd.Stage.Open(str(source), pxr.Usd.Stage.LoadNone)
    points = {f"/{point.frame}": point for point in spawn_points(stage)}
    transforms = pxr.UsdGeom.XformCache()
    kept = []
    for path in scene.kept_spawns:
        if path not in points:
            raise ValueError(f"{source} has no spawn point {path}")
        world = np.array(transforms.GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T
        point = points[path]
        x, y, z = (float(v) for v in world[:3, 3])
        kept.append(
            Spawn(
                path=path,
                translate=(x, y, z),
                low=point.low,
                high=point.high,
                yaw_deg=float(np.degrees(np.arctan2(world[1, 0], world[0, 0]))),
            )
        )
    return tuple(kept)


def simplification(
    scene: AicScene, walk: NDArray[np.float64], spawn: Spawn, kept: tuple[Spawn, ...] = ()
) -> Simplification:
    """How ``scene`` is cut down: everything within one Airy range of ``walk`` (x, y, in the scene's frame; what the lidars see from it), visual meshes merged per material in squares an Airy range across, the spawn under its own spawns folder."""
    low, high = walk.min(0) - AIRY_DIM_RANGE_M, walk.max(0) + AIRY_DIM_RANGE_M
    return Simplification(
        center=tuple((low + high) / 2),
        half_size_m=float((high - low).max() / 2),
        corridor=tuple(map(tuple, walk)),
        corridor_m=AIRY_DIM_RANGE_M,
        merge_cell_m=AIRY_DIM_RANGE_M,
        spawns=(spawn, *kept),
        spawns_root=spawn.path.rpartition("/")[0],
        drop=scene.drop,
        colliders=scene.colliders,
        root_name=scene.root_name,
    )


def _aic_scene_path(scene: AicScene) -> Path:
    path = get_generated_data_dir(scene.colliders_only_dir) / SCENE
    if not path.exists():
        name = next(key for key, value in AIC_SCENES.items() if value == scene)
        raise FileNotFoundError(
            f"{path} is not built: run `python -m dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop --scene {name} --colliders-only` "
            f"(it reads {scene.source} in dimos's data folder)"
        )
    return path


class AicLoopConfig(SimSceneConfig):
    # Physics and the default lidar cast on this: colliders only, lighter and faster to load than the full visual scene.
    usd: UsdModel = Field(default_factory=lambda: scene_usd(_aic_scene_path(PIM_AIC)).with_hashes())


class AicLoop(SimScene):
    """Pim's AIC block around robot_open: its streets, buildings, props and lamps, one spawn point (``robot_open``)."""

    config: AicLoopConfig
    # Named here, not read from the scene file, so a blueprint imports without the scene built.
    mounts = Mounts(robot_open=PIM_AIC.locations.spawn.path.lstrip("/"))


class AicLoopPimUpgradedConfig(SimSceneConfig):
    usd: UsdModel = Field(
        default_factory=lambda: scene_usd(_aic_scene_path(PIM_AIC_UPGRADED)).with_hashes()
    )


class AicLoopPimUpgraded(SimScene):
    """Pim's upgraded AIC block: its streets, buildings, props and lamps, the M20's spawn point (``robot_open``, on its WestWalk sidewalk) and the one its traffic mounts on (``traffic``, its origin the scene's)."""

    config: AicLoopPimUpgradedConfig
    mounts = Mounts(
        robot_open=PIM_AIC_UPGRADED.locations.spawn.path.lstrip("/"),
        traffic=PIM_AIC_UPGRADED.kept_spawns[0].lstrip("/"),
    )


class AicLoopV3966Config(SimSceneConfig):
    usd: UsdModel = Field(
        default_factory=lambda: scene_usd(_aic_scene_path(AIC_LOOP_V3966)).with_hashes()
    )


class AicLoopV3966(SimScene):
    """Our v3966 rebuild of the AIC block around robot_open, one spawn point (``robot_open``)."""

    config: AicLoopV3966Config
    mounts = Mounts(robot_open=AIC_LOOP_V3966.locations.spawn.path.lstrip("/"))


def walk_xy(
    trajectory: Path, walk_to_scene: NDArray[np.float64], spacing_m: float
) -> NDArray[np.float64]:
    """The walk's points (x, y) in the scene's frame, one every ``spacing_m`` along it."""
    points = walk_in_scene(trajectory, walk_to_scene)[:, :2, 3]
    kept = [points[0]]
    for point in points[1:]:
        if np.linalg.norm(point - kept[-1]) >= spacing_m:
            kept.append(point)
    return np.asarray(kept)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene",
        choices=sorted(AIC_SCENES),
        default="pim",
        help="which published scene of the block to build: pim (Pim's AIC, the default), pim_upgraded (its upgrade, with traffic) or v3966 (ours)",
    )
    parser.add_argument(
        "--source",
        type=Path,
        default=None,
        help="the scene's root layer (default: the scene's published scene.usda in dimos's data folder)",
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
        default=None,
        help="the scene's spawn, named locations and walk transform, as a TOML file (default: the scene's own)",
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
        help="drop every visual mesh and light: what the scene module serves, built for physics and the default (collider-cast) lidar",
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
    scene = AIC_SCENES[args.scene]
    out = args.out or get_generated_data_dir(
        scene.colliders_only_dir if args.colliders_only else scene.visual_dir
    )
    located = load_aic_locations(
        args.locations.expanduser() if args.locations else scene.locations_file
    )
    if located.spawn.path != scene.locations.spawn.path:
        parser.error(
            f"the spawn path {located.spawn.path} is not {scene.locations.spawn.path}, "
            "the one the scene module mounts the M20 at: move the spawn, keep its path"
        )
    low, high = m20_spawn_volume(args.spawn_margin)
    walk = walk_xy(
        args.walk.expanduser() if args.walk else get_data(AIC_WALK),
        located.walk_to_scene,
        AIRY_DIM_RANGE_M / 2,
    )
    source = args.source.expanduser() if args.source else get_data(scene.source)
    how = replace(
        simplification(
            scene, walk, replace(located.spawn, low=low, high=high), kept_spawns(scene, source)
        ),
        visuals=not args.colliders_only,
        colliders=replace(
            scene.colliders,
            support_sample_m=args.ground_sample_m,
            # A fixed sample count per tile side, so the tile stays the coarse one --ground-sample-m picked.
            support_tile_m=args.ground_sample_m * args.ground_tile_samples,
        ),
    )
    # a pinned checkpoint names its version and content hash beside its root layer
    manifest = source.parent / "MANIFEST.json"
    pinned = json.loads(manifest.read_text()) if manifest.exists() else {}
    logger.info(
        "AIC scene built",
        scene=args.scene,
        out=str(out),
        source=str(source),
        source_version=pinned.get("version"),
        source_sha256=pinned.get("sha256"),
        **simplify_scene(source, out, how),
    )


if __name__ == "__main__":
    main()
