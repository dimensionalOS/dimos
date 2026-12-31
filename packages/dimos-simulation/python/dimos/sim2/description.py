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

"""Compose the USD served by the blueprint's HardwareModules."""

from collections.abc import Sequence
import math
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import STANDARD_GRAVITY
from dimos.sim2.scene import check_same_units, check_spawn_fits, layer_file, overlay_usds
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.layers import usd_moved_under
from dimos.utils.usd_utils.lfs import pull_usd_assets
from dimos.utils.usd_utils.pxr import frame_path, layer_from, load_pxr, open_stage


def compose_usds(described: Sequence[tuple[str, str | None]]) -> UsdModel:
    """Overlay each (namespaced USD, its mount's tf frame) onto the one USD that is mounted on nothing, each moved under its mount's prim, refusing one too big for the spawn point it is on."""
    roots = [usd for usd, attached_to in described if attached_to is None]
    if len(roots) != 1:
        raise ValueError(
            f"a simulated world needs exactly one unmounted HardwareModule (the scene "
            f"everything else mounts onto), and this blueprint has {len(roots)}"
        )
    # Before any stage is opened on them: a stage opens every layer they reference, such as a scene's hulls.
    pull_usd_assets(usd for usd, _ in described)
    scene = open_stage(roots[0], "a scene")
    check_same_units(scene, [usd for usd, frame in described if frame is not None])
    # A part's namespace is its mount's tf frame, which some part already placed has, so parents go first.
    prims = world_frame_prims(scene)
    waiting = [(usd, frame) for usd, frame in described if frame is not None]
    mounted: list[tuple[str, str]] = []
    while waiting:
        ready = [(usd, frame) for usd, frame in waiting if frame in prims]
        if not ready:
            unplaced = sorted(frame for _, frame in waiting)
            raise ValueError(
                f"no hardware in the world has the mount frames {unplaced}; is each namespaced "
                f"under the hardware it mounts on (.attach(Robot.mounts.<name>))?"
            )
        for usd, frame in ready:
            moved = usd_moved_under(usd, frame, prims[frame])
            prims.update(world_frame_prims(open_stage(moved)))
            mounted.append((moved, prims[frame]))
            waiting.remove((usd, frame))
    check_spawn_fits(scene, mounted)
    return UsdModel.from_layer(overlay_usds(roots[0], mounted))


def materialize_scene(scene: UsdModel) -> UsdModel:
    """The scene as a file in the cache, its relative files resolved from where the scene came from."""
    root = str(scene.source_path.resolve().parent) if scene.source_path else ""
    return UsdModel.from_file(layer_file(resolve_usd_assets(scene.usd, root), "scene"))


def scene_gravity(scene: UsdModel) -> tuple[float, float, float]:
    """The world's gravity in m/s², from the scene's UsdPhysics Scene prim (standard gravity, down, when it has none)."""
    direction, meters = _scene_gravity(scene)
    x, y, z = direction * meters
    return float(x), float(y), float(z)


def _scene_gravity(scene: UsdModel) -> tuple[NDArray[np.float64], float]:
    """The scene's gravity as a unit direction and m/s², kept apart so a zero gravity keeps its direction."""
    pxr = load_pxr()
    root = scene.source_path.parent if scene.source_path else None
    stage = pxr.Usd.Stage.Open(layer_from(pxr, scene.usd, "gravity", root), pxr.Usd.Stage.LoadNone)
    physics_scene = next(
        (prim for prim in stage.Traverse() if prim.IsA(pxr.UsdPhysics.Scene)), None
    )
    if physics_scene is None:
        # A PhysicsScene may sit in a payload, which LoadNone left out: only then are payloads loaded.
        stage.Load()
        physics_scene = next(
            (prim for prim in stage.Traverse() if prim.IsA(pxr.UsdPhysics.Scene)), None
        )
    if physics_scene is None:
        standard = np.asarray(STANDARD_GRAVITY, dtype=float)
        meters = float(np.linalg.norm(standard))
        return standard / meters, meters
    return _gravity(pxr, stage, *_authored_gravity(physics_scene))


def _authored_gravity(prim: Any) -> tuple[tuple[float, ...] | None, float | None]:
    """A prim's authored physics:gravityDirection (nonzero) and physics:gravityMagnitude (nonnegative), None where unset or a UsdPhysics default."""
    direction_attr = prim.GetAttribute("physics:gravityDirection")
    magnitude_attr = prim.GetAttribute("physics:gravityMagnitude")
    direction = (
        direction_attr.Get() if direction_attr and direction_attr.HasAuthoredValue() else None
    )
    magnitude = (
        magnitude_attr.Get() if magnitude_attr and magnitude_attr.HasAuthoredValue() else None
    )
    if direction is not None and not any(direction):
        direction = None
    if magnitude is not None and not (math.isfinite(magnitude) and magnitude >= 0):
        magnitude = None
    return (tuple(direction) if direction is not None else None), magnitude


def _meters(pxr: Any, stage: Any, magnitude: float) -> float:
    """``magnitude`` in the stage's units per s², as m/s² (a stage without unit metadata is in meters, as sim2's world is)."""
    authored = stage.HasAuthoredMetadata("metersPerUnit")
    return float(magnitude) * (pxr.UsdGeom.GetStageMetersPerUnit(stage) if authored else 1.0)


def _gravity(
    pxr: Any, stage: Any, direction: tuple[float, ...] | None, magnitude: float | None
) -> tuple[NDArray[np.float64], float]:
    """Gravity's unit direction and m/s², with UsdPhysics' defaults: down the up axis (z unless the stage says y), at standard gravity."""
    if direction is None:
        y_up = stage.HasAuthoredMetadata("upAxis") and pxr.UsdGeom.GetStageUpAxis(stage) == "Y"
        direction = (0.0, -1.0, 0.0) if y_up else (0.0, 0.0, -1.0)
    meters = (
        float(np.linalg.norm(STANDARD_GRAVITY))
        if magnitude is None
        else _meters(pxr, stage, magnitude)
    )
    return _unit(direction), meters


def _unit(direction: tuple[float, ...]) -> NDArray[np.float64]:
    vector = np.asarray(direction, dtype=float)
    unit: NDArray[np.float64] = vector / np.linalg.norm(vector)
    return unit


def joint_paths(scene: UsdModel) -> dict[str, str]:
    """Map a device's declared joint names to its USD prim paths, before namespace."""
    pxr = load_pxr()
    root = scene.source_path.parent if scene.source_path else None
    stage = pxr.Usd.Stage.Open(layer_from(pxr, scene.usd, "joint names", root))
    return {
        str(prim.GetDisplayName() or prim.GetName()): frame_path(prim)
        for prim in stage.Traverse()
        if prim.IsA(pxr.UsdPhysics.Joint)
    }
