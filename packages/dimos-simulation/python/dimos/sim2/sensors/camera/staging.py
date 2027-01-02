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

"""The scene file the native camera (dimos-sim2-camera) draws with usdcam, staged from a simulator's composed USD: its moving bodies, each camera's mount, the environment and look settings."""

from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import stat
import tempfile
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.camera.config import LOOK_NAMESPACE, CameraConfig
from dimos.simulation.sim_world.body import COLLISION_GROUP
from dimos.utils.data import resolve_named_path
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


@dataclass(frozen=True)
class CameraMount:
    """Where a camera's USD Camera prim rides: a body (by index) and the frame in it, or the world (body None)."""

    body: int | None
    offset: NDArray[np.float64]


def _matrix(gf_matrix: Any) -> NDArray[np.float64]:
    """A Gf (row-vector) matrix as a column-vector 4x4, its rotation orthonormalized."""
    matrix = np.array(gf_matrix, dtype=float).T
    left, _, right = np.linalg.svd(matrix[:3, :3])
    matrix[:3, :3] = left @ right
    return matrix


def stage_usdcam_scene(
    scene: UsdModel,
    cameras: tuple[CameraConfig, ...],
    *,
    environment: str | None = None,
    bake: bool = False,
    bake_lamps_per_texel: int | None = None,
    bake_texels_per_meter: float | None = None,
) -> tuple[Path, tuple[str, ...], tuple[str, ...], list[CameraMount]]:
    """The USD file usdcam draws for ``cameras`` in ``scene``, each moving body's name (in the order the native camera reads their poses), each one's prim path in that file (a namespaced body's differs from its name) and each camera's mount. ``environment``: a USD drawn in place of what the scene's root prim references (e.g. its textured original). ``bake``: still geometry's lamp and sky light baked once (cached), usdcam's dimos:look:bake, with its lamps a texel keeps and its light texels a metre (None: usdcam's)."""
    pxr = load_pxr()
    # Absolute, so the rewritten asset paths still resolve from the layer written elsewhere below.
    root = str(scene.asset_root.absolute()) if scene.asset_root else ""
    layer = layer_from(pxr, resolve_usd_assets(scene.usd, root), "usdcam scene", root or None)
    stage = pxr.Usd.Stage.Open(layer)
    frames = world_frame_prims(stage)
    names = {path: name for name, path in frames.items()}
    # Bodies are named as MuJoCo names them (sim2.geometry.mujoco._bind_names), so a WorldState's IDs match.
    body_paths = [
        prim.GetPath() for prim in stage.Traverse() if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI)
    ]
    prims = tuple(str(path)[1:] for path in body_paths)
    bodies = tuple(names.get(prim, prim) for prim in prims)
    index = {str(path): body for body, path in enumerate(body_paths)}
    _hide_colliders(pxr, stage, body_paths)
    transforms = pxr.UsdGeom.XformCache()
    mounts = [_mount(pxr, stage, frames, index, transforms, camera) for camera in cameras]
    if environment is not None:
        # a path, or a dataset reference (<hash>/<name>) get_data downloads; a folder means its scene.usda
        path = resolve_named_path(Path(environment).expanduser()).absolute()
        if path.is_dir():
            path = path / "scene.usda"
        if not path.is_file():
            raise FileNotFoundError(f"usdcam environment {path} does not exist")
        top = stage.GetDefaultPrim() or next(iter(stage.GetPseudoRoot().GetChildren()), None)
        if top is None:
            raise ValueError("the scene has no root prim to draw the environment in")
        spec = layer.GetPrimAtPath(top.GetPath())
        if spec is None or not spec.referenceList.GetAddedOrExplicitItems():
            raise ValueError("the scene's root prim references no environment to replace")
        top.GetReferences().SetReferences([pxr.Sdf.Reference(str(path))])
    if bake:
        # Set on the environment's RenderSettings when it replaces the scene's.
        _set_bake(pxr, stage, bake_lamps_per_texel, bake_texels_per_meter)
    _set_camera_looks(pxr, stage, frames, cameras)
    text = str(layer.ExportToString())
    # Named by content and written once, so usdcam's cache (keyed by each layer's size and time) stays valid.
    digest = hashlib.sha256(text.encode()).hexdigest()
    usd = _scene_directory() / f"scene_{digest}.usda"
    if not usd.exists():
        # A file of its own, so two loads of one scene never write the same partial file.
        handle, partial = tempfile.mkstemp(dir=usd.parent, suffix=".tmp")
        with os.fdopen(handle, "w") as file:
            file.write(text)
        os.replace(partial, usd)
    return usd, bodies, prims, mounts


def _mount(
    pxr: Any,
    stage: Any,
    frames: dict[str, str],
    index: dict[str, int],
    transforms: Any,
    camera: CameraConfig,
) -> CameraMount:
    """Where ``camera``'s USD Camera prim rides: the nearest moving body above it, or the world."""
    path = frames.get(camera.usd_frame_id)
    prim = stage.GetPrimAtPath("/" + path) if path else None
    if not prim or not prim.IsA(pxr.UsdGeom.Camera):
        raise ValueError(
            f"camera {camera.frame_id!r} draws from {camera.usd_frame_id!r}, which is not "
            f"a USD Camera prim of the composed scene"
        )
    projection = pxr.UsdGeom.Camera(prim).GetProjectionAttr().Get()
    if projection != pxr.UsdGeom.Tokens.perspective:
        raise ValueError(
            f"camera {camera.frame_id!r} has a {projection} projection; usdcam draws pinhole cameras only"
        )
    world = _matrix(transforms.GetLocalToWorldTransform(prim))
    carrier = prim
    while carrier and not carrier.IsPseudoRoot() and str(carrier.GetPath()) not in index:
        carrier = carrier.GetParent()
    if carrier and not carrier.IsPseudoRoot():
        rest = _matrix(transforms.GetLocalToWorldTransform(carrier))
        return CameraMount(index[str(carrier.GetPath())], np.linalg.inv(rest) @ world)
    return CameraMount(None, world)


def _set_camera_looks(
    pxr: Any, stage: Any, frames: dict[str, str], cameras: tuple[CameraConfig, ...]
) -> None:
    """The look settings the cameras' USD Camera prims declare (dimos:look:*), set on the stage's RenderSettings: usdcam draws one look for all of a worker's cameras, so they must agree."""
    declared: dict[str, tuple[Any, Any, str]] = {}
    for camera in cameras:
        path = frames.get(camera.usd_frame_id)
        prim = stage.GetPrimAtPath("/" + path) if path else None
        if not prim:
            continue
        for attribute in prim.GetAuthoredAttributes():
            name = attribute.GetName()
            if not name.startswith(LOOK_NAMESPACE):
                continue
            value, kind = attribute.Get(), attribute.GetTypeName()
            if name in declared and declared[name][0] != value:
                raise ValueError(
                    f"cameras {declared[name][2]!r} and {camera.frame_id!r} declare {name} "
                    f"{declared[name][0]} and {value}: usdcam draws one look for all of its cameras"
                )
            declared[name] = (value, kind, camera.frame_id)
    if not declared:
        return
    settings = [prim for prim in stage.Traverse() if prim.GetTypeName() == "RenderSettings"]
    if not settings:
        # usdcam reads a look from a RenderSettings: one of the cameras' own when the stage has none.
        top = stage.GetDefaultPrim() or next(iter(stage.GetPseudoRoot().GetChildren()))
        settings = [stage.DefinePrim(top.GetPath().AppendChild("camera_look"), "RenderSettings")]
    for prim in settings:
        for name, (value, kind, _) in declared.items():
            prim.CreateAttribute(name, kind, custom=True).Set(value)


def _set_bake(
    pxr: Any, stage: Any, lamps_per_texel: int | None, texels_per_meter: float | None
) -> None:
    """usdcam's bake settings on every RenderSettings of the composed stage, on one of its own when the scene has none."""
    settings = [prim for prim in stage.Traverse() if prim.GetTypeName() == "RenderSettings"]
    if not settings:
        # usdcam reads the look off any RenderSettings in the stage (Pim's AIC authors none)
        settings = [stage.DefinePrim("/DimosRenderSettings", "RenderSettings")]
    looks = (
        ("dimos:look:bake", pxr.Sdf.ValueTypeNames.Bool, True),
        ("dimos:look:bakeLampsPerTexel", pxr.Sdf.ValueTypeNames.Int, lamps_per_texel),
        (
            "dimos:look:bakeTexelsPerMeter",
            pxr.Sdf.ValueTypeNames.Float,
            texels_per_meter,
        ),
    )
    for prim in settings:
        for name, kind, value in looks:
            if value is not None:
                prim.CreateAttribute(name, kind, custom=True).Set(value)


def _scene_directory() -> Path:
    """This user's own directory for the scene files usdcam reads: made private, and refused if someone else owns it (another user could swap a file in a shared one)."""
    directory = Path(tempfile.gettempdir()) / f"dimos_sim2_usdcam_{os.getuid()}"
    directory.mkdir(mode=stat.S_IRWXU, exist_ok=True)
    status = directory.lstat()
    if not stat.S_ISDIR(status.st_mode) or status.st_uid != os.getuid():
        raise PermissionError(f"{directory} is not a directory this user owns")
    if status.st_mode & (stat.S_IRWXG | stat.S_IRWXO):
        directory.chmod(stat.S_IRWXU)
    return directory


def _hide_colliders(pxr: Any, stage: Any, bodies: list[Any]) -> None:
    """A body's collision shapes are left undrawn where it has visual surfaces, as MuJoCo's camera leaves them (sim2.geometry.query.select_surfaces)."""
    for body in bodies:
        colliders, visuals = [], 0
        prims = iter(pxr.Usd.PrimRange(stage.GetPrimAtPath(body)))
        for prim in prims:
            if prim.GetPath() != body and prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
                prims.PruneChildren()
                continue
            if not prim.IsA(pxr.UsdGeom.Gprim):
                continue
            collision = pxr.UsdPhysics.CollisionAPI(prim)
            # A collider that touches nothing (collision off) still is one when in MuJoCo's collision group, which no render draws.
            if (
                prim.HasAPI(pxr.UsdPhysics.CollisionAPI)
                and collision.GetCollisionEnabledAttr().Get() is not False
            ) or prim.GetAttribute("mjc:group").Get() == COLLISION_GROUP:
                colliders.append(prim)
            else:
                visuals += 1
        if visuals:
            for prim in colliders:
                pxr.UsdGeom.Imageable(prim).MakeInvisible()
