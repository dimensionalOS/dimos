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

"""The scene loader: a scene USD, its spawn points (DimosSpawnAPI prims), and overlaying every HardwareModule's USD onto it."""

from collections.abc import AsyncIterator, Callable, Iterable, Iterator, Sequence
from dataclasses import dataclass
from functools import cached_property
import hashlib
import importlib.util
from pathlib import Path
import sys
import tempfile
from typing import Any, get_type_hints

import numpy as np
from pydantic import Field, create_model, model_validator

from dimos.constants import CACHE_DIR
from dimos.hardware.hardware_module import HardwareModuleConfig, Mount, Mounts
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.packages.sim2.protocols.sim import SimSensor
from dimos.robot.assets.model import UsdModel
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import SPAWN_API, applies_api
from dimos.utils.usd_utils.joints import weld
from dimos.utils.usd_utils.lfs import pull_usd_assets
from dimos.utils.usd_utils.pxr import (
    Layer,
    Prim,
    Pxr,
    Stage,
    frame_path,
    layer_from,
    load_pxr,
)

# Layer files a stage or engine can open.

logger = setup_logger()

# Under this user's cache, not the shared temp dir: these files are loaded as scene content.
_CACHE = CACHE_DIR / "sim2-usd"


def usd_layer(model: UsdModel, transform: Callable[[str], str] | None = None) -> Path:
    """Write the model out as a layer file, optionally rewritten for whoever is about to read it."""
    from dimos.utils.usd_utils.assets import resolve_usd_assets

    root = model.asset_root
    layer = resolve_usd_assets(model.usd, str(root) if root is not None else "")
    # Before the transform opens a stage of it, and as MuJoCo reads a Git LFS pointer as an empty mesh.
    pull_usd_assets([layer])
    if transform is not None:
        layer = transform(layer)
    return layer_file(layer, called=_name_of(model))


def layer_file(layer: str, called: str = "layer") -> Path:
    out = _CACHE / f"{called}-{hashlib.sha256(layer.encode()).hexdigest()[:16]}.usda"
    if not out.exists():
        _write_whole(out, layer.encode())
    return out


def _write_whole(out: Path, data: bytes) -> None:
    """Write ``out`` so a reader sees all of it or none; each writer, thread or process, has its own partial."""
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=out.parent, prefix=f"{out.name}.", suffix=".partial", delete=False
    ) as partial:
        partial.write(data)
    Path(partial.name).replace(out)


def _name_of(model: UsdModel) -> str:
    source = model.source_path
    return source.stem if source is not None else "layer"


# Overlaying namespaced layers into one world: each already sits at its tf frames.


def overlay_usds(root_usd: str, mounted: Sequence[tuple[str, str]]) -> str:
    """The root layer with each namespaced (usd, mount frame) layer flattened in at its frames: the root's opinions and metadata win, only its PhysicsScene survives, and each mounted rigid part is welded to its mount."""
    from pxr import UsdUtils

    pxr = load_pxr()
    root_layer = layer_from(pxr, root_usd, "the root", None)
    # Kept in a name: a sublayer is found by its identifier, and an anonymous layer lives only as long as its handle.
    mounted_layers = [(_without_physics_scenes(pxr, usd), frame) for usd, frame in mounted]
    root_layer.subLayerPaths = [layer.identifier for layer, _ in mounted_layers]
    flattened = UsdUtils.FlattenLayerStack(pxr.Usd.Stage.Open(root_layer))
    world = pxr.Usd.Stage.Open(flattened)
    for layer, frame in mounted_layers:
        _weld_to_mount(pxr, world, pxr.Usd.Stage.Open(layer), frame)
    return str(flattened.ExportToString())


def _without_physics_scenes(pxr: Pxr, usd: str) -> Layer:
    # A mounted part's PhysicsScene would be a second one for the world, so it goes.
    layer = layer_from(pxr, usd, "a mounted part", None)
    stage = pxr.Usd.Stage.Open(layer)
    for path in [prim.GetPath() for prim in stage.Traverse() if prim.IsA(pxr.UsdPhysics.Scene)]:
        stage.RemovePrim(path)
    return layer


def _weld_to_mount(pxr: Pxr, world: Stage, part: Stage, mount_frame: str) -> None:
    root_link = _first_link(pxr, part, pxr.Sdf.Path(f"/{mount_frame}"))
    if root_link is not None:
        weld(world, mount_frame, frame_path(root_link))


def _first_link(pxr: Pxr, stage: Stage, path: Any) -> Prim:
    root = stage.GetPrimAtPath(path)
    if not root:
        return None
    for prim in pxr.Usd.PrimRange(root):
        if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            return prim
    return None


# Spawn points: a scene's ``DimosSpawnAPI`` prims (schema/generatedSchema.usda), each a pose plus the guide-purpose volume it accepts.

_SCHEMA = Path(__file__).parent / "schema"
# Volumes are float scales, so a part exactly as big as its spot may overshoot it by float32 rounding.
_FIT_SLACK = float(np.finfo(np.float32).eps)


@dataclass(frozen=True)
class SpawnPoint:
    """A spawn point: its frame (its prim path without the leading "/") and the box it accepts, in its own frame."""

    frame: str
    low: tuple[float, float, float]
    high: tuple[float, float, float]

    @property
    def name(self) -> str:
        return self.frame.rpartition("/")[2]


def register_spawn_schema() -> None:
    """Register DimosSpawnAPI with USD, so ``prim.HasAPI("DimosSpawnAPI")`` works; it has to run before the process opens its first stage."""
    from pxr import Plug

    Plug.Registry().RegisterPlugins(str(_SCHEMA))


def is_spawn_point(prim: Prim) -> bool:
    """Whether ``prim`` applies DimosSpawnAPI, whether or not the schema was registered in time."""
    return applies_api(prim, SPAWN_API)


def spawn_points(stage: Stage) -> list[SpawnPoint]:
    """Every spawn point of ``stage``, each with the volume its guide children bound."""
    pxr = load_pxr()
    cache = pxr.UsdGeom.BBoxCache(pxr.Usd.TimeCode.Default(), [pxr.UsdGeom.Tokens.guide])
    points = []
    for prim in stage.Traverse():
        if not is_spawn_point(prim):
            continue
        volumes = [
            child
            for child in prim.GetChildren()
            if child.IsA(pxr.UsdGeom.Gprim)
            and pxr.UsdGeom.Imageable(child).ComputePurpose() == pxr.UsdGeom.Tokens.guide
        ]
        if not volumes:
            raise ValueError(
                f"the spawn point {prim.GetPath()} has no volume: give it a guide-purpose "
                f"Cube, Sphere, Cylinder or Capsule child bounding what it accepts"
            )
        box = pxr.Gf.Range3d()
        for volume in volumes:
            box.UnionWith(cache.ComputeRelativeBound(volume, prim).ComputeAlignedRange())
        points.append(
            SpawnPoint(
                str(prim.GetPath())[1:], _float_triple(box.GetMin()), _float_triple(box.GetMax())
            )
        )
    return points


def scene_spawn_points(usd: str, root: Path | str | None = None) -> list[SpawnPoint]:
    """A scene's spawn points; a scene with none is refused."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "a scene", root))
    points = spawn_points(stage)
    if not points:
        raise ValueError(
            f"a scene needs spawn points (prims with {SPAWN_API}) for its robots and objects "
            f"to start on, and {stage.GetDefaultPrim().GetPath() or 'this one'} has none"
        )
    return points


def spawn_frames_in_file(path: Path) -> list[str]:
    """The spawn points' frames in a scene file's own layer, read without composing it (so without opening a mesh)."""
    from dimos.utils.usd_utils.lfs import pull_lfs_files

    pull_lfs_files([path])
    pxr = load_pxr()
    layer = pxr.Sdf.Layer.FindOrOpen(str(path))
    if layer is None:
        raise ValueError(f"{path} is not a USD layer")
    return sorted(str(spec.path)[1:] for spec in _prim_specs(layer) if _spec_is_spawn(spec))


def spawn_volume_paths(layer: Path) -> set[str]:
    """The prim paths of every spawn point's volume in a layer file, read without composing it; a renderer or physics engine leaves these out."""
    pxr = load_pxr()
    opened = pxr.Sdf.Layer.FindOrOpen(str(layer))
    if opened is None:
        return set()
    return {
        str(child.path)
        for spec in _prim_specs(opened)
        if _spec_is_spawn(spec)
        for child in spec.nameChildren
        if child.attributes.get("purpose") is not None
        and child.attributes["purpose"].default == pxr.UsdGeom.Tokens.guide
    }


def check_spawn_fits(root_usd: str, mounted: Sequence[tuple[str, str]]) -> None:
    """Refuse a mounted (usd, mount frame) whose bounding box does not fit in the spawn point it is mounted on."""
    pxr = load_pxr()
    spots = {
        point.frame: point
        for point in spawn_points(pxr.Usd.Stage.Open(layer_from(pxr, root_usd, "a scene", None)))
    }
    too_big = []
    for usd, frame in mounted:
        spot = spots.get(frame)
        if spot is None:
            continue
        size = _bound(pxr, usd)
        if size is None:
            continue
        low, high = size
        if any(
            low[i] < spot.low[i] - _FIT_SLACK or high[i] > spot.high[i] + _FIT_SLACK
            for i in range(3)
        ):
            too_big.append(
                f"{frame}: takes {_box(spot.low, spot.high)}, what is mounted there spans {_box(low, high)}"
            )
    if too_big:
        raise ValueError("too big for the spawn points they are on:\n  " + "\n  ".join(too_big))


def _bound(pxr: Pxr, usd: str) -> tuple[tuple[float, ...], tuple[float, ...]] | None:
    """A namespaced USD's bounding box, which is in its mount's frame since its namespace prims carry no transform."""
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "a mounted part", None))
    cache = pxr.UsdGeom.BBoxCache(
        pxr.Usd.TimeCode.Default(),
        [pxr.UsdGeom.Tokens.default_, pxr.UsdGeom.Tokens.render, pxr.UsdGeom.Tokens.proxy],
    )
    box = pxr.Gf.Range3d()
    for prim in stage.GetPseudoRoot().GetChildren():
        box.UnionWith(cache.ComputeWorldBound(prim).ComputeAlignedRange())
    if box.IsEmpty():
        return None
    return tuple(box.GetMin()), tuple(box.GetMax())


def _float_triple(vector: Any) -> tuple[float, float, float]:
    return float(vector[0]), float(vector[1]), float(vector[2])


def _box(low: Iterable[float], high: Iterable[float]) -> str:
    return "x".join(f"{b - a:.2f}" for a, b in zip(low, high, strict=True)) + " m"


def _prim_specs(layer: Layer) -> Iterable[Any]:
    stack = list(layer.rootPrims)
    while stack:
        spec = stack.pop()
        yield spec
        stack.extend(spec.nameChildren)


def _spec_is_spawn(spec: Any) -> bool:
    listed = spec.GetInfo("apiSchemas") if spec.HasInfo("apiSchemas") else None
    return listed is not None and SPAWN_API in listed.ApplyOperations([])


# usd-core is an extra (none ships for linux-aarch64), so a process without it never opens a stage.
if importlib.util.find_spec("pxr") is not None:
    register_spawn_schema()


# The scene a simulated world is built on: the one unmounted HardwareModule, a USD whose spawn points are its mounts.


def scene_usd(path: Path) -> UsdModel:
    """A scene file as a scene's USD, its Git LFS files fetched; each spawn point is a tf frame."""
    from dimos.utils.usd_utils.lfs import pull_lfs_files, pull_usd_assets

    pull_lfs_files([path])
    text = path.read_text()
    pull_usd_assets([text], root=path.parent)
    return UsdModel.from_layer(text, path)


class SpawnMounts(Mounts):
    """A scene file's spawn points as its mounts, and any other prims of it ``named`` (mount name -> prim path), read from the file the first time one is asked for; the ``spawns`` frames and ``named`` prims are mounts before it is read (no Git LFS fetch), and reading it refuses a spawn that is not its spawn point."""

    def __init__(self, path: Path, *spawns: str, **named: str) -> None:
        self._path, self._spawns, self._named = path, spawns, named
        self._declared = Mounts(*spawns, **named)

    def _read(self) -> None:
        if "_frames" not in vars(self):
            found = spawn_frames_in_file(self._path)
            missing = [frame for frame in self._spawns if frame not in found]
            if missing:
                raise ValueError(
                    f"{self._path} has no spawn points {missing}; its spawn points: {found}"
                )
            Mounts.__init__(self, *found, **self._named)

    def __getattr__(self, name: str) -> Mount:
        if name.startswith("_"):
            raise AttributeError(name)
        if "_frames" not in vars(self) and name in self._declared._frames:
            return self._declared.__getattr__(name)
        self._read()
        return super().__getattr__(name)

    def __iter__(self) -> Iterator[str]:
        self._read()
        return super().__iter__()

    def roles(self) -> dict[str, str]:
        self._read()
        return super().roles()


class SimSceneConfig(HardwareModuleConfig):
    """A scene's mounts have no reading to ride on: they go out on tf at static_tf_rate_hz."""

    @model_validator(mode="after")
    def _check_spawn_points(self) -> "SimSceneConfig":
        # Refuses a scene with no spawn points, or one whose spawn point has no volume.
        scene_spawn_points(self.usd.usd, self.usd.asset_root)
        return self


class SimScene(SimSensor):
    """Static hardware: a room whose spawn points are where robots, sensors and objects start. Its tf goes out stamped with wall time."""

    config: SimSceneConfig

    @classmethod
    def of(cls, path: Path, *spawns: str, name: str, **named: str) -> "type[SimScene]":
        """The SimScene of the scene file at ``path``, its mounts SpawnMounts(path, *spawns, **named); assign it to ``name`` at a module's top level, where a worker imports it from."""
        # The caller's module, as typing.NamedTuple finds it: pickling finds the class there by name.
        module = sys._getframe(1).f_globals["__name__"]
        config = create_model(
            f"{name}Config",
            __base__=get_type_hints(cls)["config"],
            __module__=module,
            usd=(UsdModel, Field(default_factory=lambda: scene_usd(path))),
        )
        scene = type(
            name,
            (cls,),
            {
                "__module__": module,
                "__qualname__": name,
                "__doc__": f"The {name} scene, whose spawn points are its mounts.",
                "__annotations__": {"config": config},
                "mounts": SpawnMounts(path, *spawns, **named),
                "Config": config,
            },
        )
        # Pickled by reference as <module>.<name>.Config.
        config.__qualname__ = f"{name}.Config"
        return scene

    async def main(self) -> AsyncIterator[None]:
        self._world = self.mirror_world()
        yield

    @cached_property
    def _static_edges(self) -> list[Transform]:
        """The edges from the room's root to each mount: a real room publishes no furniture, and the world USD places it."""
        transforms = super()._static_edges
        parent_of = {t.child_frame_id: t.frame_id for t in transforms}
        needed: set[str] = set()
        for mount in self.mounts:
            frame = self.tf_frames[mount]
            while frame in parent_of and frame not in needed:
                needed.add(frame)
                frame = parent_of[frame]
        return [t for t in transforms if t.child_frame_id in needed]
