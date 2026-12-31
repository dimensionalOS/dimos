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

"""The scene loader: a scene USD, its spawn points (DimosSpawnAPI prims), and the cached layer files the engine reads."""

from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass
import hashlib
import importlib.util
from pathlib import Path
import tempfile
from typing import Any

from dimos.constants import CACHE_DIR
from dimos.hardware.hardware_module import Mount, Mounts
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import LAYER_FILE_HASH_DIGITS
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.frames import SPAWN_API, applies_api
from dimos.utils.usd_utils.lfs import pull_lfs_files, pull_usd_assets
from dimos.utils.usd_utils.pxr import (
    Layer,
    Prim,
    Stage,
    layer_from,
    load_pxr,
)

logger = setup_logger()

# Under this user's cache, not the shared temp dir: these files are loaded as scene content.
_CACHE = CACHE_DIR / "sim2-usd"


def usd_layer(model: UsdModel, transform: Callable[[str], str] | None = None) -> Path:
    """Write the model out as a layer file, optionally rewritten for whoever is about to read it."""
    root = model.asset_root
    layer = resolve_usd_assets(model.usd, str(root) if root is not None else "")
    # Before the transform opens a stage of it, and as MuJoCo reads a Git LFS pointer as an empty mesh.
    pull_usd_assets([layer])
    if transform is not None:
        layer = transform(layer)
    return layer_file(layer, called=_name_of(model))


def layer_file(layer: str, called: str = "layer") -> Path:
    digest = hashlib.sha256(layer.encode()).hexdigest()[:LAYER_FILE_HASH_DIGITS]
    out = _CACHE / f"{called}-{digest}.usda"
    if not out.exists():
        _write_whole(out, layer.encode())
    return out


def _write_whole(out: Path, data: bytes) -> None:
    """Write ``out`` so a reader sees all of it or none; each writer, thread or process, has its own partial."""
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as staging:
        partial = Path(staging) / out.name
        partial.write_bytes(data)
        partial.replace(out)


def _name_of(model: UsdModel) -> str:
    source = model.source_path
    return source.stem if source is not None else "layer"


# Spawn points: a scene's ``DimosSpawnAPI`` prims (schema/generatedSchema.usda), each a pose plus the guide-purpose volume it accepts.

_SCHEMA = Path(__file__).parent / "schema"


@dataclass(frozen=True)
class SpawnPoint:
    """A spawn point: its frame (its prim path without the leading "/") and the box it accepts, in its own frame."""

    frame: str
    low: tuple[float, float, float]
    high: tuple[float, float, float]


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
        low, high = box.GetMin(), box.GetMax()
        points.append(
            SpawnPoint(
                str(prim.GetPath())[1:],
                (float(low[0]), float(low[1]), float(low[2])),
                (float(high[0]), float(high[1]), float(high[2])),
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
    pull_lfs_files([path])
    pxr = load_pxr()
    layer = pxr.Sdf.Layer.FindOrOpen(str(path))
    if layer is None:
        raise ValueError(f"{path} is not a USD layer")
    return sorted(str(spec.path)[1:] for spec in _prim_specs(layer) if _spec_is_spawn(spec))


def spawn_volume_paths(layer: Path) -> set[str]:
    """The prim paths of every spawn point's guide volume on the layer's composed stage, so referenced spawn points and inherited guide purpose count too; a renderer or physics engine leaves these out."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(layer))
    return {
        str(child.GetPath())
        for prim in stage.Traverse()
        if is_spawn_point(prim)
        for child in prim.GetChildren()
        if child.IsA(pxr.UsdGeom.Gprim)
        and pxr.UsdGeom.Imageable(child).ComputePurpose() == pxr.UsdGeom.Tokens.guide
    }


def _prim_specs(layer: Layer) -> Iterable[Any]:
    stack = list(layer.rootPrims)
    while stack:
        spec = stack.pop()
        yield spec
        stack.extend(spec.nameChildren)


def _spec_is_spawn(spec: Any) -> bool:
    listed = spec.GetInfo("apiSchemas") if spec.HasInfo("apiSchemas") else None
    return listed is not None and SPAWN_API in listed.ApplyOperations([])


# Registers DimosSpawnAPI for prim.HasAPI() before any stage opens, where usd-core exists (no wheel for 3.10 on linux-aarch64).
if importlib.util.find_spec("pxr") is not None:
    load_pxr()
    # After load_pxr(), which loads USD in the order every package needs.
    from pxr import Plug

    Plug.Registry().RegisterPlugins(str(_SCHEMA))


# The scene a simulated world is built on: the one unmounted HardwareModule, a USD whose spawn points are its mounts.


def scene_usd(path: Path) -> UsdModel:
    """A scene file as a scene's USD, its Git LFS files fetched; each spawn point is a tf frame."""
    pull_lfs_files([path])
    text = path.read_text()
    pull_usd_assets([text], root=path.parent)
    return UsdModel.from_layer(text, path)


class SpawnMounts(Mounts):
    """A scene file's spawn points as its mounts, and any other prims of it ``named`` (mount name -> prim path), read from the file the first time one is asked for."""

    def __init__(self, path: Path, **named: str) -> None:
        self._path, self._named = path, named

    def _read(self) -> None:
        if "_frames" not in vars(self):
            Mounts.__init__(self, *spawn_frames_in_file(self._path), **self._named)

    def __getattr__(self, name: str) -> Mount:
        if name.startswith("_"):
            raise AttributeError(name)
        self._read()
        return super().__getattr__(name)

    def __iter__(self) -> Iterator[str]:
        self._read()
        return super().__iter__()

    def roles(self) -> dict[str, str]:
        self._read()
        return super().roles()


LOGISTICS = Path(__file__).parent / "assets" / "logistics.usda"
