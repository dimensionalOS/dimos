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

"""The physics world's MjModel (what collides; no materials, textures or purely visual geoms) and the shapes rays cast against (world_shapes), the scene's static bodies fused into the world body, both kept on disk keyed by everything they are built from."""

from collections.abc import Sequence
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import re
import tempfile
import time
from typing import TYPE_CHECKING, Any

import mujoco
import numpy as np

from dimos.constants import CACHE_DIR
from dimos.utils.logging_config import setup_logger
from packages.sim2.modules.view_sensor import (
    world as world_source,
    world_shapes as shapes_source,
)
from packages.sim2.modules.view_sensor.world import (
    USD_SUFFIXES,
    spec_bodies,
    spec_geoms,
    world_and_geoms,
)
from packages.sim2.modules.view_sensor.world_shapes import (
    Chain,
    Visual,
    take_visuals,
    usd_opacity,
    write_world_shapes,
)
from packages.sim2.protocols import names as names_source
from packages.sim2.protocols.sim import SimulatedRobot

if TYPE_CHECKING:
    from dimos.robot.assets.model import UsdModel

logger = setup_logger()

# Under this user's cache, as the scene layers it is built from are.
CACHE = CACHE_DIR / "sim2-mujoco"
LAYER_CACHE_MAX_BYTES = 512 * 1024 * 1024
TEXTURE_SUFFIXES = (
    ".png",
    ".jpg",
    ".jpeg",
    ".exr",
    ".hdr",
    ".tif",
    ".tiff",
    ".bmp",
    ".tga",
    ".ktx2",
    ".webp",
)


def world_model(
    scene: Path, simulated: Sequence[SimulatedRobot], *, fuse_static: bool, cache: bool
) -> tuple[mujoco.MjModel, Path, bool]:
    """The compiled world (only what collides), from the cache when nothing it is built from changed, else built and cached in place of the last one of this scene and robots; with the shapes file rays cast against (write_world_shapes), and whether that file is a world's not cached, for this run alone, which its user removes."""
    started = time.monotonic()
    keyed = _resolved_key(scene, simulated, fuse_static) if cache else None
    logger.info(f"sim2: keyed the world's files in {time.monotonic() - started:.1f} s")
    if keyed is None:
        built = _build(scene, simulated, fuse_static)
        return built.model, _temporary_shapes(built), True
    slot, key = keyed
    path = CACHE / f"{slot}-{key}.mjb"
    # Keyed by its writer too, so changing what rays see rebuilds it.
    writer = hashlib.sha256(Path(shapes_source.__file__).read_bytes()).hexdigest()[:8]
    shapes = CACHE / f"{slot}-{key}-{writer}.shapes"
    if path.exists() and shapes.exists():
        model = mujoco.MjModel.from_binary_path(str(path))
        logger.info(f"sim2: read the compiled world from the cache, {path}")
    else:
        built = _build(scene, simulated, fuse_static)
        model = built.model
        _save(model, path)
        built.write_shapes(shapes)
        logger.info(f"sim2: cached the compiled world at {path}")
    # A world of the same scene and robots built from anything older is never read again.
    for stale in [
        *CACHE.glob(f"{slot}-*.mjb"),
        *CACHE.glob(f"{slot}-*.shapes"),
        *CACHE.glob(f"{slot}-*.alias"),
    ]:
        if stale not in (path, shapes) and not (
            stale.suffix == ".alias" and stale.read_text() == key
        ):
            stale.unlink(missing_ok=True)
    return model, shapes, False


def _temporary_shapes(built: "Built") -> Path:
    """What rays see of a world not cached, in a file of its own; its user removes it."""
    with tempfile.NamedTemporaryFile(prefix="sim2-world-", suffix=".shapes", delete=False) as file:
        path = Path(file.name)
    built.write_shapes(path)
    return path


def scene_shapes(usd: "UsdModel", simulated: Sequence[SimulatedRobot]) -> tuple[Path, bool]:
    """The shapes file of a composed world as the MuJoCo world compiles it (from its cache when it has one), for a world run on another engine; and whether it is a temporary file its user removes."""
    from packages.sim2.protocols.drives import usd_with_mjc_servos
    from packages.sim2.protocols.scene import usd_layer

    _, shapes, temporary = world_model(
        usd_layer(usd, transform=usd_with_mjc_servos), simulated, fuse_static=True, cache=True
    )
    return shapes, temporary


def _colliding_meshes_have_volume(spec: mujoco.MjSpec, geoms: list[Any]) -> None:
    """A colliding mesh under 4 vertices or with no area is an error naming it (MuJoCo would refuse it less plainly)."""
    meshes = {mesh.name: mesh for mesh in spec.meshes}
    for geom in geoms:
        mesh = meshes.get(geom.meshname)
        if mesh is None or not (geom.contype or geom.conaffinity) or mesh.file:
            continue
        vertices = np.asarray(mesh.uservert, float).reshape(-1, 3)
        faces = np.asarray(mesh.userface, int).reshape(-1, 3)
        if len(vertices) < 4 or (len(faces) and _area(vertices, faces) <= 1e-12):
            raise ValueError(
                f"{geom.name or geom.meshname}: a colliding mesh with no volume to collide with"
            )


def _area(vertices: "np.ndarray", faces: "np.ndarray") -> float:
    a, b, c = (vertices[faces[:, i]] for i in range(3))
    return float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2)


@dataclass
class Built:
    """A world as built from one read of its scene: the physics model (only what collides) and what rays see besides (world_shapes.take_visuals), each geom's opacity from the USD."""

    model: mujoco.MjModel
    visuals: list[Visual]
    chain: Chain
    opacity: dict[str, float]

    def write_shapes(self, path: Path) -> None:
        write_world_shapes(self.model, path, self.opacity, self.visuals, self.chain)


def _resolved_key(
    scene: Path, simulated: Sequence[SimulatedRobot], fuse_static: bool
) -> tuple[str, str] | None:
    """The key of what the world is built from, looks left out; read through an alias named by every byte (looks included) when those bytes were keyed before, as that key is twice as fast."""
    exact = _cache_key(scene, simulated, fuse_static, looks=True)
    if exact is None:
        return None
    slot, exact_key = exact
    alias = CACHE / f"{slot}-{exact_key}.alias"
    if alias.exists():
        return slot, alias.read_text()
    blind = _cache_key(scene, simulated, fuse_static)
    if blind is None:
        return None
    alias.parent.mkdir(parents=True, exist_ok=True)
    alias.write_text(blind[1])
    return blind


def _build(scene: Path, simulated: Sequence[SimulatedRobot], fuse_static: bool) -> Built:
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    # Each reader of the scene opens a stage of it; composed once (~2 s for a big scene), they share that one.
    stages = pxr.Usd.StageCache()
    with pxr.Usd.StageCacheContext(stages):
        spec, geoms = world_and_geoms(scene, simulated)
        opacity = usd_opacity(Path(scene))
    _colliding_meshes_have_volume(spec, geoms)
    visuals, chain = take_visuals(spec, opacity, geoms)
    # Compiling drops every geom touching nothing, every material and texture and the meshes only they used, all at once (one spec.delete each would copy the model each time).
    spec.compiler.discardvisual = True
    shell_visual_meshes(spec, geoms)
    if fuse_static:
        fuse_static_bodies(spec, [robot.robot_id for robot in simulated])
    return Built(spec.compile(), visuals, chain, opacity)


def shell_visual_meshes(spec: mujoco.MjSpec, geoms: list[Any] | None = None) -> None:
    """Give shell inertia to each mesh used only by non-colliding geoms, so MuJoCo compiles a flat or open one."""
    geoms = spec_geoms(spec) if geoms is None else geoms
    colliding = {
        geom.meshname for geom in geoms if geom.meshname and (geom.contype or geom.conaffinity)
    }
    for mesh in spec.meshes:
        if mesh.name not in colliding:
            mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
    # and a look weighs nothing: a body's mass is what collides (or its own authored mass)
    for geom in geoms:
        if geom.meshname and geom.meshname not in colliding:
            geom.density = 0.0


def fuse_static_bodies(spec: mujoco.MjSpec, robot_ids: Sequence[str]) -> None:
    """Fuse every jointless body into its parent (MuJoCo's fusestatic), except each robot's bodies with the hardware mounted under them (whose frames its sensors read) and the bodies they hang off, which the world reports by name."""
    prefixes = tuple(f"{robot_id}/" for robot_id in robot_ids)
    world = spec.worldbody.name
    kept: set[str] = set()
    carried = {body.name for body in spec_bodies(spec) if (body.name or "").startswith(prefixes)}
    # spec_bodies lists a parent before its children, so one pass carries each robot's whole subtree.
    for body in spec_bodies(spec):
        if body.name and body.parent is not None and body.parent.name in carried:
            carried.add(body.name)
    for body in spec_bodies(spec):
        if body.name not in carried:
            continue
        while body is not None and body.name != world and body.name not in kept:
            kept.add(body.name)
            body = body.parent
    # A body MuJoCo is told not to fuse (one spec.delete of a marking element each would copy the whole model each time).
    for body in spec_bodies(spec):
        if body.name in kept:
            body.fuse = False
    spec.compiler.fusestatic = True
    # Compiling fuses the spec itself, so it then compiles again with nothing left to fuse.
    spec.compile()
    spec.compiler.fusestatic = False


def _cache_key(
    scene: Path, simulated: Sequence[SimulatedRobot], fuse_static: bool, looks: bool = False
) -> tuple[str, str] | None:
    """None when a file it references is missing (so its bytes can't be keyed), else (slot, key): the slot names which world this is (its scene's root prim and robots), the key hashes every byte it is built from."""
    robots = sorted((r.robot_id, r.model.root_link, r.free) for r in simulated)
    digest = hashlib.sha256()
    for part in (mujoco.__version__, repr(robots), repr(fuse_static)):
        digest.update(part.encode())
    # The code that turns a layer into the model, so changing it rebuilds.
    for source in (world_source.__file__, names_source.__file__, __file__):
        digest.update(Path(source).read_bytes())
    scanned = _scene_files(scene)
    if scanned is None:
        return None
    root, files = scanned
    # keyed by content, not location: paths relative to the files' folder, that folder blanked out of their text
    others = [str(Path(f).parent) for f in files if Path(f).resolve() != scene.resolve()]
    base = os.path.commonpath(others) if others else ""
    # A texture can't change the compiled world (it keeps no visuals) or what rays see (opacity is read only as a value), so editing one rebuilds nothing.
    # each fetched hardware's folder named the same first, so a path is relative to the same base in every run
    portable = _unbundled(base)
    for file in (f for f in files if not f.lower().endswith(TEXTURE_SUFFIXES)):
        digest.update(
            (
                os.path.relpath(_unbundled(file), portable)
                if Path(file).resolve() != scene.resolve()
                else "<scene>"
            ).encode()
        )
        data = (
            _cached_without_looks(file)
            if not looks and Path(file).suffix.lower() in USD_SUFFIXES
            else None
        )
        textual = data is not None or file.lower().endswith((".usda", ".usd"))
        if data is None:
            data = Path(file).read_bytes()
        if textual:
            text = _unbundled(data.decode("utf-8", "surrogateescape"))
            data = (text.replace(portable, "<base>") if base else text).encode(
                "utf-8", "surrogateescape"
            )
        digest.update(data)
    if not looks:
        _prune_layer_cache()
    slot = hashlib.sha256(f"{root}{robots}".encode()).hexdigest()[:8]
    return f"{root}-{slot}", digest.hexdigest()[:24]


# Properties that only change how a surface looks, never what collides or what rays see (opacity is kept, as rays read it).
LOOK_PREFIXES = (
    "inputs:",
    "primvars:displayColor",
    "primvars:st",
    "primvars:normals",
    "normals",
    "dimos:look:",
)
SEEN_INPUTS = ("inputs:opacity", "inputs:opacityThreshold")


# A fetched hardware's files sit in a folder named by a hash of their content, which the key already reads.
_BUNDLE = re.compile(r"hardware_files/[0-9a-f]+/")


def _unbundled(text: str) -> str:
    """``text`` with each fetched hardware's folder named the same, so the key reads content, not where it was fetched to."""
    return _BUNDLE.sub("hardware_files/<bundle>/", text)


def _prune_layer_cache() -> None:
    """Bound only completed layer entries, keeping the most recently used."""
    entries = []
    for path in (CACHE / "layers").glob("*.physics"):
        try:
            stat = path.stat()
        except FileNotFoundError:
            continue
        entries.append((stat.st_mtime_ns, path, stat.st_size))
    total = sum(size for _, _, size in entries)
    for _, path, size in sorted(entries):
        if total <= LAYER_CACHE_MAX_BYTES:
            break
        path.unlink(missing_ok=True)
        total -= size


def _cached_without_looks(file: str) -> bytes | None:
    """Reuse each unchanged layer's physics serialization across whole-scene edits.

    The entry depends on file content, serializer source and USD version, not
    timestamps or its fetched bundle folder. Relative references remain authored
    here; _cache_key still resolves and keys every dependency separately.
    """
    from dimos.utils.usd_utils.pxr import load_pxr

    digest = hashlib.sha256(Path(__file__).read_bytes())
    digest.update(repr(load_pxr().Usd.GetVersion()).encode())
    with open(file, "rb") as source:
        content = hashlib.file_digest(source, "sha256").digest()
        digest.update(content)
    path = CACHE / "layers" / f"{digest.hexdigest()}.physics"
    try:
        stored = path.read_bytes()
    except FileNotFoundError:
        stored = b""
    checksum, separator, data = stored.partition(b"\n")
    if separator and checksum == hashlib.sha256(data).hexdigest().encode():
        try:
            os.utime(path, None)
        except FileNotFoundError:
            pass  # Another cache user may have evicted the entry we already read.
        return data
    if stored:
        logger.warning(f"sim2: rebuilding corrupt layer cache {path}")
    data = _without_looks(file)
    with open(file, "rb") as source:
        if hashlib.file_digest(source, "sha256").digest() != content:
            return None  # An edit during serialization must not poison this entry.
    if data is not None:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary: Path | None = None
        try:
            with tempfile.NamedTemporaryFile(
                dir=path.parent, prefix=path.name, suffix=".partial", delete=False
            ) as output:
                temporary = Path(output.name)
                output.write(hashlib.sha256(data).hexdigest().encode() + b"\n" + data)
            temporary.replace(path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
    return data


def _without_looks(file: str) -> bytes | None:
    """A layer as text of every spec in it but the properties only a look reads; None when it can't be read (then keyed by its bytes)."""
    from dimos.utils.usd_utils.pxr import load_pxr

    sdf = load_pxr().Sdf
    layer = sdf.Layer.OpenAsAnonymous(file)
    if layer is None:
        return None
    paths: list[Any] = []
    layer.Traverse(sdf.Path.absoluteRootPath, paths.append)
    offsets = [(o.offset, o.scale) for o in layer.subLayerOffsets]
    root = _info(layer.pseudoRoot, skip={"subLayerOffsets"})
    if root is None:
        return None
    lines = [repr(offsets), root]
    for path in sorted(paths, key=str):
        if path.IsPrimPath() or path.IsPrimVariantSelectionPath():
            spec = layer.GetPrimAtPath(path)
            if spec is None:
                continue
        elif path.IsPropertyPath():
            name = path.name
            if name.startswith(LOOK_PREFIXES) and not name.startswith(SEEN_INPUTS):
                continue
            spec = layer.GetPropertyAtPath(path)
            if spec is None:
                continue
        else:
            continue
        info = _info(spec)
        if info is None:
            return None
        lines.append(f"{path} {info}")
    return "\n".join(lines).encode()


def _text(value: Any) -> str:
    """A field's value as text that names its content: a list op (references, apiSchemas...) prints its address, so its items are listed instead."""
    if hasattr(value, "prependedItems"):
        parts = (
            "explicitItems",
            "prependedItems",
            "appendedItems",
            "deletedItems",
            "orderedItems",
            "addedItems",
        )
        return repr((value.isExplicit, [list(getattr(value, part, [])) for part in parts]))
    # an array (points, indices) is hashed as its numbers, far faster than printed
    if type(value).__module__.endswith("Vt"):
        try:
            return hashlib.sha256(np.asarray(value).tobytes()).hexdigest()
        except (TypeError, ValueError):
            pass
    return repr(value)


def _info(spec: Any, skip: frozenset[str] | set[str] = frozenset()) -> str | None:
    """Every field of a spec as text; None when one can't be read in Python (its layer is then keyed by its bytes)."""
    fields = []
    for key in sorted(spec.ListInfoKeys()):
        if key in skip:
            continue
        try:
            fields.append((key, _text(spec.GetInfo(key))))
        except TypeError:
            return None
    return repr(fields)


def _scene_files(scene: Path) -> tuple[str, list[str]] | None:
    """The scene's root prim name and every file a stage of it opens: its layer, each sublayer and reference, and their assets."""
    if scene.suffix.lower() not in USD_SUFFIXES:
        return scene.stem, [str(scene)]
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    layers, assets, unresolved = pxr.UsdUtils.ComputeAllDependencies(pxr.Sdf.AssetPath(str(scene)))
    if unresolved:
        logger.warning(
            f"sim2: not caching the world: {scene} references missing files {unresolved}"
        )
        return None
    opened = pxr.Sdf.Layer.FindOrOpen(str(scene))
    root = (opened.defaultPrim if opened is not None else "") or scene.stem
    return root, sorted({layer.realPath for layer in layers} | {str(asset) for asset in assets})


def _save(model: mujoco.MjModel, path: Path) -> None:
    """Write the model so a reader sees all of it or none; each writer, thread or process, has its own partial."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=path.parent, prefix=f"{path.name}.", suffix=".partial", delete=False
    ) as partial:
        pass
    mujoco.mj_saveModel(model, partial.name, None)
    Path(partial.name).replace(path)
