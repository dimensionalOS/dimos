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

"""The physics world's MjModel: the scene's static bodies fused into the world body, kept on disk keyed by everything it is built from."""

from collections.abc import Sequence
import hashlib
import os
from pathlib import Path
import tempfile
from typing import TYPE_CHECKING

import mujoco
import numpy as np

from dimos.constants import CACHE_DIR
from dimos.packages.sim2.modules.view_sensor import (
    world as world_source,
    world_shapes as shapes_source,
)
from dimos.packages.sim2.modules.view_sensor.world import USD_SUFFIXES, compile_world
from dimos.packages.sim2.modules.view_sensor.world_shapes import write_world_shapes
from dimos.packages.sim2.protocols import names as names_source
from dimos.packages.sim2.protocols.sim import SimulatedRobot
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.robot.assets.model import UsdModel

logger = setup_logger()

# Under this user's cache, as the scene layers it is built from are.
CACHE = CACHE_DIR / "sim2-mujoco"


def world_model(
    scene: Path, simulated: Sequence[SimulatedRobot], *, fuse_static: bool, cache: bool
) -> tuple[mujoco.MjModel, Path | None]:
    """The compiled world, from the cache when nothing it is built from changed, else built and cached in place of the last one of this scene and robots; with its shapes file (write_world_shapes) beside it, None when it is not cached."""
    if not cache:
        return _build(scene, simulated, fuse_static), None
    keyed = _cache_key(scene, simulated, fuse_static)
    if keyed is None:
        return _build(scene, simulated, fuse_static), None
    slot, key = keyed
    path = CACHE / f"{slot}-{key}.mjb"
    # Keyed by its writer too, so changing the file's layout rewrites it without compiling the world again.
    writer = hashlib.sha256(Path(shapes_source.__file__).read_bytes()).hexdigest()[:8]
    shapes = CACHE / f"{slot}-{key}-{writer}.shapes"
    if path.exists():
        model = mujoco.MjModel.from_binary_path(str(path))
    else:
        model = _build(scene, simulated, fuse_static)
        _save(model, path)
        logger.info(f"sim2: cached the compiled world at {path}")
    if not shapes.exists():
        write_world_shapes(model, shapes)
    # A world of the same scene and robots built from anything older is never read again.
    for stale in [*CACHE.glob(f"{slot}-*.mjb"), *CACHE.glob(f"{slot}-*.shapes")]:
        if stale not in (path, shapes):
            stale.unlink(missing_ok=True)
    return model, shapes


def temporary_shapes(model: mujoco.MjModel) -> Path:
    """``model``'s shapes in a file of their own, for a world not cached; its user removes it."""
    with tempfile.NamedTemporaryFile(prefix="sim2-world-", suffix=".shapes", delete=False) as file:
        path = Path(file.name)
    write_world_shapes(model, path)
    return path


def scene_shapes(usd: "UsdModel", simulated: Sequence[SimulatedRobot]) -> tuple[Path, bool]:
    """The shapes file of a composed world as the MuJoCo world compiles it (from its cache when it has one), for a world run on another engine; and whether it is a temporary file its user removes."""
    from dimos.packages.sim2.protocols.drives import usd_with_mjc_servos
    from dimos.packages.sim2.protocols.scene import usd_layer

    model, cached = world_model(
        usd_layer(usd, transform=usd_with_mjc_servos), simulated, fuse_static=True, cache=True
    )
    return (cached, False) if cached is not None else (temporary_shapes(model), True)


def png_textures(spec: mujoco.MjSpec) -> None:
    """Point each texture MuJoCo cannot decode (it reads PNG only) at a PNG copy in the cache, made once per image content."""
    for texture in spec.textures:
        source = Path(texture.file) if texture.file else None
        if source is None or source.suffix.lower() == ".png" or not source.is_file():
            continue
        from PIL import Image

        png = CACHE / "textures" / f"{hashlib.sha256(source.read_bytes()).hexdigest()}.png"
        if not png.exists():
            png.parent.mkdir(parents=True, exist_ok=True)
            staging = png.with_suffix(f".{os.getpid()}.tmp")
            with Image.open(source) as image:
                image.save(staging, format="PNG")
            staging.replace(png)
        texture.file = str(png)


def drop_degenerate_meshes(spec: mujoco.MjSpec) -> None:
    """Drop each purely visual mesh MuJoCo refuses to compile (under 4 vertices, or no area); a colliding one is an error naming it."""
    flat = []
    for mesh in spec.meshes:
        vertices = np.asarray(mesh.uservert, float).reshape(-1, 3)
        faces = np.asarray(mesh.userface, int).reshape(-1, 3)
        if len(vertices) >= 4 and (len(faces) == 0 or _area(vertices, faces) > 1e-12):
            continue
        flat.append(mesh.name)
    if not flat:
        return
    gone = set(flat)
    for geom in list(spec.geoms):
        if geom.meshname not in gone:
            continue
        if geom.contype or geom.conaffinity:
            raise ValueError(
                f"{geom.name or geom.meshname}: a colliding mesh with no volume to collide with"
            )
        spec.delete(geom)
    for mesh in list(spec.meshes):
        if mesh.name in gone:
            spec.delete(mesh)
    logger.info(
        f"sim2: dropped {len(flat)} visual meshes MuJoCo cannot compile (under 4 vertices or no area)"
    )


def _area(vertices: "np.ndarray", faces: "np.ndarray") -> float:
    a, b, c = (vertices[faces[:, i]] for i in range(3))
    return float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2)


def drop_looks(spec: mujoco.MjSpec) -> None:
    """Drop every material and texture, which physics never reads; a geom keeps its material's alpha, which rays read (world_shapes)."""
    materials = {material.name: material for material in spec.materials}
    for geom in spec.geoms:
        if geom.material:
            material = materials.get(geom.material)
            if material is not None:
                geom.rgba = [*geom.rgba[:3], material.rgba[3]]
            geom.material = ""
    for element in [*spec.materials, *spec.textures]:
        spec.delete(element)


def _build(scene: Path, simulated: Sequence[SimulatedRobot], fuse_static: bool) -> mujoco.MjModel:
    spec = compile_world(scene, simulated)
    drop_looks(spec)
    drop_degenerate_meshes(spec)
    if fuse_static:
        fuse_static_bodies(spec, [robot.robot_id for robot in simulated])
    return spec.compile()


def fuse_static_bodies(spec: mujoco.MjSpec, robot_ids: Sequence[str]) -> None:
    """Fuse every jointless body into its parent (MuJoCo's fusestatic), except each robot's bodies with the hardware mounted under them (whose frames its sensors read) and the bodies they hang off, which the world reports by name."""
    prefixes = tuple(f"{robot_id}/" for robot_id in robot_ids)
    world = spec.worldbody.name
    kept: set[str] = set()
    carried = {body.name for body in spec.bodies if (body.name or "").startswith(prefixes)}
    # spec.bodies lists a parent before its children, so one pass carries each robot's whole subtree.
    for body in spec.bodies:
        if body.name and body.parent is not None and body.parent.name in carried:
            carried.add(body.name)
    for body in spec.bodies:
        if body.name not in carried:
            continue
        while body is not None and body.name != world and body.name not in kept:
            kept.add(body.name)
            body = body.parent
    # MuJoCo leaves a body some element names unfused, so each kept body is named by a sensor for this compile only.
    marks = [
        spec.add_sensor(
            type=mujoco.mjtSensor.mjSENS_FRAMEPOS, objtype=mujoco.mjtObj.mjOBJ_BODY, objname=name
        )
        for name in kept
    ]
    spec.compiler.fusestatic = True
    # Compiling fuses the spec itself, so the marks can go and it compiles again unmarked.
    spec.compile()
    spec.compiler.fusestatic = False
    for mark in marks:
        spec.delete(mark)


def _cache_key(
    scene: Path, simulated: Sequence[SimulatedRobot], fuse_static: bool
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
    for file in files:
        digest.update(file.encode())
        digest.update(Path(file).read_bytes())
    slot = hashlib.sha256(f"{root}{robots}".encode()).hexdigest()[:8]
    return f"{root}-{slot}", digest.hexdigest()[:24]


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
