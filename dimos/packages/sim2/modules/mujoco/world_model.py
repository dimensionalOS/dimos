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
from pathlib import Path
import tempfile
from typing import TYPE_CHECKING

import mujoco

from dimos.constants import CACHE_DIR
from dimos.packages.sim2.modules.mujoco import world_shapes as shapes_source
from dimos.packages.sim2.modules.mujoco.world_shapes import write_world_shapes
from dimos.packages.sim2.modules.view_sensor import world as world_source
from dimos.packages.sim2.modules.view_sensor.world import USD_SUFFIXES, compile_world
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


def _build(scene: Path, simulated: Sequence[SimulatedRobot], fuse_static: bool) -> mujoco.MjModel:
    spec = compile_world(scene, simulated)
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
