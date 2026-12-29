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

from collections.abc import Callable, Sequence
from hashlib import sha256
from pathlib import Path
from typing import Any

from dimos.constants import CACHE_DIR
from dimos.core.module import Module, ModuleConfig
from dimos.core.module_events import ModuleEvent
from dimos.core.rpc_client import RPCClient
from dimos.hardware.hardware_file_client import fetch_hardware_files
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import meeting
from dimos.sim2.protocols.devices import HardwareSpec
from dimos.sim2.scene import check_spawn_fits, overlay_usds
from dimos.utils.safe_thread_map import safe_thread_map
from dimos.utils.usd_utils.assets import publish_usd_assets, resolve_usd_assets
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.layers import usd_moved_under
from dimos.utils.usd_utils.lfs import pull_usd_assets
from dimos.utils.usd_utils.pxr import frame_path, layer_from, load_pxr, open_stage


class SceneConfig(ModuleConfig):
    # A supplied complete USD is useful for a physics test. Blueprints normally
    # leave this empty and contribute HardwareModules instead.
    scene: UsdModel | Path | None = None


def when_scene_modules_started(
    module: Module,
    compose: Callable[[list[Any]], None],
    fail: Callable[[Exception], None],
) -> None:
    """Call ``compose`` once every deployed provider has started (in deployment order), or ``fail`` if one crashes first."""
    names = module.config.deployed_modules
    if not names:
        compose([])
        return
    clients: dict[str, RPCClient] = {}
    complete = False

    def receive(event: ModuleEvent) -> None:
        nonlocal complete
        if complete or event.name not in names:
            return
        if event.event == "module_crashed":
            complete = True
            fail(RuntimeError(f"scene provider {event.name} crashed: {event.error}"))
        elif event.gone:
            clients.pop(event.name, None)
        elif event.event == "module_started":
            clients[event.name] = module.module_client(event)
            if len(clients) == len(names):
                complete = True
                compose([clients[name] for name in names])

    module.watch_modules(receive)


def fetched_usd(namespace: str) -> str:
    """Resolve the hardware file service's verified assets on this host."""
    local = fetch_hardware_files(namespace)
    return resolve_usd_assets(local.read_text(), str(local.parent))


def compose_scene(modules: Sequence[Any]) -> UsdModel:
    hardware = meeting(HardwareSpec, modules)

    def fetch(module: Any) -> tuple[str, str | None]:
        namespace = module.instance_name.rpartition("/")[0]
        return fetched_usd(namespace), module.attached_to()

    return compose_usds(safe_thread_map(hardware, fetch))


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
    # A part's namespace is its mount's tf frame, which some part already placed has, so parents go first.
    prims = world_frame_prims(open_stage(roots[0]))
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
    check_spawn_fits(roots[0], mounted)
    return UsdModel.from_layer(overlay_usds(roots[0], mounted))


def scene_revision(scene: UsdModel) -> int:
    """The scene's WorldState.model_revision: the first 8 bytes of its canonical USD's sha256, as a big-endian signed int64."""
    # Physics and a renderer may fetch the same files into different host caches.
    # Reuse the file server's public asset names so cache paths are not identity.
    root = scene.source_path.parent if scene.source_path else None
    canonical, _ = publish_usd_assets(scene.usd, root)
    return int.from_bytes(sha256(canonical.encode()).digest()[:8], "big", signed=True)


def materialize_scene(scene: UsdModel) -> UsdModel:
    root = str(scene.source_path.parent) if scene.source_path else ""
    usd = resolve_usd_assets(scene.usd, root)
    path = CACHE_DIR / "sim2" / "scenes" / (sha256(usd.encode()).hexdigest() + ".usda")
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        path.write_text(usd)
    return UsdModel.from_file(path)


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


def sensor_model(kind: str, frame: str) -> UsdModel:
    """A single rigid sensor frame under its hardware root, before mounting."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    pxr.UsdGeom.SetStageMetersPerUnit(stage, 1)
    pxr.UsdGeom.SetStageUpAxis(stage, pxr.UsdGeom.Tokens.z)
    top = pxr.UsdGeom.Xform.Define(stage, f"/{kind}").GetPrim()
    stage.SetDefaultPrim(top)
    path = top.GetPath().AppendChild(pxr.Tf.MakeValidIdentifier(frame))
    body = pxr.UsdGeom.Xform.Define(stage, path).GetPrim()
    pxr.UsdPhysics.RigidBodyAPI.Apply(body)
    return UsdModel.from_layer(str(stage.GetRootLayer().ExportToString()))
