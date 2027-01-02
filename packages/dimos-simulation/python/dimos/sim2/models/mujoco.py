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


"""Load the composed USD directly with MuJoCo's native USD importer."""

from importlib import import_module
from importlib.util import find_spec
from pathlib import Path
import sys

import mujoco

from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import materialize_scene
from dimos.utils.usd_utils.frames import named_frame_paths, world_frame_prims
from dimos.utils.usd_utils.pxr import load_pxr, open_stage


def register_usd_reader() -> None:
    """Load the optional native importer before asking MuJoCo to read a USD layer."""
    # On Linux MuJoCo's USD plugin exports symbols that can crash a
    # subsequently loaded Drake parser. Use the same order as test collection.
    if sys.platform == "linux" and find_spec("pydrake") is not None:
        import_module("pydrake.multibody.parsing")
    try:
        import_module("mujoco._usd")
    except ImportError as exc:
        raise ImportError(
            "MuJoCo's USD importer requires dimos-simulation[sim2] on Python 3.11-3.13 "
            "(uv sync --package dimos-simulation --python 3.12 --extra sim2)."
        ) from exc


def read_spec(usd: str, *, named_sites: bool = False) -> mujoco.MjSpec:
    """Import a resolved layer and keep composed frame IDs across simulation and rendering."""
    register_usd_reader()
    local = materialize_scene(UsdModel.from_layer(usd))
    spec = mujoco.MjSpec.from_file(str(local.source_path))
    if named_sites:
        add_named_sites(spec, Path(str(local.source_path)))
    bind_names(spec, world_frame_prims(open_stage(local.usd, root=local.asset_root)))
    spec.compiler.fusestatic = False
    return spec


def add_named_sites(spec: mujoco.MjSpec, layer: Path) -> None:
    """A site for each prim the world names as a tf frame (a mount, a sensor's frame) that MuJoCo made no body of, on the body it rides."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(layer))
    # MuJoCo names a body and a site by its prim path.
    bodies = {body.name: body for body in spec.bodies}
    taken = {*bodies, *(site.name for site in spec.sites)}
    cache = pxr.UsdGeom.XformCache()
    named = {path for top in stage.Traverse() for path in named_frame_paths(top)}
    for path in sorted(named, key=str):
        prim = stage.GetPrimAtPath(path)
        if str(path) in taken or not prim or not prim.IsA(pxr.UsdGeom.Xformable):
            continue
        holder = prim.GetParent()
        while holder and not holder.IsPseudoRoot() and str(holder.GetPath()) not in bodies:
            holder = holder.GetParent()
        if holder and not holder.IsPseudoRoot():
            body, (offset, _) = (
                bodies[str(holder.GetPath())],
                cache.ComputeRelativeTransform(prim, holder),
            )
        else:
            body, offset = spec.worldbody, cache.GetLocalToWorldTransform(prim)
        placed = pxr.Gf.Transform(offset)
        quat = placed.GetRotation().GetQuat()
        body.add_site(
            name=str(path),
            size=(0.001, 0.001, 0.001),
            rgba=(0, 0, 0, 0),
            pos=list(placed.GetTranslation()),
            quat=[quat.GetReal(), *quat.GetImaginary()],
        )


def bind_names(spec: mujoco.MjSpec, prims: dict[str, str]) -> None:
    """Bind native paths to the same mounted frame IDs as HardwareModule."""
    frames = {path: name for name, path in prims.items()}
    names = {}
    for kind in ("bodies", "joints", "sites", "cameras"):
        used: set[str] = set()
        for element in getattr(spec, kind):
            old = element.name
            if not old:
                continue
            path = old.lstrip("/")
            name = frames.get(path, path)
            if name in used:
                raise ValueError(f"duplicate USD {kind} ID: {name}")
            used.add(name)
            names[old] = name
            element.name = name
    # Follow references when replacing importer-generated paths, as in Jeff's loader.
    for kind, fields in {
        "actuators": ("target", "refsite", "slidersite"),
        "sensors": ("objname", "refname"),
        "equalities": ("name1", "name2"),
        "excludes": ("bodyname1", "bodyname2"),
    }.items():
        for element in getattr(spec, kind):
            for field in fields:
                value = getattr(element, field)
                if value in names:
                    setattr(element, field, names[value])
    for actuator in spec.actuators:
        actuator.name = actuator.target
