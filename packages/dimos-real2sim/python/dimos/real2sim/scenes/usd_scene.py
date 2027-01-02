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

"""OpenUSD scene packaging, content identity and native MuJoCo compilation."""

from __future__ import annotations

import hashlib
from importlib import import_module
import importlib.util
from pathlib import Path
import tempfile
from zipfile import ZipFile

import mujoco

from dimos.constants import CACHE_DIR
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.assets import (
    publish_usd_assets,
    referenced_asset_paths,
    resolve_usd_assets,
)
from dimos.utils.usd_utils.frames import named_frame_paths, world_frame_prims
from dimos.utils.usd_utils.lfs import pull_lfs_files, pull_usd_assets
from dimos.utils.usd_utils.pxr import Stage, layer_from, load_pxr, open_stage
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems

USD_SUFFIXES = frozenset({".usd", ".usda", ".usdc", ".usdz"})
_CACHE = CACHE_DIR / "scenes-usd"
_SCHEMA = Path(__file__).parent / "schema"


def register_spawn_schema() -> None:
    """Register DimosSpawnAPI with OpenUSD before opening stages that apply it."""
    from pxr import Plug

    Plug.Registry().RegisterPlugins(str(_SCHEMA))


if importlib.util.find_spec("pxr") is not None:
    load_pxr()  # Register MuJoCo's USD schemas before opening the OpenUSD plug-in registry.
    register_spawn_schema()


def _write_whole(out: Path, data: bytes) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=out.parent, prefix=f"{out.name}.", suffix=".partial", delete=False
    ) as partial:
        partial.write(data)
    Path(partial.name).replace(out)


def layer_file(layer: str, called: str = "layer") -> Path:
    out = _CACHE / f"{called}-{hashlib.sha256(layer.encode()).hexdigest()[:16]}.usda"
    if not out.exists():
        _write_whole(out, layer.encode())
    return out


def _package_layer(path: Path) -> Path:
    """Extract a USDZ with an ASCII .usda root layer and relative assets into a content-addressed directory."""
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
        folder = (_CACHE / "usdz" / digest.hexdigest()).resolve()
        with ZipFile(source) as package:
            entry, *assets = package.infolist()
            if not entry.filename.endswith(".usda"):
                raise ValueError("Expected an ASCII .usda root layer first in a USDZ")
            for member in [*assets, entry]:
                if member.is_dir():
                    continue
                target = (folder / member.filename).resolve()
                if not target.is_relative_to(folder):
                    raise ValueError(f"Asset outside the USDZ: {member.filename}")
                if not target.is_file():
                    _write_whole(target, package.read(member))
    return folder / entry.filename


def scene_usd(path: Path) -> UsdModel:
    """Open a text USD stage or a portable USDZ with a text entry layer."""
    pull_lfs_files([path])
    if path.suffix.lower() == ".usdz":
        path = _package_layer(path)
    text = path.read_text()
    pull_usd_assets([text], root=path.parent)
    return UsdModel.from_layer(text, path)


def editable_scene(path: Path) -> UsdModel:
    """A loose candidate must keep the same asset root as the source layer."""
    source = scene_usd(path)
    if path.suffix.lower() == ".usdz" and referenced_asset_paths(source.usd, source.asset_root):
        raise ValueError("Extract the USDZ with its assets and edit the entry .usda")
    return source


def scene_revision(scene: UsdModel) -> str:
    """Canonical SHA-256 over the stage and public relative asset names."""
    canonical, assets = publish_usd_assets(scene.usd, scene.asset_root)
    digest = hashlib.sha256(canonical.encode())
    if any(Path(name).suffix.lower() in USD_SUFFIXES for name in assets):
        stage = open_stage(scene.usd, root=scene.asset_root)
        if errors := stage.GetCompositionErrors():
            raise ValueError(f"Unresolved scene dependencies: {errors}")
        # with_hashes() covers direct references. Sublayers have no owning prim,
        # and a referenced assembly can have a layer stack of its own.
        stack = stage.GetLayerStack(False)
        root = stage.GetRootLayer()
        direct = {root.ComputeAbsolutePath(path) for path in root.GetCompositionAssetDependencies()}
        nested = {
            layer.realPath
            for layer in stage.GetUsedLayers()
            if layer.realPath and layer not in stack
        }
        paths = [layer.realPath for layer in stack[1:]]
        for path in paths + sorted(nested - direct):
            digest.update(hashlib.sha256(Path(path).read_bytes()).digest())
    return digest.hexdigest()


def materialize_scene(scene: UsdModel) -> UsdModel:
    root = str(scene.source_path.parent) if scene.source_path else ""
    usd = resolve_usd_assets(scene.usd, root)
    path = _CACHE / "scenes" / (hashlib.sha256(usd.encode()).hexdigest() + ".usda")
    if not path.exists():
        _write_whole(path, usd.encode())
    return UsdModel.from_file(path)


def skeleton_scene(scene: UsdModel) -> UsdModel:
    """Move inline mesh arrays to content-addressed sidecars for HardwareModule consumers."""
    pxr = load_pxr()
    layer = layer_from(pxr, scene.usd, "scene skeleton", scene.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    for prim in list(stage.Traverse()):
        if not prim.IsA(pxr.UsdGeom.Mesh):
            continue
        spec = layer.GetPrimAtPath(prim.GetPath())
        if not spec:
            continue
        arrays = [
            field
            for field in spec.attributes.values()
            if field.typeName.isArray
            and (
                field.name
                in {
                    "points",
                    "faceVertexCounts",
                    "faceVertexIndices",
                    "normals",
                    "holeIndices",
                    "cornerIndices",
                    "cornerSharpnesses",
                    "creaseLengths",
                    "creaseIndices",
                    "creaseSharpnesses",
                }
                or field.name.startswith("primvars:st")
            )
        ]
        if not arrays:
            continue
        mesh = pxr.Usd.Stage.CreateInMemory()
        target = pxr.UsdGeom.Mesh.Define(mesh, "/Mesh").GetPrim()
        mesh.SetDefaultPrim(target)
        for field in arrays:
            pxr.Sdf.CopySpec(
                layer, field.path, mesh.GetRootLayer(), target.GetPath().AppendProperty(field.name)
            )
            spec.RemoveProperty(field)
        path = layer_file(str(mesh.GetRootLayer().ExportToString()), "mesh")
        prim.GetReferences().AddReference(str(path))
    return UsdModel.from_layer(str(layer.ExportToString()), scene.source_path).with_hashes()


def reviewed_usd(path: Path, revision: str) -> UsdModel:
    """Verify the full scene and referenced asset digests before extracting mesh sidecars."""
    scene = scene_usd(path.resolve())
    if scene_revision(scene.with_hashes()) != revision:
        raise ValueError("The reviewed USD or a referenced asset changed")
    result = skeleton_scene(scene)
    problems = usd_skeleton_problems(result)
    if problems:
        raise ValueError("\n".join(problems))
    return result


def _sliding_friction(layer: Path) -> dict[str, float]:
    """Sliding friction per prim path from bound physics materials, which MuJoCo's USD reader omits."""
    if layer.suffix.lower() not in USD_SUFFIXES:
        return {}
    from pxr import UsdShade

    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(layer))
    friction = {}
    for prim in stage.Traverse(pxr.Usd.TraverseInstanceProxies()):
        if not prim.IsA(pxr.UsdGeom.Gprim):
            continue
        material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")
        if material:
            value = material.GetPrim().GetAttribute("physics:dynamicFriction").Get()
            if value is not None:
                friction[str(prim.GetPath())] = float(value)
    return friction


def apply_sliding_friction(spec: mujoco.MjSpec, layer: Path) -> int:
    friction = _sliding_friction(layer)
    if not friction:
        return 0
    applied = 0
    for geom in spec.geoms:
        wanted = friction.get(geom.name)
        if wanted is None or wanted == geom.friction[0]:
            continue
        geom.friction = (wanted, geom.friction[1], geom.friction[2])
        applied += 1
    return applied


def add_named_sites(spec: mujoco.MjSpec, layer: Path) -> None:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(layer))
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


def _bind_surface_inputs(spec: mujoco.MjSpec, stage: Stage) -> None:
    """Carry constant opacity and tangent normals omitted by MuJoCo 4.2's USD importer."""
    from pxr import UsdShade

    for material in spec.materials:
        shader, _, _ = UsdShade.Material.Get(stage, material.name).ComputeSurfaceSource()
        opacity = shader.GetInput("opacity")
        if opacity and not opacity.HasConnectedSource() and (alpha := opacity.Get()) is not None:
            material.rgba[3] = alpha
        normal = shader.GetInput("normal")
        if not normal:
            continue
        for output in normal.GetValueProducingAttributes(shaderOutputsOnly=True):
            texture = UsdShade.Shader(output.GetPrim())
            if texture.GetIdAttr().Get() != "UsdUVTexture":
                continue
            name = str(texture.GetPath())
            if spec.texture(name) is None:
                (asset,) = texture.GetInput("file").GetValueProducingAttributes()
                spec.add_texture(
                    name=name,
                    type=mujoco.mjtTexture.mjTEXTURE_2D,
                    colorspace=mujoco.mjtColorSpace.mjCOLORSPACE_LINEAR,
                    file=asset.Get().resolvedPath,
                )
            material.textures[mujoco.mjtTextureRole.mjTEXROLE_NORMAL] = name


def _bind_names(spec: mujoco.MjSpec, stage: Stage) -> None:
    prims = world_frame_prims(stage)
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


def build_scene(
    scene: UsdModel,
    dt_ns: int = 2_000_000,
    *,
    kinematic: bool = False,
    gravity_world: tuple[float, float, float] = (0, 0, -9.81),
) -> mujoco.MjSpec:
    if not 0 < dt_ns <= 20_000_000:
        raise ValueError("dt must be in (0, .02] seconds")
    try:
        import_module("mujoco._usd")
    except ImportError as exc:
        raise ImportError(
            "Real2Sim requires MuJoCo's USD importer: install dimos-real2sim on Python 3.11-3.13"
        ) from exc
    root = str(scene.source_path.parent) if scene.source_path else ""
    usd = resolve_usd_assets(scene.usd, root)
    if kinematic:
        pxr = load_pxr()
        stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "sensor geometry", root or None))
        instances = []
        remove = []
        for prim in stage.Traverse(pxr.Usd.TraverseInstanceProxies()):
            if prim.IsInstance():
                instances.append(prim.GetPath())
            if prim.IsA(pxr.UsdPhysics.Joint) or str(prim.GetTypeName()).startswith(
                ("MjcActuator", "MjcSensor", "MjcTendon", "MjcKeyframe")
            ):
                remove.append(prim.GetPath())
            elif prim.IsA(pxr.UsdGeom.Gprim):
                group = prim.GetAttribute("mjc:group").Get()
                imageable = pxr.UsdGeom.Imageable(prim)
                if (
                    imageable.ComputeVisibility() == pxr.UsdGeom.Tokens.invisible
                    or imageable.ComputePurpose() == pxr.UsdGeom.Tokens.guide
                    or (group is not None and group >= 3)
                ):
                    remove.append(prim.GetPath())
        with pxr.Sdf.ChangeBlock():
            # Only the camera copy needs editable descendants to hide joints and guides.
            for path in instances:
                pxr.Sdf.CreatePrimInLayer(stage.GetRootLayer(), path).instanceable = False
            for path in remove:
                pxr.Sdf.CreatePrimInLayer(stage.GetRootLayer(), path).active = False
        usd = str(stage.GetRootLayer().ExportToString())
    local = materialize_scene(UsdModel.from_layer(usd))
    spec = mujoco.MjSpec.from_file(str(local.source_path))
    if kinematic:
        add_named_sites(spec, Path(str(local.source_path)))
    else:
        apply_sliding_friction(spec, Path(str(local.source_path)))
    stage = open_stage(local.usd, root=local.asset_root)
    _bind_surface_inputs(spec, stage)
    _bind_names(spec, stage)
    spec.option.timestep = dt_ns / 1e9
    spec.option.gravity = gravity_world
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.compiler.fusestatic = False
    if not kinematic:
        return spec
    for kind in (
        "actuators",
        "sensors",
        "tendons",
        "equalities",
        "excludes",
        "pairs",
        "keys",
        "joints",
    ):
        for element in list(getattr(spec, kind)):
            spec.delete(element)
    for body in list(spec.bodies)[1:]:
        body.mocap = True
    return spec


def compile_scene(
    scene: UsdModel,
    dt_ns: int = 2_000_000,
    *,
    gravity_world: tuple[float, float, float] = (0, 0, -9.81),
) -> mujoco.MjModel:
    return build_scene(scene, dt_ns, gravity_world=gravity_world).compile()
