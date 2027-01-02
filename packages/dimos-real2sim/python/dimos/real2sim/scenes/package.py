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

"""Materialize one portable USDZ. No capture, authoring program or task enters the package."""

from __future__ import annotations

from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory
from typing import TypedDict

from dimos.real2sim.scenes.usd_scene import compile_scene, scene_revision, scene_usd
from dimos.utils.usd_utils.assets import publish_usd_assets
from dimos.utils.usd_utils.lfs import pull_lfs_files, pull_usd_layers
from dimos.utils.usd_utils.pxr import load_pxr


class SceneDelivery(TypedDict):
    """Identity, relative assets and effective values read back from the imported scene."""

    scene_revision: str
    entry: str
    assets: list[str]
    mass_kg: dict[str, float]
    sliding_friction: dict[str, float]


def pack_scene(usd: Path, output: Path, *, physics: Path | None = None) -> SceneDelivery:
    """Compose an optional, stronger USD layer with measured properties and test the result.

    The USDZ opens directly in OpenUSD and Sim2. The root layer is
    scene.usda and every referenced file is local.
    """
    if output.suffix != ".usdz" or output.exists():
        raise ValueError("Choose a new .usdz destination")
    pxr = load_pxr()
    usd = usd.resolve(strict=True)
    pull_lfs_files([usd, physics] if physics else [usd])
    root = pxr.Sdf.Layer.FindOrOpen(str(usd))
    pull_usd_layers(pxr, root)
    if physics:
        overrides = pxr.Sdf.Layer.FindOrOpen(str(physics.resolve(strict=True)))
        pull_usd_layers(pxr, overrides)
        stage = pxr.Usd.Stage.Open(root, overrides)
    else:
        stage = pxr.Usd.Stage.Open(root)
    if errors := stage.GetCompositionErrors():
        raise ValueError(f"Unresolved scene dependencies: {errors}")
    if (
        not stage.GetDefaultPrim()
        or pxr.UsdGeom.GetStageMetersPerUnit(stage) != 1
        or pxr.UsdGeom.GetStageUpAxis(stage) != "Z"
    ):
        raise ValueError("A Real2Sim USD scene requires a default prim, metres and Z up")
    # Flatten composition, retaining named prims, transforms, geometry and
    # bindings. Suppress OpenUSD's source-path comment in the public file.
    text, sources = publish_usd_assets(stage.Flatten(False).ExportToString(), usd.parent)
    with TemporaryDirectory(dir=output.parent) as temp:
        folder = Path(temp)
        layer = folder / "scene.usda"
        layer.write_text(text)
        for name, source in sources.items():
            # Flatten makes even relative asset paths absolute. Resolve symlinks before copying.
            asset = (usd.parent / source).resolve(strict=True)
            if not asset.is_relative_to(usd.parent):
                raise ValueError(f"Asset outside the scene directory: {source}")
            file = folder / name
            file.parent.mkdir(parents=True, exist_ok=True)
            copyfile(asset, file)
        scene = scene_usd(layer)
        revision = scene_revision(scene.with_hashes())
        model = compile_scene(scene)
        archive = folder / "scene.usdz"
        with pxr.Sdf.ZipFileWriter.CreateNew(str(archive)) as package:
            for name in ["scene.usda", *sorted(sources)]:
                package.AddFile(str(folder / name), name)
        # Publish only a complete file, without replacing a concurrent writer's result.
        output.hardlink_to(archive)
    return {
        "scene_revision": revision,
        "entry": "scene.usda",
        "assets": sorted(sources),
        "mass_kg": {model.body(i).name: float(model.body_mass[i]) for i in range(1, model.nbody)},
        "sliding_friction": {
            model.geom(i).name: float(model.geom_friction[i, 0])
            for i in range(model.ngeom)
            if model.geom_contype[i] or model.geom_conaffinity[i]
        },
    }
