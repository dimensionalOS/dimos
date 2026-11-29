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

"""What a HardwareModule provides: its USD as ``hardware.usda`` and every file it reaches, named by path under one folder."""

from collections.abc import Mapping
import os
from pathlib import Path

from dimos.msgs.files.File import File
from dimos.robot.assets.usd_utils.assets import asset_hash, is_asset_hash, rename_assets
from dimos.robot.assets.usd_utils.lfs import pull_lfs_files, pull_usd_assets
from dimos.robot.assets.usd_utils.pxr import Layer, Pxr, layer_from, load_pxr
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

HARDWARE_USD = "hardware.usda"


def hardware_file_topics(namespace: str) -> tuple[str, str]:
    """The request and response topics of the HardwareModule in ``namespace``, as a blueprint names them."""
    prefix = f"/{namespace}/" if namespace else "/"
    return f"{prefix}hardware_file_request", f"{prefix}hardware_file_response"


def declared_hashes(usd: str) -> dict[str, str | None]:
    """Each file a layer names, with the sha256 the assetInfo of the prim naming it declares, if it declares one."""
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "a provided layer", None)
    named: dict[str, str | None] = {}

    def record(asset: str, where: str, required: bool) -> None:
        if not required:
            return
        spec = layer.GetPrimAtPath(where) if where != "/" else None
        info = (spec.assetInfo or {}) if spec else {}
        identifier = info.get("identifier")
        version = info.get("version")
        if identifier is not None and str(identifier.path) == asset and is_asset_hash(version):
            named[asset] = str(version)
        else:
            named.setdefault(asset, None)

    rename_assets(pxr, layer, record)
    return named


class HardwareFiles:
    def __init__(self, usd: str) -> None:
        """``usd`` names its files by absolute path; the layers it reaches name theirs relative to themselves."""
        pxr = load_pxr()
        # Before any layer is opened: a clone without LFS smudging has pointers, not meshes.
        pull_usd_assets([usd])
        root = layer_from(pxr, usd, "a hardware USD", None)
        layers, _, unresolved = pxr.UsdUtils.ComputeAllDependencies(
            pxr.Sdf.AssetPath(root.identifier)
        )
        if unresolved:
            raise ValueError(f"this hardware's USD names files that are not there: {unresolved}")
        # Every file named by every layer, assetInfo identifiers (the .obj a renderer draws) included.
        paths = {
            os.path.normpath(layer.ComputeAbsolutePath(name))
            for layer in layers
            for name in _named(pxr, layer)
        }
        for layer in layers[1:]:
            if any(os.path.isabs(name) for name in _named(pxr, layer)):
                raise ValueError(
                    f"{layer.realPath} names a file by absolute path, so it cannot be provided as is"
                )
        pull_lfs_files(Path(path) for path in paths)
        # A layer is read whole when it is opened anyway, so it is hashed here; every other file declares its sha256.
        declared = {
            os.path.normpath(layer.ComputeAbsolutePath(name)): sha256
            for layer in layers
            for name, sha256 in declared_hashes(str(layer.ExportToString())).items()
            if sha256 is not None
        }
        # Named by path under the folder they share, so the layers that name each other relatively need no rewriting.
        folder = os.path.commonpath([os.path.dirname(path) for path in paths]) if paths else ""
        # One folder up while a file there is itself called hardware.usda, the root's own name.
        while os.path.join(folder, HARDWARE_USD) in paths:
            folder = os.path.dirname(folder)
        self._files: Mapping[str, Path] = {
            os.path.relpath(path, folder): Path(path) for path in paths
        }
        pxr.UsdUtils.ModifyAssetPaths(
            root, lambda name: os.path.relpath(name, folder) if os.path.isabs(name) else name
        )
        self._usd = str(root.ExportToString()).encode()
        layer_paths = {os.path.normpath(layer.realPath) for layer in layers[1:]}
        self._hashes = {
            uri: asset_hash(path.read_bytes())
            if str(path) in layer_paths
            else declared.get(str(path))
            for uri, path in self._files.items()
        }
        unhashed = sorted(uri for uri, sha256 in self._hashes.items() if sha256 is None)
        if unhashed:
            listed = "\n".join(f"  {uri}  ({self._files[uri]})" for uri in unhashed)
            raise ValueError(
                f"{len(unhashed)} file(s) this hardware provides have no sha256 declared, "
                f'so a renderer cannot tell whether its copy is current. Set assetInfo["version"] '
                f'to "sha256:<64 hex digits>" (and assetInfo["identifier"] to the file) on the '
                f"prim naming each one, one file per prim:\n{listed}"
            )
        self._hashes[HARDWARE_USD] = asset_hash(self._usd)

    @property
    def usd(self) -> str:
        """``hardware.usda`` as provided."""
        return self._usd.decode()

    def announcement(self) -> File:
        """The header of ``hardware.usda``, published when the module starts."""
        return File(HARDWARE_USD, sha256=self._hashes[HARDWARE_USD])

    def reply(self, request: File) -> File:
        """The whole file, or only its header when the request already has its sha256; a header with no sha256 for a uri this does not provide."""
        uri = request.uri
        sha256 = self._hashes.get(uri)
        if sha256 is None:
            return File(uri)
        if request.sha256 == sha256:
            return File(uri, sha256=sha256)
        try:
            data = self._usd if uri == HARDWARE_USD else self._files[uri].read_bytes()
        except OSError as error:
            logger.warning(
                f"hardware_file_request for {uri!r}: {self._files[uri]} cannot be read: {error}"
            )
            return File(uri)
        return File(uri, data, sha256)


def _named(pxr: Pxr, layer: Layer) -> list[str]:
    """Every asset path ``layer`` holds, as written."""
    named: list[str] = []

    def record(name: str) -> str:
        named.append(name)
        return name

    pxr.UsdUtils.ModifyAssetPaths(layer, record)
    return [name for name in named if name]
