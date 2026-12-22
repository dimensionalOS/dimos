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

"""What a HardwareModule provides: its USD as ``root.usda`` and every file it reaches as ``files/<path under the folder they share>``."""

from collections.abc import Mapping
import os
from pathlib import Path
import posixpath

from dimos.msgs.files.File import File
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import URL_PATTERN, asset_hash
from dimos.utils.usd_utils.lfs import pull_lfs_files, pull_usd_layers
from dimos.utils.usd_utils.pxr import Layer, Pxr, layer_from, load_pxr

logger = setup_logger()

HARDWARE_USD = "root.usda"
# The folder every other provided file is named under, so none can be named root.usda.
FILES = "files"
# root.usda's customLayerData key: each provided file's uri -> "sha256:<hex>" of its bytes.
FILE_VERSIONS = "dimos:fileVersions"


class HardwareFiles:
    def __init__(self, usd: str) -> None:
        """``usd`` names its files by absolute path; the layers it reaches name theirs relative to themselves."""
        pxr = load_pxr()
        root = layer_from(pxr, usd, "a hardware USD", None)
        # Before any nested layer is opened: a clone without LFS smudging has pointers, not meshes or layers.
        pull_usd_layers(pxr, root)
        layers, _, unresolved = pxr.UsdUtils.ComputeAllDependencies(
            pxr.Sdf.AssetPath(root.identifier)
        )
        # A URL (omniverse://...) is not a file here, so it is neither served nor a failure.
        unresolved = [name for name in unresolved if not URL_PATTERN.match(name)]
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
        # An empty reply means a file cannot be provided, so no provided file may be empty.
        empty = sorted(path for path in paths if os.path.getsize(path) == 0)
        if empty:
            raise ValueError(
                f"this hardware's USD names empty files, which cannot be provided: {empty}"
            )
        # Named by path under files/, kept as laid out in the folder they share, so the layers that name each other relatively need no rewriting.
        folder = os.path.commonpath([os.path.dirname(path) for path in paths]) if paths else ""
        self._files: Mapping[str, Path] = {_served(path, folder): Path(path) for path in paths}
        pxr.UsdUtils.ModifyAssetPaths(
            root, lambda name: _served(name, folder) if os.path.isabs(name) else name
        )
        # Every provided file's sha256, so a fetcher keeps what it already has and asks only for what changed (a scene of 856 files, 646 MB, was sent whole on every start).
        data = dict(root.customLayerData)
        data[FILE_VERSIONS] = {
            name: asset_hash(path.read_bytes()) for name, path in self._files.items()
        }
        root.customLayerData = data
        self._usd = str(root.ExportToString()).encode()

    def announcement(self) -> File:
        """``root.usda`` whole, published once the module can answer requests."""
        return File(HARDWARE_USD, self._usd)

    def reply(self, uri: str) -> File:
        """The whole file, or one with empty data for a uri this does not provide."""
        if uri == HARDWARE_USD:
            return File(uri, self._usd)
        path = self._files.get(uri) if uri.startswith(FILES + "/") else None
        if path is None:
            return File(uri, b"")
        try:
            return File(uri, path.read_bytes())
        except OSError as error:
            logger.warning(f"hardware_file_request for {uri!r}: {path} cannot be read: {error}")
            return File(uri, b"")


def _served(path: str, folder: str) -> str:
    """The uri the file at ``path`` is provided as."""
    return posixpath.join(FILES, Path(os.path.relpath(path, folder)).as_posix())


def _named(pxr: Pxr, layer: Layer) -> list[str]:
    """Every asset path ``layer`` holds, as written."""
    named: list[str] = []

    def record(name: str) -> str:
        named.append(name)
        return name

    pxr.UsdUtils.ModifyAssetPaths(layer, record)
    return [name for name in named if name and not URL_PATTERN.match(name)]
