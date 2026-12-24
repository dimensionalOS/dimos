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

"""A simulated world's files as a viewer asks for them on render_file_request: `*.usd` is the world, the rest its assets."""

import asyncio
from collections.abc import Callable
import hashlib
import os
from pathlib import Path
import posixpath

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.msgs.files.File import File
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import publish_usd_assets

logger = setup_logger()

# A request for either is a request for the world's layer, answered under the name it asked by.
USD_SUFFIXES = (".usd", ".usda")
# The served root layer's customLayerData key: every other name served -> "sha256:<hex>" of its bytes (as an ArResolver's version).
VERSIONS_KEY = "dimos:fileVersions"


def published_world(usd: str) -> tuple[str, dict[str, str]]:
    """publish_usd_assets, plus every file the layers it publishes reach, each named relative to the name of the layer naming it."""
    usd, published = publish_usd_assets(usd)
    for name, real in list(published.items()):
        _publish_reached(
            name, Path(real), Path(real).resolve().parent, published, set(), frozenset()
        )
    return usd, published


def _publish_reached(
    name: str,
    real: Path,
    scene_dir: Path,
    published: dict[str, str],
    walked: set[tuple[Path, str]],
    naming: frozenset[Path],
) -> None:
    """Add what the layer at `real` (asked for as `name`) names, at any depth, staying inside `scene_dir` or the repo."""
    from pxr import Ar, Sdf, Tf, UsdUtils

    # Walked once per name it is asked by (its relative files follow that name); `naming` stops a layer reaching itself.
    walk = (real.resolve(), name)
    if (
        walk in walked
        or walk[0] in naming
        or Sdf.FileFormat.FindByExtension(real.suffix[1:]) is None
    ):
        return
    walked.add(walk)
    try:
        layer = Sdf.Layer.FindOrOpen(str(real))
        sublayers, references, payloads = UsdUtils.ExtractExternalReferences(str(real))
    except Tf.ErrorException as error:
        logger.warning(f"{real} does not open as a layer, so nothing it names is served: {error}")
        return
    if layer is None:
        return
    for authored in [*sublayers, *references, *payloads]:
        resolved = str(Ar.GetResolver().Resolve(layer.ComputeAbsolutePath(authored)))
        if not resolved or not Path(resolved).is_file():
            logger.debug(f"{real} names {authored!r}, which is not a file here")
            continue
        found = Path(resolved).resolve()
        if not any(
            found.is_relative_to(root) for root in (scene_dir, DIMOS_PROJECT_ROOT.resolve())
        ):
            logger.warning(
                f"{real} names {authored!r}, outside {scene_dir} and the repo: not served"
            )
            continue
        asked_as = posixpath.normpath(posixpath.join(posixpath.dirname(name), authored))
        if published.setdefault(asked_as, str(found)) != str(found):
            logger.warning(
                f"{real} names {authored!r} as {asked_as!r}, already another file's name: not served"
            )
            continue
        _publish_reached(asked_as, found, scene_dir, published, walked, naming | {walk[0]})


def with_versions(usd: str, versions: dict[str, str]) -> str:
    """The layer with `versions` in its customLayerData under VERSIONS_KEY, its other metadata kept."""
    from pxr import Sdf

    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.ImportFromString(usd)
    data = dict(layer.customLayerData)
    data[VERSIONS_KEY] = dict(versions)
    layer.customLayerData = data
    return str(layer.ExportToString())


class WorldFiles:
    def __init__(self, usd: str) -> None:
        """`usd` is the composed world (assets as absolute paths)."""
        self.usd = usd
        self._published: asyncio.Future[tuple[str, dict[str, str]]] | None = None
        self._answering: set[str] = set()
        # path -> (mtime_ns, size, version): a file is hashed again only once it changed on disk.
        self._versions: dict[str, tuple[int, int, str]] = {}
        # the root as last served, by the versions it carries
        self._root: tuple[dict[str, str], str] | None = None

    def version(self, path: str) -> str | None:
        """The file's "sha256:<hex>", hashed only when its mtime or size changed since it last was; None once it is gone."""
        try:
            stat = os.stat(path)
        except OSError:
            return None
        known = self._versions.get(path)
        if known is not None and known[:2] == (stat.st_mtime_ns, stat.st_size):
            return known[2]
        with open(path, "rb") as file:
            version = f"sha256:{hashlib.file_digest(file, 'sha256').hexdigest()}"
        self._versions[path] = (stat.st_mtime_ns, stat.st_size, version)
        return version

    def _root_layer(self, usd: str, published: dict[str, str]) -> str:
        """The root layer carrying every served file's current version, so a viewer refetches exactly what changed."""
        found = {name: self.version(real) for name, real in sorted(published.items())}
        versions = {name: version for name, version in found.items() if version is not None}
        if self._root is None or self._root[0] != versions:
            self._root = (versions, with_versions(usd, versions))
        return self._root[1]

    async def answer(self, name: str, publish: Callable[[File], None]) -> None:
        """Publish the reply to a request for `name`; a repeat asked while one is on its way is that same reply."""
        if name in self._answering:
            return
        self._answering.add(name)
        try:
            data = await self.file(name)
        finally:
            self._answering.discard(name)
        if data is None:
            logger.debug(f"render_file_request for {name!r}, which the world does not name")
            return
        publish(File(name, data))

    async def file(self, name: str) -> bytes | None:
        """What a request for `name` is answered with, or None for a name this world does not have."""
        if self._published is None:
            self._published = asyncio.ensure_future(asyncio.to_thread(published_world, self.usd))
        usd, published = await asyncio.shield(self._published)
        if name not in published:
            if not name.endswith(USD_SUFFIXES):
                return None
            return (await asyncio.to_thread(self._root_layer, usd, published)).encode()
        return await asyncio.to_thread(Path(published[name]).read_bytes)
