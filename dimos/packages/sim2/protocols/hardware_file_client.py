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

"""Fetches a HardwareModule's files: each one its USD declares a sha256 for is kept at ``<sha256 hex>/<name>`` and asked for only when not kept, linked in as the module lays them out."""

from collections.abc import Callable, Iterable
import os
from pathlib import Path
import posixpath
import shutil
import threading
import uuid

from dimos.constants import CACHE_DIR
from dimos.core.transport_factory import make_transport
from dimos.hardware.hardware_files import FILE_VERSIONS, HARDWARE_USD
from dimos.msgs.files.File import File
from dimos.msgs.std_msgs.String import String
from dimos.protocol.rpc.spec import DEFAULT_RPC_TIMEOUT
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import URL_PATTERN, asset_hash, is_asset_hash, rename_assets
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

logger = setup_logger()

HARDWARE_FILES_CACHE = CACHE_DIR / "hardware_files"
# How long a fetch waits on a HardwareModule that sends nothing: as long as any module's RPC answer.
HARDWARE_FILES_TIMEOUT = DEFAULT_RPC_TIMEOUT


def hardware_file_topics(namespace: str) -> tuple[str, str]:
    """The request and response topics of the HardwareModule in ``namespace``, as a blueprint names them."""
    prefix = f"/{namespace}/" if namespace else "/"
    return f"{prefix}hardware_file_request", f"{prefix}hardware_file_response"


def declared_hashes(usd: str, resolve: Callable[[str], str]) -> dict[str, str | None]:
    """Each file a layer names -> its sha256 from the version of the prim naming it (see files_version), or None; ``resolve`` gives the path a name is ordered by."""
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "a provided layer", None)
    by_prim: dict[str, set[str]] = {}

    def record(asset: str, where: str, required: bool) -> None:
        if required:
            by_prim.setdefault(where, set()).add(asset)

    # Every variant's files are recorded on their prim, as its version lists them.
    rename_assets(pxr, layer, record)
    named: dict[str, str | None] = {}
    for where, assets in by_prim.items():
        spec = layer.GetPrimAtPath(where) if where != "/" else None
        version = (spec.assetInfo or {}).get("version") if spec else None
        by_path = {resolve(asset): asset for asset in assets}
        hashes = version_hashes(version, by_path) or {}
        for path, asset in by_path.items():
            if hashes.get(path) is not None:
                named[asset] = hashes[path]
            else:
                named.setdefault(asset, None)
    return named


def version_hashes(version: object, paths: Iterable[str]) -> dict[str, str] | None:
    """Each of ``paths`` (resolved, as files_version orders them) -> its sha256 from a prim's version, or None when the version does not list exactly them."""
    algorithm, _, digests = str(version).partition(":")
    ordered = sorted(set(paths))
    hashes = [f"{algorithm}:{hex}" for hex in digests.split(":")]
    if not ordered or len(hashes) != len(ordered) or not all(map(is_asset_hash, hashes)):
        return None
    return dict(zip(ordered, hashes, strict=True))


def fetch_hardware_files(
    namespace: str, cache: Path = HARDWARE_FILES_CACHE, timeout: float = HARDWARE_FILES_TIMEOUT
) -> Path:
    """The local ``root.usda`` of the HardwareModule in ``namespace`` with its files beside it, or an error naming what is missing after ``timeout`` s with no reply."""
    request_topic, response_topic = hardware_file_topics(namespace)
    requests = make_transport(request_topic, String)
    responses = make_transport(response_topic, File)
    requests.start()
    responses.start()
    try:
        # Absolute, since each link in the tree points at its kept file by this path.
        fetching = _Fetching(namespace, cache.resolve(), requests.publish)
        unsubscribe = responses.subscribe(fetching.on_reply)
        try:
            fetching.advance()
            while not fetching.done.wait(timeout):
                if not fetching.replied.is_set():
                    fetching.give_up(timeout)
                    break
                fetching.replied.clear()
        finally:
            unsubscribe()
    finally:
        requests.stop()
        responses.stop()
    if fetching.failure is not None:
        raise fetching.failure
    return fetching.tree / HARDWARE_USD


class _Fetching:
    """Fire-and-forget requests for whatever the tree still lacks, re-walked on every reply until nothing is outstanding."""

    def __init__(self, namespace: str, cache: Path, publish: Callable[[String], None]) -> None:
        self.namespace = namespace
        self.cache = cache
        self.done = threading.Event()
        # set by every reply, so a fetch fails only after a whole timeout without one
        self.replied = threading.Event()
        self.failure: Exception | None = None
        # root.usda as this fetch received it, and the folder its files are laid out in.
        self.usd: Path | None = None
        self.tree = cache
        self._publish = publish
        self._lock = threading.Lock()
        self._asked: set[str] = set()
        self._declared: dict[str, str | None] = {}
        self._versions: dict[str, str] = {}
        # Files with no declared sha256, written into the tree by this fetch.
        self._received: set[Path] = set()
        self._named: dict[tuple[str, Path], dict[str, str | None]] = {}
        # What is kept and linked already: a walk runs on every reply, so it checks the disk once per file, not once per reply.
        self._on_disk: set[Path] = set()
        self._linked: set[tuple[Path, str, Path]] = set()

    def on_reply(self, reply: File) -> None:
        self.replied.set()
        with self._lock:
            if self.done.is_set():
                return
            try:
                self._take(reply)
            except Exception as error:
                self._fail(error)
                return
        self.advance()

    def _take(self, reply: File) -> None:
        uri, data = reply.uri, reply.data
        if uri != HARDWARE_USD and uri not in self._declared:
            # Not asked for by this fetch: another asker's.
            return
        declared = self._declared.get(uri)
        # Empty is what the module cannot provide; a file with a declared sha256 fails its hash instead.
        if not data and declared is None:
            raise RuntimeError(f"the HardwareModule in {self.namespace!r} cannot provide {uri!r}")
        if uri == HARDWARE_USD:
            # Announced whole when the module can answer, so what was asked before then is asked again.
            self.usd = _write(self.cache / _hex(asset_hash(data)) / HARDWARE_USD, data)
            self.tree = self.usd.parent
            self._asked.clear()
            # Every provided file's sha256 as the module announces it: a file kept under its hash is never asked for again.
            pxr = load_pxr()
            self._versions = dict(
                pxr.Sdf.Layer.OpenAsAnonymous(str(self.usd)).customLayerData.get(FILE_VERSIONS, {})
            )
        elif declared is None:
            self._received.add(_write(self.tree / uri, data))
        elif asset_hash(data) != declared:
            raise ValueError(
                f"{uri!r} from the HardwareModule in {self.namespace!r} does not hash to the {declared} its USD declares"
            )
        else:
            _write(self.cache / _hex(declared) / posixpath.basename(uri), data)

    def advance(self) -> None:
        """Link in what is kept, ask for what is not, and finish once nothing is outstanding."""
        with self._lock:
            if self.done.is_set():
                return
            try:
                wanted = self._walk()
            except Exception as error:
                self._fail(error)
                return
            if not wanted:
                self.done.set()
            fresh = [uri for uri in wanted if uri not in self._asked]
            self._asked |= set(fresh)
        for uri in fresh:
            self._publish(String(uri))

    def give_up(self, timeout: float) -> None:
        """Fail with what is still missing after ``timeout`` s without a reply."""
        with self._lock:
            if self.done.is_set():
                return
            if self.usd is None:
                why = (
                    f"the HardwareModule in {self.namespace!r} never answered in {round(timeout)} s (is it running? its "
                    f"USD may have failed its skeleton check: see its log)"
                )
            else:
                missing = sorted(uri for uri in self._walk() if uri != HARDWARE_USD)
                why = (
                    f"the HardwareModule in {self.namespace!r} stopped answering with {len(missing)} files missing after {round(timeout)} s: "
                    f"{missing[:10]}"
                )
            self._fail(TimeoutError(why))

    def _fail(self, error: Exception) -> None:
        self.failure = error
        self.done.set()

    def _walk(self) -> list[str]:
        """The uris the tree still needs, from ``root.usda`` down through every layer it reaches."""
        if self.usd is None:
            return [HARDWARE_USD]
        wanted: list[str] = []
        visited = {HARDWARE_USD}
        layers = [(HARDWARE_USD, self.usd)]
        while layers:
            uri, stored = layers.pop()
            for reached, declared in self._names(uri, stored).items():
                if reached in visited:
                    continue
                visited.add(reached)
                declared = declared or self._versions.get(reached)
                self._declared[reached] = declared
                kept = self._kept(reached, declared)
                if kept is None:
                    wanted.append(reached)
                    continue
                if declared is not None and (self.tree, reached, kept) not in self._linked:
                    _link(self.tree, reached, kept)
                    self._linked.add((self.tree, reached, kept))
                layers.append((reached, kept))
        return wanted

    def _kept(self, uri: str, declared: str | None) -> Path | None:
        if declared is None:
            received = self.tree / uri
            return received if received in self._received else None
        stored = self.cache / _hex(declared) / posixpath.basename(uri)
        if stored not in self._on_disk and stored.is_file():
            self._on_disk.add(stored)
        return stored if stored in self._on_disk else None

    def _names(self, uri: str, stored: Path) -> dict[str, str | None]:
        """Each file the layer at ``uri`` names, relative to the module, with the sha256 it declares; parsed once per kept file and directory."""
        # By directory too: one kept file provided in two directories names files relative to each.
        key = (posixpath.dirname(uri), stored)
        if key not in self._named:
            self._named[key] = _named_by(uri, stored, bool(self._versions))
        return self._named[key]


def _hex(sha256: str) -> str:
    return sha256.partition(":")[2]


def _write(path: Path, data: bytes) -> Path:
    """``data`` at ``path``, replacing whatever was there in one step."""
    path.parent.mkdir(parents=True, exist_ok=True)
    partial = path.with_name(f".{path.name}.{uuid.uuid4().hex}")
    partial.write_bytes(data)
    os.replace(partial, path)
    return path


def _link(tree: Path, uri: str, stored: Path) -> Path:
    """``uri`` under the module's tree, the kept file hard-linked there: a symlink would send a reader that resolves it (the Rust USD reader does) to the store, where the files the layer names beside it are not."""
    linked = tree / uri
    if not linked.is_symlink() and linked.exists() and linked.samefile(stored):
        return linked
    linked.parent.mkdir(parents=True, exist_ok=True)
    partial = linked.with_name(f".{linked.name}.{uuid.uuid4().hex}")
    try:
        os.link(stored, partial)
    except OSError:
        # Another filesystem: a copy, the store's file left as it is.
        shutil.copyfile(stored, partial)
    os.replace(partial, linked)
    return linked


def _named_by(uri: str, stored: Path, versioned: bool = False) -> dict[str, str | None]:
    pxr = load_pxr()
    if pxr.Sdf.FileFormat.FindByExtension(Path(uri).suffix[1:]) is None:
        return {}
    directory = posixpath.dirname(uri)
    named: dict[str, str | None] = {}

    def reached_by(name: str) -> str:
        return posixpath.normpath(posixpath.join(directory, name))

    if versioned:
        # The module announced every file's version, so only the names are read, through USD's own asset path walk (each prim's version read in Python took ~20 s over the dimpi5 scene's layers).
        names: list[str] = []
        pxr.UsdUtils.ModifyAssetPaths(
            pxr.Sdf.Layer.OpenAsAnonymous(str(stored)), lambda name: names.append(name) or name
        )
        hashes: dict[str, str | None] = {
            name: None for name in names if name and not URL_PATTERN.match(name)
        }
    else:
        # Through pxr, since a layer may be a binary crate (.usd, .usdc) rather than text.
        hashes = declared_hashes(
            str(pxr.Sdf.Layer.OpenAsAnonymous(str(stored)).ExportToString()), reached_by
        )
    for name, sha256 in hashes.items():
        reached = reached_by(name)
        # Only a uri inside the module: not absolute, and never stepping up with ``..``.
        if not reached or reached.startswith("/") or ".." in reached.split("/"):
            logger.warning(f"{uri!r} names {name!r}, which is not relative to the module")
            continue
        named[reached] = sha256
    return named
