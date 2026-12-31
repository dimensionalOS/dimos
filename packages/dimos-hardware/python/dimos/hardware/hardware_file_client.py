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
from contextlib import ExitStack
import json
import os
from pathlib import Path
import posixpath
import tempfile
import threading
from typing import Any
import uuid

from dimos.constants import CACHE_DIR
from dimos.core.transport import ZenohTransport
from dimos.core.transport_factory import make_transport
from dimos.hardware.hardware_files import HARDWARE_USD
from dimos.msgs.files.File import File
from dimos.msgs.std_msgs.String import String
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import (
    asset_hash,
    is_asset_hash,
    names_files,
    rename_assets,
)
from dimos.utils.usd_utils.pxr import Layer, Pxr, load_pxr

logger = setup_logger()

HARDWARE_FILES_CACHE = CACHE_DIR / "hardware_files"


def hardware_file_topics(namespace: str) -> tuple[str, str]:
    """The request and response topics of the HardwareModule in ``namespace``, as a blueprint names them."""
    prefix = f"/{namespace}/" if namespace else "/"
    return f"{prefix}hardware_file_request", f"{prefix}hardware_file_response"


def declared_hashes(pxr: Pxr, layer: Layer, resolve: Callable[[str], str]) -> dict[str, str | None]:
    """Each file ``layer`` names -> its sha256 from the version of the prim naming it (see files_version), or None; ``resolve`` gives the path a name is ordered by."""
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
            _record_version(named, asset, hashes.get(path))
    return named


def _record_version(versions: dict[str, str | None], uri: str, digest: str | None) -> None:
    """A second reference can supply the hash before or after a shared file arrives."""
    previous = versions.get(uri)
    if previous is not None and digest is not None and previous != digest:
        raise ValueError(f"{uri!r} has conflicting hashes {previous} and {digest}")
    versions[uri] = digest or previous


def version_hashes(version: object, paths: Iterable[str]) -> dict[str, str] | None:
    """Each of ``paths`` (resolved, as files_version orders them) -> its sha256 from a prim's version, or None when the version does not list exactly them."""
    algorithm, _, digests = str(version).partition(":")
    ordered = sorted(set(paths))
    hashes = [f"{algorithm}:{hex}" for hex in digests.split(":")]
    if not ordered or len(hashes) != len(ordered) or not all(map(is_asset_hash, hashes)):
        return None
    return dict(zip(ordered, hashes, strict=True))


def fetch_hardware_files(
    namespace: str, cache: Path = HARDWARE_FILES_CACHE, *, latched_root: bool = False
) -> Path:
    """Fetch the module's root and its dependencies. Sim2 providers latch the root on Zenoh.

    Plain file servers and LCM use the explicit request for the root.
    """
    request_topic, response_topic = hardware_file_topics(namespace)
    requests = make_transport(request_topic, String)
    responses = make_transport(response_topic, File)
    with ExitStack() as cleanup:
        for transport in (requests, responses):
            cleanup.callback(transport.stop)
            transport.start()
        # Absolute, since each link in the tree points at its kept file by this path.
        cache = cache.resolve()
        cache.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=cache) as temp:
            return _fetch_tree(
                namespace,
                cache,
                Path(temp) / "tree",
                requests,
                responses,
                latched_root=latched_root,
            )


def _fetch_tree(
    namespace: str,
    cache: Path,
    staging: Path,
    requests: Any,
    responses: Any,
    *,
    latched_root: bool = False,
) -> Path:
    fetching = _Fetching(namespace, cache, staging, requests.publish)
    retained = latched_root and isinstance(responses, ZenohTransport)
    subscribe = responses.subscribe_latched if retained else responses.subscribe
    unsubscribe = subscribe(fetching.on_reply)
    try:
        if not retained:
            requests.publish(String(HARDWARE_USD))
        if not fetching.done.wait(timeout=30):
            raise TimeoutError(
                f"Hardware files for {namespace!r} timed out. Check the serving module's USD verification and file streams."
            )
    finally:
        unsubscribe()
    if fetching.failure is not None:
        raise fetching.failure
    # A complete tree includes the actual hashes of unversioned replies.
    # This keeps its identity independent of the order shared files were discovered.
    manifest = json.dumps(fetching.hashes, sort_keys=True).encode()
    tree = cache / "trees" / _hex(asset_hash(manifest))
    tree.parent.mkdir(exist_ok=True)
    try:
        staging.rename(tree)
    except OSError:
        # Another fetch can have installed exactly this tree first.
        if not (tree / HARDWARE_USD).is_file():
            raise
    return tree / HARDWARE_USD


class _Fetching:
    """Resolve each URI once, starting from the announced or requested root."""

    def __init__(
        self, namespace: str, cache: Path, staging: Path, publish: Callable[[String], None]
    ) -> None:
        self.namespace = namespace
        self.cache = cache
        self.tree = staging
        self.done = threading.Event()
        self.failure: Exception | None = None
        self._publish = publish
        self._lock = threading.Lock()
        self._pending = {HARDWARE_USD}
        # A URI enters once. A missing version becomes the digest of its reply.
        self.hashes: dict[str, str | None] = {HARDWARE_USD: None}

    def on_reply(self, reply: File) -> None:
        with self._lock:
            if self.done.is_set():
                return
            try:
                fresh = self._take(reply)
            except Exception as error:
                self.failure = error
                self.done.set()
                return
            if not self._pending:
                self.done.set()
        for uri in fresh:
            self._publish(String(uri))

    def _take(self, reply: File) -> list[str]:
        uri, data = reply.uri, reply.data
        if uri not in self._pending:
            # Other readers share the response stream.
            if uri == HARDWARE_USD and self.hashes[uri] != asset_hash(data):
                raise RuntimeError("hardware description changed during fetch")
            return []
        self._pending.remove(uri)
        declared = self.hashes[uri]
        if declared is None:
            if not data:
                raise RuntimeError(
                    f"the HardwareModule in {self.namespace!r} cannot provide {uri!r}"
                )
            stored = _write(self.tree / uri, data)
            self.hashes[uri] = asset_hash(data)
        else:
            if asset_hash(data) != declared:
                raise ValueError(
                    f"{uri!r} from the HardwareModule in {self.namespace!r} does not hash to the {declared} its USD declares"
                )
            stored = _write(self.cache / _hex(declared) / posixpath.basename(uri), data)
            _link(self.tree, uri, stored)

        wanted = []
        layers = [(uri, stored)]
        while layers:
            parent, path = layers.pop()
            for child, digest in _named_by(parent, path).items():
                seen = child in self.hashes
                _record_version(self.hashes, child, digest)
                if seen:
                    continue
                if digest is not None:
                    kept = self.cache / _hex(digest) / posixpath.basename(child)
                    if kept.is_file():
                        _link(self.tree, child, kept)
                        layers.append((child, kept))
                        continue
                self._pending.add(child)
                wanted.append(child)
        return wanted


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
    """``uri`` under the module's tree, pointing at the kept file."""
    linked = tree / uri
    if linked.is_symlink() and linked.resolve() == stored.resolve():
        return linked
    linked.parent.mkdir(parents=True, exist_ok=True)
    partial = linked.with_name(f".{linked.name}.{uuid.uuid4().hex}")
    partial.symlink_to(stored)
    os.replace(partial, linked)
    return linked


def _named_by(uri: str, stored: Path) -> dict[str, str | None]:
    pxr = load_pxr()
    if pxr.Sdf.FileFormat.FindByExtension(Path(uri).suffix[1:]) is None or not names_files(
        pxr, str(stored)
    ):
        return {}
    directory = posixpath.dirname(uri)
    named: dict[str, str | None] = {}
    # Read as it is stored (a binary crate stays one): as text, a scene's 188 MB crate takes minutes to export and parse again.
    layer = pxr.Sdf.Layer.OpenAsAnonymous(str(stored))

    def reached_by(name: str) -> str:
        return posixpath.normpath(posixpath.join(directory, name))

    for name, sha256 in declared_hashes(pxr, layer, reached_by).items():
        reached = reached_by(name)
        # Only a uri inside the module: not absolute, and never stepping up with ``..``.
        if not reached or reached.startswith("/") or ".." in reached.split("/"):
            logger.warning(f"{uri!r} names {name!r}, which is not relative to the module")
            continue
        _record_version(named, reached, sha256)
    return named
