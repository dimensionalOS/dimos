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

"""Fetches a HardwareModule's files into a cache at ``<sha256 hex>/<name>``, linked in as the module lays them out."""

from collections.abc import Callable
import os
from pathlib import Path
import posixpath
import threading
import uuid

from dimos.constants import CACHE_DIR
from dimos.core.hardware_files import (
    HARDWARE_USD,
    declared_hashes,
    hardware_file_topics,
)
from dimos.core.transport_factory import make_transport
from dimos.msgs.files.File import File
from dimos.robot.assets.usd_utils.assets import asset_hash, is_asset_hash
from dimos.robot.assets.usd_utils.pxr import load_pxr
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

HARDWARE_FILES_CACHE = CACHE_DIR / "hardware_files"


def fetch_hardware_files(namespace: str, cache: Path = HARDWARE_FILES_CACHE) -> Path:
    """The local ``hardware.usda`` of the HardwareModule in ``namespace``, with every file it reaches beside it."""
    request_topic, response_topic = hardware_file_topics(namespace)
    requests = make_transport(request_topic, File)
    responses = make_transport(response_topic, File)
    requests.start()
    responses.start()
    try:
        # Absolute, since each link in the tree points at its kept file by this path.
        fetching = _Fetching(namespace, cache.resolve(), requests.publish)
        unsubscribe = responses.subscribe(fetching.on_reply)
        try:
            fetching.advance()
            fetching.done.wait()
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

    def __init__(self, namespace: str, cache: Path, publish: Callable[[File], None]) -> None:
        self.namespace = namespace
        self.cache = cache
        self.done = threading.Event()
        self.failure: Exception | None = None
        self._publish = publish
        self._lock = threading.Lock()
        # The latest sha256 each uri came with, and the uris the module said it cannot provide.
        self._latest: dict[str, str] = {}
        self._unprovided: set[str] = set()
        self._asked: set[str] = set()
        self._named: dict[tuple[str, Path], dict[str, str | None]] = {}
        # What is kept and linked already: a walk runs on every reply, so it checks the disk once per file, not once per reply.
        self._on_disk: set[Path] = set()
        self._linked: set[tuple[Path, str, Path]] = set()
        self.tree = cache

    def on_reply(self, reply: File) -> None:
        with self._lock:
            if self.done.is_set():
                return
            try:
                if reply.data is not None:
                    _store(self.cache, reply)
                if reply.sha256 is None:
                    if reply.uri != HARDWARE_USD and reply.uri not in self._unprovided:
                        logger.warning(
                            f"the HardwareModule in {self.namespace!r} cannot provide {reply.uri!r}, so it is skipped"
                        )
                    self._unprovided.add(reply.uri)
                else:
                    self._latest[reply.uri] = reply.sha256
                    self._unprovided.discard(reply.uri)
                if reply.uri == HARDWARE_USD and reply.data is None:
                    # The module announces hardware.usda when it starts, so what was asked before then is asked again.
                    self._asked.clear()
            except Exception as error:
                self._fail(error)
                return
        self.advance()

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
            fresh = [request for request in wanted if request.uri not in self._asked]
            self._asked |= {request.uri for request in fresh}
        for request in fresh:
            self._publish(request)

    def _fail(self, error: Exception) -> None:
        self.failure = error
        self.done.set()

    def _walk(self) -> list[File]:
        """The requests the tree still needs, from ``hardware.usda`` down through every layer it reaches."""
        if HARDWARE_USD in self._unprovided:
            raise RuntimeError(
                f"the HardwareModule in {self.namespace!r} cannot provide its USD here"
            )
        root = self._kept(HARDWARE_USD, None)
        if root is None:
            return [File(HARDWARE_USD)]
        self.tree = root.parent
        wanted: list[File] = []
        visited = {HARDWARE_USD}
        layers = [(HARDWARE_USD, root)]
        while layers:
            uri, stored = layers.pop()
            for reached, declared in self._names(uri, stored).items():
                if reached in visited or reached in self._unprovided:
                    continue
                visited.add(reached)
                kept = self._kept(reached, declared)
                if kept is None:
                    wanted.append(File(reached, sha256=_held(self.tree, reached)))
                    continue
                if (self.tree, reached, kept) not in self._linked:
                    _link(self.tree, reached, kept)
                    self._linked.add((self.tree, reached, kept))
                layers.append((reached, kept))
        return wanted

    def _kept(self, uri: str, declared: str | None) -> Path | None:
        # The module's own sha256 first: a layer it rewrote to provide no longer matches the one declared for it.
        sha256 = self._latest.get(uri) or declared
        if sha256 is None:
            return None
        stored = self.cache / _hex(sha256) / posixpath.basename(uri)
        if stored not in self._on_disk and stored.is_file():
            self._on_disk.add(stored)
        return stored if stored in self._on_disk else None

    def _names(self, uri: str, stored: Path) -> dict[str, str | None]:
        """Each file the layer at ``uri`` names, relative to the module, with the sha256 it declares; parsed once per kept file and directory."""
        # By directory too: one kept file provided in two directories names files relative to each.
        key = (posixpath.dirname(uri), stored)
        if key not in self._named:
            self._named[key] = _named_by(uri, stored)
        return self._named[key]


def _hex(sha256: str | None) -> str:
    if not is_asset_hash(sha256):
        raise ValueError(f"a hardware file came with {sha256!r}, not a sha256")
    return str(sha256).partition(":")[2]


def _store(cache: Path, reply: File) -> Path:
    """Where the reply's file is kept, written there if it was not yet."""
    stored = cache / _hex(reply.sha256) / posixpath.basename(reply.uri)
    if stored.is_file():
        return stored
    if reply.data is None:
        raise ValueError(f"{reply.uri!r} came as a header, but {stored} is not kept here")
    if asset_hash(reply.data) != reply.sha256:
        raise ValueError(f"{reply.uri!r} does not hash to the {reply.sha256} it came with")
    stored.parent.mkdir(parents=True, exist_ok=True)
    partial = stored.with_name(f".{stored.name}.{uuid.uuid4().hex}")
    partial.write_bytes(reply.data)
    os.replace(partial, stored)
    return stored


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


def _held(tree: Path, uri: str) -> str | None:
    """The sha256 of the file this tree last had at ``uri``, so an unchanged one comes back as a header."""
    linked = tree / uri
    if not linked.is_symlink():
        return None
    held = f"sha256:{linked.resolve().parent.name}"
    return held if is_asset_hash(held) and linked.resolve().is_file() else None


def _named_by(uri: str, stored: Path) -> dict[str, str | None]:
    pxr = load_pxr()
    if pxr.Sdf.FileFormat.FindByExtension(Path(uri).suffix[1:]) is None:
        return {}
    directory = posixpath.dirname(uri)
    named: dict[str, str | None] = {}
    # Through pxr, since a layer may be a binary crate (.usd, .usdc) rather than text.
    layer = str(pxr.Sdf.Layer.OpenAsAnonymous(str(stored)).ExportToString())

    def reached_by(name: str) -> str:
        return posixpath.normpath(posixpath.join(directory, name))

    for name, sha256 in declared_hashes(layer, reached_by).items():
        reached = reached_by(name)
        # Only a uri inside the module: not absolute, and never stepping up with ``..``.
        if not reached or reached.startswith("/") or ".." in reached.split("/"):
            logger.warning(f"{uri!r} names {name!r}, which is not relative to the module")
            continue
        named[reached] = sha256
    return named
