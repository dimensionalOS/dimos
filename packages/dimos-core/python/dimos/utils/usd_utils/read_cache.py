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

"""Results read from a USD (its frames, edges, joints), kept on disk under a key of its layer text and every layer it composes (path, size, mtime), so a process reading an unchanged scene again (each worker validating its module's config) skips the stage open."""

from __future__ import annotations

from collections.abc import Callable
import functools
import hashlib
import os
from pathlib import Path
import pickle
import threading
from typing import Any, TypeVar

from dimos.constants import CACHE_DIR
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

READ_CACHE = CACHE_DIR / "usd_reads"
T = TypeVar("T")

# (sha256 of the layer text, root) -> its key, worked out once per process.
_keys: dict[tuple[str, str], str | None] = {}
_keys_lock = threading.Lock()


def composed_layer_files(usd: str, root: Path | str | None) -> list[str] | None:
    """Every layer file the layer composes (sublayers, references and payloads, at any depth), or None when one is missing."""
    pxr = load_pxr()
    files: set[str] = set()
    queue = [layer_from(pxr, usd, "a read layer", root)]
    while queue:
        layer = queue.pop()
        for asset in layer.GetCompositionAssetDependencies():
            path = os.path.normpath(layer.ComputeAbsolutePath(asset))
            if path in files:
                continue
            if not os.path.isfile(path):
                return None
            files.add(path)
            child = pxr.Sdf.Layer.FindOrOpen(path)
            if child is not None:
                queue.append(child)
    return sorted(files)


def content_key(usd: str, root: Path | str | None) -> str | None:
    """sha256 of the layer text, its root and each composed layer's path, size and mtime; None when a composed layer is missing (nothing is cached then)."""
    text = hashlib.sha256(usd.encode()).hexdigest()
    memo = (text, str(root))
    with _keys_lock:
        if memo in _keys:
            return _keys[memo]
    files = composed_layer_files(usd, root)
    key = None
    if files is not None:
        digest = hashlib.sha256(f"{text}\0{root}".encode())
        for path in files:
            stat = os.stat(path)
            digest.update(f"\0{path}\0{stat.st_size}\0{stat.st_mtime_ns}".encode())
        key = digest.hexdigest()
    with _keys_lock:
        _keys[memo] = key
    return key


def content_cached(read: Callable[..., T]) -> Callable[..., T]:
    """``read(usd, ..., root=...)`` answered from disk when that USD's content key and its other arguments were read before."""

    @functools.wraps(read)
    def cached(usd: str, root: Path | str | None = None, *rest: Any, **named: Any) -> T:
        key = content_key(usd, root)
        if key is None:
            return read(usd, root, *rest, **named)
        settled = tuple(
            sorted(
                (k, tuple(v) if isinstance(v, (set, frozenset, list)) else v)
                for k, v in named.items()
            )
        )
        name = hashlib.sha256(
            pickle.dumps(
                (
                    read.__module__,
                    read.__qualname__,
                    key,
                    tuple(tuple(r) if isinstance(r, (set, frozenset, list)) else r for r in rest),
                    settled,
                )
            )
        ).hexdigest()
        path = READ_CACHE / f"{name}.pkl"
        try:
            return pickle.loads(path.read_bytes())
        except (OSError, pickle.UnpicklingError, EOFError):
            pass
        result = read(usd, root, *rest, **named)
        READ_CACHE.mkdir(parents=True, exist_ok=True)
        partial = path.with_name(f".{path.name}.{os.getpid()}.{threading.get_ident()}")
        partial.write_bytes(pickle.dumps(result))
        os.replace(partial, path)
        return result

    return cached
