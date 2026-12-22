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

"""The lazily-loaded pxr handle, its type aliases, and the small helpers every module here needs."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import itertools
from pathlib import Path
from threading import Lock
from types import ModuleType
from typing import Any, TypeAlias
import uuid

Vector = tuple[float, float, float]


_NO_USD = (
    "Reading or writing USD needs usd-core (pxr): pip install 'dimos-core[usd]', or "
    "uv sync --package dimos-core --extra usd --inexact in a checkout. On linux-aarch64 a wheel "
    "exists only from usd-core 26.11 and only for Python 3.11 and up, so a 3.10 arm robot "
    "cannot provide USD at all."
)
_PXR: Pxr | None = None
_PXR_LOCK = Lock()


def load_pxr() -> Pxr:
    global _PXR
    if _PXR is not None:
        return _PXR
    with _PXR_LOCK:
        if _PXR is None:
            # Let mujoco register its USD schemas first.
            try:
                import mujoco._usd  # noqa: F401
            except ImportError:
                pass
            try:
                from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdSkel, UsdUtils, Vt
            except ImportError as exc:  # pragma: no cover - only where the extra is absent
                raise ImportError(_NO_USD) from exc
            _PXR = Pxr(
                Gf=Gf,
                Sdf=Sdf,
                Tf=Tf,
                Usd=Usd,
                UsdGeom=UsdGeom,
                UsdPhysics=UsdPhysics,
                UsdSkel=UsdSkel,
                UsdUtils=UsdUtils,
                Vt=Vt,
            )
    return _PXR


Layer: TypeAlias = Any
Prim: TypeAlias = Any
Quat: TypeAlias = Any
Spec: TypeAlias = Any
Stage: TypeAlias = Any


@dataclass(frozen=True)
class Pxr:
    Gf: ModuleType
    Sdf: ModuleType
    Tf: ModuleType
    Usd: ModuleType
    UsdGeom: ModuleType
    UsdPhysics: ModuleType
    UsdSkel: ModuleType
    UsdUtils: ModuleType
    Vt: ModuleType


def frame_name(prim: Prim) -> str:
    """A joint's name: its displayName, else its prim name (links are named by frame_path)."""
    return str(prim.GetDisplayName() or prim.GetName())


def frame_path(prim: Prim) -> str:
    """The tf frame a prim carries: its path without the leading "/" (the namespace goes in front)."""
    return str(prim.GetPath())[1:]


def layer_from(pxr: Pxr, usd: str, what: str, root: Path | str | None) -> Layer:
    if root is None:
        layer = pxr.Sdf.Layer.CreateAnonymous(".usda")
    else:
        name = f".dimos-in-memory-{uuid.uuid4().hex}.usda"
        layer = pxr.Sdf.Layer.New(
            pxr.Sdf.FileFormat.FindByExtension(".usda"), str(Path(root) / name)
        )
    if not layer.ImportFromString(usd):
        raise ValueError(f"the USD for {what!r} is not a layer this build of USD can read")
    return layer


# Stage opens in flight in this process (thread, what, start), logged with any open's error to show which opens overlapped.
_opening: dict[int, tuple[str, str, float]] = {}
_opening_lock = Lock()


def open_stage(usd: str, what: str = "a layer", root: Path | str | None = None) -> Stage:
    import os
    import threading
    import time

    pxr = load_pxr()
    me = threading.get_ident()
    started = time.time()
    with _opening_lock:
        _opening[me] = (threading.current_thread().name, what, started)
        overlapping = [entry for key, entry in _opening.items() if key != me]
    try:
        stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, what, root))
    except Exception as error:
        with _opening_lock:
            overlapping += [
                entry for key, entry in _opening.items() if key != me and entry not in overlapping
            ]
        from dimos.utils.logging_config import setup_logger

        setup_logger().error(
            "a USD stage failed to open",
            what=what,
            root=str(root),
            pid=os.getpid(),
            thread=threading.current_thread().name,
            seconds=round(time.time() - started, 3),
            concurrent_opens=[
                {"thread": name, "what": other, "since_s": round(started - since, 3)}
                for name, other, since in overlapping
            ],
            error=str(error),
        )
        raise
    finally:
        with _opening_lock:
            _opening.pop(me, None)
    return stage


def unused_name(name: str, taken: Callable[[str], bool] | set[str]) -> str:
    """``name``, else the first of ``name_2``, ``name_3``... that is not ``taken``; a set of taken names gets it added."""
    is_taken = taken.__contains__ if isinstance(taken, set) else taken
    tries = itertools.chain([name], (f"{name}_{n}" for n in itertools.count(2)))
    chosen = next(candidate for candidate in tries if not is_taken(candidate))
    if isinstance(taken, set):
        taken.add(chosen)
    return chosen


# The last few stages read_stage opened, by (sha256 of the layer text, root): a module's checks read its USD's frames, joints and edges in turn, each a full open of a scene of ~136k prims.
_read_stages: dict[tuple[str, str], Stage] = {}
_read_stages_lock = Lock()


def read_stage(usd: str, what: str = "a layer", root: Path | str | None = None) -> Stage:
    """open_stage for a caller that only reads: the same layer text (under the same root) opened once and shared, so it must not be edited."""
    import hashlib

    key = (hashlib.sha256(usd.encode()).hexdigest(), str(root))
    with _read_stages_lock:
        stage = _read_stages.get(key)
        if stage is not None:
            return stage
    stage = open_stage(usd, what, root)
    with _read_stages_lock:
        _read_stages[key] = stage
        # Only a few held, so a process that reads many USDs once does not keep them all.
        while len(_read_stages) > 4:
            _read_stages.pop(next(iter(_read_stages)))
    return stage
