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
import importlib.util
import itertools
from pathlib import Path
import platform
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
            # On Linux, MuJoCo USD's RTLD_GLOBAL libraries crash Drake's URDF parser unless Drake loads first.
            if platform.system() == "Linux" and importlib.util.find_spec("pydrake") is not None:
                import pydrake.multibody.parsing  # noqa: F401
            # Let mujoco register its USD schemas first.
            try:
                import mujoco._usd  # noqa: F401
            except ImportError:
                pass
            try:
                from pxr import (
                    Gf,
                    Plug,
                    Sdf,
                    Tf,
                    Usd,
                    UsdGeom,
                    UsdLux,
                    UsdPhysics,
                    UsdSkel,
                    UsdUtils,
                    Vt,
                )
            except ImportError as exc:  # pragma: no cover - only where the extra is absent
                raise ImportError(_NO_USD) from exc
            _PXR = Pxr(
                Gf=Gf,
                Plug=Plug,
                Sdf=Sdf,
                Tf=Tf,
                Usd=Usd,
                UsdGeom=UsdGeom,
                UsdLux=UsdLux,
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
    Plug: ModuleType
    Sdf: ModuleType
    Tf: ModuleType
    Usd: ModuleType
    UsdGeom: ModuleType
    UsdLux: ModuleType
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


def open_stage(usd: str, what: str = "a layer", root: Path | str | None = None) -> Stage:
    pxr = load_pxr()
    return pxr.Usd.Stage.Open(layer_from(pxr, usd, what, root))


def unused_name(name: str, taken: Callable[[str], bool] | set[str]) -> str:
    """``name``, else the first of ``name_2``, ``name_3``... that is not ``taken``; a set of taken names gets it added."""
    is_taken = taken.__contains__ if isinstance(taken, set) else taken
    tries = itertools.chain([name], (f"{name}_{n}" for n in itertools.count(2)))
    chosen = next(candidate for candidate in tries if not is_taken(candidate))
    if isinstance(taken, set):
        taken.add(chosen)
    return chosen
