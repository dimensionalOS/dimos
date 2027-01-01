# Copyright 2026-2027 Dimensional Inc.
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

"""The types of the functions that draw a message in Rerun, and how to mark one.

A package that draws its messages imports these from here. The bridge that calls the
renderers is in the viewer, which is an optional package.
"""

from __future__ import annotations

from collections.abc import Callable
import functools
from typing import TYPE_CHECKING, Any, NamedTuple, Protocol, TypeAlias, TypeVar, runtime_checkable

if TYPE_CHECKING:
    from rerun._baseclasses import Archetype


class RerunEntry(NamedTuple):
    """One entity to log. Static entries survive the viewer's memory limit."""

    path: str
    archetype: Archetype
    static: bool = False


RerunMulti: TypeAlias = "list[tuple[str, Archetype] | RerunEntry]"
RerunData: TypeAlias = "Archetype | RerunMulti"

if TYPE_CHECKING:
    # A renderer for an entity, or None to hide it.
    VisualOverride: TypeAlias = Callable[[Any], "RerunData | None"] | None
else:
    # Pydantic evaluates the annotations of the bridge's config at runtime, so keep rerun
    # types out of them.
    VisualOverride = Callable[..., Any] | None

# A region cell packed into a header seq: i in the high half, j in the low half,
# both signed 16 bit. pack_cell in mls_planner/rust/src/region_viz.rs owns this
# layout, the ray tracer copies it.
CELL_SHIFT = 16
CELL_MASK = 0xFFFF
CELL_SIGN = 0x8000


def region_entity(base: str, seq: int) -> str:
    """The entity of the region cell a native packed into a header seq."""
    cell_i = seq >> CELL_SHIFT
    cell_j = ((seq & CELL_MASK) ^ CELL_SIGN) - CELL_SIGN
    return f"{base}/{cell_i}_{cell_j}"


@runtime_checkable
class KeyedRenderer(Protocol):
    """A renderer whose entities are keyed by the message's header seq."""

    keyed_by_seq: bool

    def __call__(self, *args: object, **kwargs: object) -> object: ...


RendererT = TypeVar("RendererT", bound=Callable[..., object])


def keyed_by_seq(renderer: RendererT) -> RendererT:
    """Mark a renderer whose topic carries one message per seq, delivered latest per seq."""
    renderer.keyed_by_seq = True  # type: ignore[attr-defined]
    return renderer


def is_keyed_by_seq(renderer: object) -> bool:
    """Whether a renderer, or the function under a partial, is marked keyed."""
    while isinstance(renderer, functools.partial):
        renderer = renderer.func
    return isinstance(renderer, KeyedRenderer) and renderer.keyed_by_seq
