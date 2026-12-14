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

"""When gripper jaws have stopped moving, judged one reading at a time.

The one settle rule of the stack: the gripper task applies it to every tick's reading,
and grasp verification to a polled readback.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

#: Largest change between two readings that counts as standing still (fraction of travel).
SETTLE_TOLERANCE = 0.005
#: Consecutive still readings that make the jaws settled.
SETTLE_SAMPLES = 3


@dataclass(frozen=True)
class SettleState:
    """Whether the jaws have settled, and whether they moved since the first reading."""

    settled: bool
    moved: bool


class SettleDetector:
    """Decide, reading by reading, when jaws commanded to ``target`` have settled.

    Settled once ``samples`` consecutive readings each lie within ``tolerance`` of the one
    before, *and* the jaws either moved more than ``tolerance`` from the first reading or
    lie within ``arrival_tolerance`` of the target. Without that second condition a
    reading taken before the jaws react would call the old position settled.

    Readings and the target hold one value per joint, in the same units (normalized
    travel, 0.0 closed to 1.0 open).

    Args:
        target: Where the jaws were commanded, per joint.
        samples: Consecutive still readings needed.
        tolerance: Largest change between readings that counts as still.
        arrival_tolerance: How near the target counts as arrived; None: ``tolerance``.
    """

    def __init__(
        self,
        target: Sequence[float],
        *,
        samples: int = SETTLE_SAMPLES,
        tolerance: float = SETTLE_TOLERANCE,
        arrival_tolerance: float | None = None,
    ) -> None:
        if samples < 1 or not tolerance > 0.0:
            raise ValueError("samples must be >= 1 and tolerance > 0")
        self._target = [float(value) for value in target]
        self._samples = samples
        self._tolerance = tolerance
        self._arrival = tolerance if arrival_tolerance is None else arrival_tolerance
        self._first: list[float] | None = None
        self._last: list[float] | None = None
        self._still = 0
        self._moved = False
        self._settled = False

    @property
    def state(self) -> SettleState:
        return SettleState(self._settled, self._moved)

    def update(self, reading: Sequence[float]) -> bool:
        """Take one reading; whether the jaws have settled."""
        values = [float(value) for value in reading]
        if len(values) != len(self._target):
            raise ValueError(f"expected {len(self._target)} readings, got {len(values)}")
        if self._first is None:
            self._first = values
        if self._last is not None and _within(values, self._last, self._tolerance):
            self._still += 1
        else:
            self._still = 1
        if not _within(values, self._first, self._tolerance):
            self._moved = True
        self._last = values
        arrived = _within(values, self._target, self._arrival)
        self._settled = self._still >= self._samples and (self._moved or arrived)
        return self._settled


def _within(a: Sequence[float], b: Sequence[float], tolerance: float) -> bool:
    return all(abs(x - y) <= tolerance for x, y in zip(a, b, strict=True))
