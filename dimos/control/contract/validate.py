# Copyright 2025-2026 Dimensional Inc.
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

"""Checks a command against a robot's limits table before it is sent.

``validate_command`` runs on every command and returns a result instead of
raising: a refused command is an ordinary event to count, not an error to
unwind. A command is all or nothing. If any value is refused, none is sent,
so the robot is never left half-told.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import math

from dimos.control.contract.keys import SEPARATOR, Interface
from dimos.control.contract.limits import Limits


@dataclass(frozen=True, slots=True)
class Rejected:
    """Why a command was refused: a short ``reason`` and the ``detail`` behind it."""

    reason: str
    detail: str


@dataclass(frozen=True, slots=True)
class CommandBatch:
    """An accepted command, ready to send to the robot.

    Attributes:
        values: The numbers to send, by key.
        clamped: Keys whose values were past a clamping limit and were pulled
            back to it.
    """

    values: dict[str, float]
    clamped: tuple[str, ...] = ()


def recovering_toward_limit(
    value: float,
    limit: Limits,
    measured: float | None,
    previous: float | None,
) -> bool:
    """Whether an out-of-bounds position ``value`` holds or steps back toward ``limit``.

    When external hand-guiding or gravity carries a joint past its nominal model
    limit, commands may hold that pose or move inward toward ``[limit.lo, limit.hi]``
    without being allowed to drive further out. When ``measured`` is provided,
    the joint must still be measured past that bound; only when ``measured`` is
    ``None`` may a strictly inward step from an out-of-bounds ``previous``
    command be accepted.
    """
    if not math.isfinite(value):
        return False
    if limit.hi is not None and value > limit.hi:
        if limit.lo is not None and value < limit.lo:
            return False
        if measured is not None:
            return math.isfinite(measured) and measured > limit.hi and value <= measured
        return (
            previous is not None
            and math.isfinite(previous)
            and previous > limit.hi
            and value < previous
        )
    if limit.lo is not None and value < limit.lo:
        if measured is not None:
            return math.isfinite(measured) and measured < limit.lo and value >= measured
        return (
            previous is not None
            and math.isfinite(previous)
            and previous < limit.lo
            and value > previous
        )
    return True


def validate_command(
    values: Mapping[str, float],
    limits: Mapping[str, Limits],
    *,
    measured: Mapping[str, float] | None = None,
    previous: Mapping[str, float] | None = None,
) -> CommandBatch | Rejected:
    """Check a command against a robot's limits table, and return what to send, or why not.

    Every key must be in the table, and every value finite and within its
    limit; a value past a limit that clamps is pulled back to it. Position
    commands outside a non-clamping limit are also accepted when
    ``recovering_toward_limit`` confirms the joint is already outside the bound
    and the command holds or steps back toward it. One refused value refuses
    the whole command. An empty command is accepted and sends nothing.

    Args:
        values: Named values in each key's unit, e.g.
            ``{"arm/joint1/position": 0.3}``.
        limits: The robot's table, from ``dimos.control.contract.limits``.
        measured: Optional latest measured values by key, for inward recovery.
        previous: Optional previously accepted values by key, for inward recovery.
    """
    unknown = sorted(key for key in values if key not in limits)
    if unknown:
        return Rejected("unknown_key", f"not keys this robot accepts: {unknown}")

    position_suffix = f"{SEPARATOR}{Interface.POSITION}"
    sent: dict[str, float] = {}
    clamped: list[str] = []
    for key, value in values.items():
        if not math.isfinite(value):
            return Rejected("non-finite", f"{key} = {value}")
        limit = limits[key]
        if limit.lo is not None and value < limit.lo:
            if not limit.clamp:
                measured_val = measured.get(key) if measured is not None else None
                prev_val = previous.get(key) if previous is not None else None
                if key.endswith(position_suffix) and recovering_toward_limit(
                    value, limit, measured_val, prev_val
                ):
                    sent[key] = value
                    continue
                return Rejected("limit", f"{key} = {value} is below its limit {limit.lo}")
            sent[key] = limit.lo
            clamped.append(key)
        elif limit.hi is not None and value > limit.hi:
            if not limit.clamp:
                measured_val = measured.get(key) if measured is not None else None
                prev_val = previous.get(key) if previous is not None else None
                if key.endswith(position_suffix) and recovering_toward_limit(
                    value, limit, measured_val, prev_val
                ):
                    sent[key] = value
                    continue
                return Rejected("limit", f"{key} = {value} is above its limit {limit.hi}")
            sent[key] = limit.hi
            clamped.append(key)
        else:
            sent[key] = value
    return CommandBatch(values=sent, clamped=tuple(clamped))
