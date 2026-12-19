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

"""Compare controls and short sequences using exact simulator restoration."""

from collections.abc import Callable, Iterable, Sequence
from typing import NamedTuple, TypeVar

Policy = TypeVar("Policy")
Sample = TypeVar("Sample")


def search(
    choices: Iterable[Policy],
    restore: Callable[[], None],
    rollout: Callable[[Policy], Sample],
    score: Callable[[Sample], float],
) -> tuple[int, Sample, list[float]]:
    scores = []
    best = None
    for i, choice in enumerate(choices):
        restore()
        result = rollout(choice)
        value = score(result)
        if best is None or value > best[0]:
            best = (value, i, result)
        scores.append(value)
    if best is None:
        raise ValueError("No candidate submitted")
    restore()
    return best[1], best[2], scores


class Progress(NamedTuple):
    """Rank a probe at one boundary. A preferred branch is tried immediately."""

    score: float
    viable: bool
    preferred: bool


def plan(
    stages: Sequence[Sequence[Policy]],
    capture: Callable[[], Callable[[], None]],
    probe: Callable[[tuple[Policy, ...]], Progress],
    *,
    budget: int,
) -> tuple[Policy, ...]:
    """Find a sequence by shooting one segment at a time from exact snapshots.

    Probe executes just the last choice in the supplied path. Try a preferred
    continuation immediately. Otherwise compare the viable alternatives at
    that boundary before choosing which one to explore next. If all children
    fail, spend the remaining probes revisiting the preceding decision.

    Always rewind. When the budget runs out, return the highest-scoring path
    at the deepest boundary reached. Its length records the actual horizon.
    Re-execution and independent grading belong to the caller.
    """
    root = capture()
    best = (-1, float("-inf"))
    path: tuple[Policy, ...] = ()
    spent = 0

    def visit(prefix: tuple[Policy, ...], rewind: Callable[[], None]) -> bool:
        nonlocal path, best, spent
        step = len(prefix)
        pending: list[tuple[float, tuple[Policy, ...], Callable[[], None]]] = []
        for action in stages[step]:
            if spent >= budget:
                return False
            rewind()
            child = (*prefix, action)
            value = probe(child)
            spent += 1
            if (step, value.score) > best:
                best = (step, value.score)
                path = child
            if step + 1 == len(stages):
                if value.preferred:
                    path = child
                    return True
            elif value.preferred:
                if visit(child, capture()):
                    return True
            elif value.viable:
                pending.append((value.score, child, capture()))
        for _, child, resume in sorted(pending, key=lambda p: p[0], reverse=True):
            if visit(child, resume):
                return True
        return False

    try:
        if stages:
            visit((), root)
    finally:
        root()
    return path
