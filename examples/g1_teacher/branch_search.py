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

"""Compare feedback choices from the same saved state before executing the winner."""

from collections.abc import Callable, Iterable
from typing import TypeVar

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
