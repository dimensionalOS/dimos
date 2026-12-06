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

"""Which shared worker each new module runs on, and how many workers to add."""

from __future__ import annotations

from collections.abc import Sequence
import math
import os
from typing import NamedTuple

from dimos.constants import WORKER_CPU_BUDGET

# Loads are float sums: three requests of 0.1 leave a hair less than 0.2 free under 0.5.
_TOLERANCE = 1e-9


class Placement(NamedTuple):
    # The shared worker of each module, as an index. New workers come after the existing ones.
    workers: list[int]
    n_new: int
    # The machine has too few cores for the requests, so a worker went over the budget.
    overcommitted: bool


def usable_cores() -> int:
    """Cores this process may run on. A container or taskset can allow fewer than the machine has."""
    if hasattr(os, "sched_getaffinity"):
        return len(os.sched_getaffinity(0))
    return os.cpu_count() or 1  # macOS has no CPU affinity


def place_modules(
    requests: Sequence[float],
    loads: Sequence[float],
    *,
    n_workers: int,
    max_workers: int,
) -> Placement:
    """Assign new modules to shared workers by their ``cpu_request``.

    ``requests`` are the new modules. ``loads`` are the existing shared workers, each
    one the sum of the requests of its modules. Dedicated modules take no part.

    With ``n_workers`` 0 the pool is sized automatically: a worker takes modules until
    their requests reach ``WORKER_CPU_BUDGET``, up to ``max_workers`` workers. A positive
    ``n_workers`` is the number of shared workers, with no budget.
    """
    loads = list(loads)
    n_existing = len(loads)
    automatic = n_workers == 0
    if automatic:
        # Add the workers for the whole batch first, so the batch spreads evenly over them.
        # A module above the budget fills one worker, not several.
        free = sum(max(0.0, WORKER_CPU_BUDGET - load) for load in loads)
        overflow = sum(min(request, WORKER_CPU_BUDGET) for request in requests) - free
        to_add = min(math.ceil(overflow / WORKER_CPU_BUDGET - _TOLERANCE), max_workers - n_existing)
    else:
        to_add = n_workers - n_existing

    workers = [0] * len(requests)
    overcommitted = False
    # Largest first, so the small modules even out the loads.
    for i in sorted(range(len(requests)), key=lambda i: -requests[i]):
        # A worker is only added together with its first module, so none stays empty.
        if to_add > 0 or not loads:
            to_add -= 1
            loads.append(0.0)
            worker = len(loads) - 1
        else:
            worker = min(range(len(loads)), key=loads.__getitem__)
            if automatic and loads[worker] + requests[i] > WORKER_CPU_BUDGET + _TOLERANCE:
                if len(loads) < max_workers:
                    loads.append(0.0)
                    worker = len(loads) - 1
                else:
                    overcommitted = True
        loads[worker] += requests[i]
        workers[i] = worker
    return Placement(workers, len(loads) - n_existing, overcommitted)
