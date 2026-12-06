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
from pathlib import Path
import sys
from typing import NamedTuple

from dimos.constants import WORKER_CPU_BUDGET

# Loads are float sums: three requests of 0.1 leave a hair less than 0.2 free under 0.5.
_TOLERANCE = 1e-9


class Placement(NamedTuple):
    # The shared worker of each module, as an index. New workers come after the existing ones.
    workers: list[int]
    n_new: int
    # The chosen placement exceeds a shared worker's budget at the worker limit.
    overcommitted: bool


def _cgroup_cpu_limit(membership: str, mounts: str, cores: int) -> int:
    """Apply CPU quotas from the process's cgroup and each visible ancestor."""
    paths = {}
    for entry in membership.splitlines():
        _, controllers, cgroup_path = entry.split(":", 2)
        if not controllers or "cpu" in controllers.split(","):
            paths["cgroup" if controllers else "cgroup2"] = Path(cgroup_path)
    for entry in mounts.splitlines():
        location, fs = entry.split(" - ", 1)
        kind, _, options = fs.split()[:3]
        if kind not in paths or (kind == "cgroup" and "cpu" not in options.split(",")):
            continue
        root, mountpoint = (Path(s.replace(r"\040", " ")) for s in location.split()[3:5])
        path = paths[kind]
        # In a private cgroup namespace the path is relative to the namespace root.
        relative = path.relative_to(root) if path.is_relative_to(root) else path.relative_to("/")
        # cgroup namespaces can describe a process outside their root with "..".
        directory = mountpoint if ".." in relative.parts else mountpoint / relative
        while directory.is_relative_to(mountpoint):
            try:
                if kind == "cgroup2":
                    quota, period = (directory / "cpu.max").read_text().split()
                else:
                    quota = (directory / "cpu.cfs_quota_us").read_text().strip()
                    period = (directory / "cpu.cfs_period_us").read_text().strip()
                if quota not in ("max", "-1"):
                    cores = min(cores, max(1, math.ceil(int(quota) / int(period))))
            except OSError:
                # A level may have no CPU controller or be hidden by a container mount.
                pass
            if directory == mountpoint:
                break
            directory = directory.parent
    return cores


def usable_cores() -> int:
    """CPU capacity available under both process affinity and Linux cgroup quotas."""
    cores = (
        len(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else os.cpu_count() or 1
    )
    if sys.platform == "linux":
        try:
            return _cgroup_cpu_limit(
                Path("/proc/self/cgroup").read_text(errors="surrogateescape"),
                Path("/proc/self/mountinfo").read_text(errors="surrogateescape"),
                cores,
            )
        except OSError:
            pass  # /proc may be unavailable.
    return cores


def _best_fit(
    requests: Sequence[float],
    order: list[int],
    existing: Sequence[float],
    budget: float,
    limit: int,
) -> Placement | None:
    """Try packing the batch within the worker limit before adding a process or warning."""
    loads = list(existing)
    workers = [0] * len(requests)
    for i in order:
        size = min(requests[i], budget)
        fits = (j for j, load in enumerate(loads) if load + size <= budget + _TOLERANCE)
        worker = max(fits, key=loads.__getitem__, default=-1)
        if worker == -1:
            if len(loads) >= limit:
                return None
            worker = len(loads)
            loads.append(0.0)
        loads[worker] += requests[i]
        workers[i] = worker
    return Placement(workers, len(loads) - len(existing), False)


def place_modules(
    requests: Sequence[float],
    loads: Sequence[float],
    *,
    n_workers: int,
    max_workers: int,
    budget: float = WORKER_CPU_BUDGET,
) -> Placement:
    """Assign new modules to shared workers by their ``cpu_request``.

    ``requests`` are the new modules. ``loads`` are the existing shared workers, each
    one the sum of the requests of its modules. Dedicated modules take no part.

    With ``n_workers`` 0 the pool is sized automatically: a worker takes modules until
    their requests reach ``budget``, up to ``max_workers`` workers. A positive
    ``n_workers`` is the number of shared workers, with no budget.
    """
    existing = loads
    loads = list(existing)
    n_existing = len(loads)
    automatic = n_workers == 0
    if automatic:
        # Add the workers for the whole batch first, so the batch spreads evenly over them.
        # A module above the budget fills one worker, not several.
        free = sum(max(0.0, budget - load) for load in loads)
        overflow = sum(min(request, budget) for request in requests) - free
        planned = max(0, math.ceil(overflow / budget - _TOLERANCE))
        to_add = min(planned, max_workers - n_existing)
    else:
        planned = to_add = n_workers - n_existing

    workers = [0] * len(requests)
    overcommitted = False
    # Largest first, so the small modules even out the loads.
    order = sorted(range(len(requests)), key=lambda i: -requests[i])
    for i in order:
        # A worker is only added together with its first module, so none stays empty.
        if to_add > 0 or not loads:
            to_add -= 1
            loads.append(0.0)
            worker = len(loads) - 1
        else:
            worker = min(range(len(loads)), key=loads.__getitem__)
            if automatic and loads[worker] + requests[i] > budget + _TOLERANCE:
                if len(loads) < max_workers:
                    loads.append(0.0)
                    worker = len(loads) - 1
                else:
                    overcommitted = True
        loads[worker] += requests[i]
        workers[i] = worker
    n_new = len(loads) - n_existing
    if automatic and n_new >= planned and (overcommitted or n_new > planned):
        limit = len(loads) if overcommitted else len(loads) - 1
        packed = _best_fit(requests, order, existing, budget, limit)
        if packed is not None:
            return packed
    return Placement(workers, n_new, overcommitted)
