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

import pytest

from dimos.core.coordination.worker_placement import (
    Placement,
    _cgroup_cpu_limit,
    place_modules,
    usable_cores,
)


def _place(requests, loads=(), *, n_workers=0, max_workers=32) -> Placement:
    return place_modules(requests, loads, n_workers=n_workers, max_workers=max_workers, budget=0.5)


def _loads(requests, loads, placement) -> list[float]:
    """Worker loads after the placement, rounded so float sums compare cleanly."""
    result = [*loads, *[0.0] * placement.n_new]
    for request, worker in zip(requests, placement.workers, strict=True):
        result[worker] += request
    return [round(load, 6) for load in result]


def test_no_modules_adds_no_worker() -> None:
    assert _place([]) == Placement([], 0, False)
    assert _place([], [0.2]) == Placement([], 0, False)


@pytest.mark.parametrize(
    "n_modules, expected",
    [
        (1, [0.1]),
        (5, [0.5]),
        # The workers for the batch are added first, so it splits evenly instead of 5 and 1.
        (6, [0.3, 0.3]),
        (10, [0.5, 0.5]),
        (11, [0.4, 0.4, 0.3]),
    ],
)
def test_a_batch_gets_enough_workers_for_its_requests(n_modules, expected) -> None:
    requests = [0.1] * n_modules

    placement = _place(requests)

    assert placement.n_new == len(expected)
    assert sorted(_loads(requests, [], placement), reverse=True) == expected
    assert not placement.overcommitted


def test_ten_modules_at_the_smallest_request_share_one_worker() -> None:
    assert _place([0.05] * 10) == Placement([0] * 10, 1, False)


def test_float_rounding_does_not_add_a_worker() -> None:
    # Three default modules are loaded, and two more fill the worker exactly.
    load = 0.1 + 0.1 + 0.1
    assert 0.1 + 0.1 > 0.5 - load

    assert _place([0.1, 0.1], [load]) == Placement([0, 0], 0, False)


def test_the_largest_modules_are_placed_first() -> None:
    requests = [0.1, 0.4, 0.1, 0.3]

    placement = _place(requests)

    # 0.4 and 0.3 open the two workers, then each 0.1 goes to the lighter one.
    assert placement == Placement([1, 0, 0, 1], 2, False)
    assert _loads(requests, [], placement) == [0.5, 0.4]


def test_new_modules_fill_free_room_before_a_worker_is_added() -> None:
    assert _place([0.1, 0.1], [0.2]) == Placement([0, 0], 0, False)
    assert _place([0.1, 0.1], [0.4, 0.2]) == Placement([1, 1], 0, False)


def test_only_the_part_that_does_not_fit_adds_workers() -> None:
    requests = [0.1] * 4
    loads = [0.3]

    placement = _place(requests, loads)

    assert placement.n_new == 1
    assert _loads(requests, loads, placement) == [0.4, 0.3]


def test_a_module_that_fits_no_worker_gets_a_new_one() -> None:
    # 0.1 is free in total, but no single worker has room for 0.1 more.
    assert _place([0.1], [0.45, 0.45]) == Placement([2], 1, False)


@pytest.mark.parametrize(
    "requests, loads, expected",
    [
        ([0.8], [], [0.8]),
        ([0.8, 0.8], [], [0.8, 0.8]),
        # The big module fills its worker, the small ones share the next.
        ([0.1, 0.8, 0.1], [], [0.8, 0.2]),
        ([0.8], [0.1], [0.1, 0.8]),
    ],
)
def test_a_module_larger_than_the_budget_gets_one_worker(requests, loads, expected) -> None:
    placement = _place(requests, loads)

    assert _loads(requests, loads, placement) == expected
    assert not placement.overcommitted


def test_shared_workers_stop_at_the_core_count() -> None:
    requests = [0.1] * 15

    placement = _place(requests, max_workers=2)

    assert placement.n_new == 2
    assert _loads(requests, [], placement) == [0.8, 0.7]
    assert placement.overcommitted


def test_full_workers_at_the_core_count_take_the_module_anyway() -> None:
    assert _place([0.1], [0.5, 0.4], max_workers=2) == Placement([1], 0, False)
    assert _place([0.1], [0.5, 0.5], max_workers=2) == Placement([0], 0, True)


@pytest.mark.parametrize(
    "n_workers, n_modules, expected",
    [
        (2, 5, [1.2, 0.8]),
        (1, 3, [1.2]),
        # One worker per module when there are fewer modules than workers.
        (10, 3, [0.4, 0.4, 0.4]),
    ],
)
def test_manual_mode_fixes_the_worker_count_and_has_no_budget(
    n_workers, n_modules, expected
) -> None:
    requests = [0.4] * n_modules

    placement = _place(requests, n_workers=n_workers, max_workers=1)

    assert _loads(requests, [], placement) == expected
    assert not placement.overcommitted


def test_manual_mode_adds_workers_up_to_the_count() -> None:
    # One of two workers exists. The new one takes a module first, then the lighter one does.
    assert _place([0.1, 0.1, 0.1], [0.3], n_workers=2) == Placement([1, 1, 1], 1, False)
    assert _place([0.1, 0.1], [0.3, 0.1], n_workers=2) == Placement([1, 1], 0, False)


def test_manual_mode_uses_workers_above_the_count() -> None:
    # A restart puts a module on a fresh worker, which can take the pool past n_workers.
    assert _place([0.1], [0.2, 0.1], n_workers=1) == Placement([1], 0, False)


def test_usable_cores_is_at_least_one() -> None:
    assert usable_cores() >= 1


@pytest.mark.parametrize("cores", [2, 3])
def test_batch_is_repacked_before_growing_or_exceeding_the_budget(cores):
    requests = [0.25, 0.25, 0.2, 0.2, 0.1]
    result = _place(requests, max_workers=cores)
    assert _loads(requests, [], result) == [0.5, 0.5]
    assert not result.overcommitted


@pytest.mark.parametrize("version", [1, 2])
def test_cgroup_quota_includes_visible_ancestors_and_affinity(tmp_path, version):
    child = tmp_path / "child"
    child.mkdir()
    if version == 2:
        membership = "0::/slice/child"
        mount = f"1 0 0:1 /slice {tmp_path} rw - cgroup2 cgroup rw"
        (tmp_path / "cpu.max").write_text("100000 100000")
        (child / "cpu.max").write_text("max 100000")
    else:
        membership = "3:cpu,cpuacct:/slice/child"
        mount = f"1 0 0:1 /slice {tmp_path} rw - cgroup cgroup rw,cpu,cpuacct"
        (tmp_path / "cpu.cfs_quota_us").write_text("100000")
        (tmp_path / "cpu.cfs_period_us").write_text("100000")
        (child / "cpu.cfs_quota_us").write_text("-1")
        (child / "cpu.cfs_period_us").write_text("100000")

    assert _cgroup_cpu_limit(membership, mount, 32) == 1
