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

"""Restoration, backtracking and bounded planning in a deterministic toy plant."""

from collections.abc import Callable

from branch_search import Progress, best_first, plan


def test_prioritize_an_earlier_choice_when_later_actions_disrupt_the_task() -> None:
    state = ""
    visited: list[str] = []

    def snapshot() -> Callable[[], None]:
        before = state

        def resume() -> None:
            nonlocal state
            state = before

        return resume

    def try_next(path: tuple[str, ...]) -> Progress:
        nonlocal state
        state += path[-1]
        assert state == "".join(path)
        visited.append(state)
        score = {"A": 1.0, "AX": -1.0, "AY": -0.5, "B": 1.0, "BX": 2.0, "BXZ": 3.0}
        return Progress(score[state], True, state == "BXZ")

    result = best_first(["AB", "XY", "Z"], snapshot, try_next, budget=6, alternative_cost=0.25)
    assert visited == ["A", "AX", "AY", "B", "BX", "BXZ"]
    assert result == ("B", "X", "Z")
    assert state == ""


def test_return_the_best_reached_boundary_when_ranked_practice_runs_out() -> None:
    def measure(path: tuple[int, ...]) -> Progress:
        return Progress(float(path[-1]), True, False)

    assert best_first(
        [[8], [2, 4], [3]], lambda: lambda: None, measure, budget=3, alternative_cost=1.0
    ) == (8, 4)


def test_revisit_the_first_choice_if_no_second_move_works() -> None:
    position = 0
    visited: list[int] = []

    def capture() -> Callable[[], None]:
        start = position

        def restore() -> None:
            nonlocal position
            position = start

        return restore

    def probe(path: tuple[int, ...]) -> Progress:
        nonlocal position
        position += path[-1]
        visited.append(position)
        return Progress(-abs(8 - position), position > 0, position in (1, 8))

    # From 1, neither step reaches 8. Of the viable starts, try 6 before 4.
    actions = plan([[1, 4, 6], [3, 2]], capture, probe, budget=7)
    assert actions == (6, 2)
    assert visited == [1, 4, 3, 4, 6, 9, 8]
    assert position == 0


def test_return_the_best_explored_prefix_at_the_budget() -> None:
    seen: list[tuple[int, ...]] = []

    def probe(path: tuple[int, ...]) -> Progress:
        seen.append(path)
        return Progress(path[-1], True, len(path) == 1)

    actions = plan([[9], [1, 3, 2], [4]], lambda: lambda: None, probe, budget=3)
    assert actions == (9, 3)
    assert seen == [(9,), (9, 1), (9, 3)]


def test_do_not_extend_discarded_paths() -> None:
    def probe(path: tuple[int, ...]) -> Progress:
        assert path != (0, 0)
        return Progress(1, path[0] == 1, len(path) == 2)

    assert plan([[0, 1], [0]], lambda: lambda: None, probe, budget=4) == (1, 0)
