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

"""Check continuous timing and restoration at the boundary between pick and place."""

from __future__ import annotations

from dataclasses import replace

from delivery_motion import Follower, Reach, View
from delivery_teacher import options
import numpy as np
from placement import Place
from staged_delivery import APPROACH, insertion_from, partition, storage_score
from test_delivery_motion import pick, reference


def test_rank_a_settled_placement_above_a_stack_or_a_displaced_next_target() -> None:
    def score(height: float, loose: float) -> float:
        return storage_score(np.array([height]), np.ones(1), np.array([loose]), 0.009)

    assert score(0.009, 1) == 1
    assert score(0.009, 0) == 0
    assert 0 < score(0.095, 1) < score(0.02, 1) < 1


def test_rehearsal_partitions_the_original_timeline_without_touching_the_carry() -> None:
    s = pick()
    carry = replace(s, index=1, hand=None, ticks={"tote_lower": 880}, start=s.stop, stop=1100)
    steps = partition([s, carry])
    assert [i for stage in steps for i in range(stage.start, stage.stop)] == list(range(carry.stop))
    assert steps[-1] is carry
    assert steps[1].start == s.ticks["move"] + 65
    assert steps[0].index == steps[1].index == s.index
    assert steps[1].ticks == s.ticks
    for indices, menu in zip(APPROACH, options(), strict=True):
        assert sorted(indices) == list(range(len(menu)))


def test_an_insertion_cannot_move_the_start_of_another_probe() -> None:
    target = reference()
    source = pick()
    source.ticks.update(clear=715, set=540)
    pickup = Follower(source, [target] * 800, Reach())
    pickup.correction[1, 2] = 0.017
    view = View(np.eye(3), np.zeros((2, 3)), np.zeros(3), np.eye(3))
    original = insertion_from(pickup, [target] * 800, 0)
    first = original.command(500, target, view)
    original.command(510, target, view)
    alternative = insertion_from(pickup, [target] * 800, 1)
    assert isinstance(alternative, Place)
    assert alternative.correction[1, 2] == 0.017
    np.testing.assert_array_equal(alternative.aim, np.zeros((2, 3)))
    replay = insertion_from(pickup, [target] * 800, 0)
    np.testing.assert_array_equal(replay.command(500, target, view).wrists, first.wrists)
