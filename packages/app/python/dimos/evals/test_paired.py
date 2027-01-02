# Copyright 2027 Dimensional Inc.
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

from __future__ import annotations

import pytest

from dimos.evals.paired import pair_starts


def test_equal_scores_can_hide_a_regression() -> None:
    starts = ["reconstructed/P01", "lateral/P01", "reconstructed/P02"]
    before = {starts[0]: True, starts[1]: False, starts[2]: True}
    after = {starts[1]: True, starts[2]: True, starts[0]: False}
    result = pair_starts(starts, before, after)
    assert result.paired == 3
    assert result.fixed == ("lateral/P01",)
    assert result.regressed == ("reconstructed/P01",)
    assert not result.missing_before and not result.missing_after


def test_missing_on_either_or_both_sides() -> None:
    result = pair_starts(["a", "b", "c", "d"], {"a": False, "b": True}, {"a": True, "c": True})
    assert result.paired == 1
    assert result.fixed == ("a",)
    assert result.regressed == ()
    assert result.missing_before == ("c", "d")
    assert result.missing_after == ("b", "d")


def test_start_identity_must_match_the_plan() -> None:
    with pytest.raises(ValueError, match="Duplicate"):
        pair_starts(["a", "a"], {"a": False}, {"a": True})
    with pytest.raises(ValueError, match="outside"):
        pair_starts(["a"], {"a": True}, {"b": True})


@pytest.mark.parametrize("bad", [{"a": "False"}, {"a": None}, {"": True}, {1: True, "1": False}])
def test_verdicts_are_named_booleans(bad: dict[str, bool]) -> None:
    with pytest.raises(ValueError, match="binary"):
        pair_starts(["a", "1"], bad, {})
