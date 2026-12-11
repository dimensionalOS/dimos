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

import json
from pathlib import Path
from typing import Any

import pytest

from dimos.evals.suites.robodojo import PROMPT, SUITE, case_id, robodojo_score
from dimos.evals.types import Outcome

DIMENSIONS = ("generalization", "memory", "precision", "long-horizon", "open")


def test_suite_has_one_case_per_runnable_robodojo_task() -> None:
    assert len(SUITE) == 54
    assert len({case.id for case in SUITE}) == 54
    dimension = [tag for case in SUITE for tag in case.tags if tag in DIMENSIONS]
    # 12 generalization tasks, each with its random layout too; "open" is outside
    # RoboDojo's headline average.
    assert [dimension.count(name) for name in DIMENSIONS] == [24, 6, 8, 8, 8]
    assert sum("random_layout" in case.tags for case in SUITE) == 12


def test_every_case_has_the_same_prompt() -> None:
    case = next(c for c in SUITE if c.id == "robodojo_play_xylophone")

    assert case_id("play_Xylophone") == "robodojo_play_xylophone"
    assert "robodojo_play_xylophone" in case.tags
    # The task is RoboDojo's own text, in the agent's task file: nothing is written per task.
    assert {c.inputs for c in SUITE} == {PROMPT}
    assert case.environment.config.agent_artifacts == ("task",)  # type: ignore[attr-defined]


def test_a_longer_step_limit_gets_a_longer_wall_clock_limit() -> None:
    by_id = {case.id: case for case in SUITE}

    # align_blocks allows 200 control steps, fasten_screws 1900.
    assert by_id["robodojo_fasten_screws"].timeout_s > by_id["robodojo_align_blocks"].timeout_s


def _outcome(tmp_path: Path, details: Any) -> Outcome:
    results = tmp_path / "_result.json"
    results.write_text(json.dumps({"success_rate": 0.0, "score": 0.0, "details": details}))
    return Outcome(trajectory=None, artifacts={"robodojo_results": results})  # type: ignore[arg-type]


@pytest.mark.parametrize(
    ("record", "score"),
    [
        ({"layout_id": 0, "success": True, "score": 1.0}, 1.0),
        # RoboDojo's stage points: 15 of 100 for two of the three bowls stacked.
        ({"layout_id": 0, "success": False, "score": 0.15}, 0.15),
        ({"layout_id": 0, "success": False, "score": 0.0}, 0.0),
    ],
)
def test_the_score_is_robodojos(tmp_path: Path, record: dict[str, Any], score: float) -> None:
    assert robodojo_score(_outcome(tmp_path, {"0": record})) == pytest.approx(score)
    assert robodojo_score(_outcome(tmp_path, [record])) == pytest.approx(score)


def test_an_episode_robodojo_never_scored_is_an_error_not_a_zero(tmp_path: Path) -> None:
    outcome = Outcome(trajectory=None, artifacts={"robodojo_results": tmp_path / "_result.json"})  # type: ignore[arg-type]

    with pytest.raises(FileNotFoundError, match="RoboDojo wrote no results"):
        robodojo_score(outcome)


def test_only_success_passes() -> None:
    assert {case.threshold for case in SUITE} == {1.0}


def test_an_episode_robodojo_left_out_scores_nothing(tmp_path: Path) -> None:
    assert robodojo_score(_outcome(tmp_path, {})) == 0.0
