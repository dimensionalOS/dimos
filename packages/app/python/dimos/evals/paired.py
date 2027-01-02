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

"""Per-start comparisons for two evaluations of the same batch."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

from dimos.evals.types import EvalCase, Outcome


@dataclass(frozen=True)
class PairedStarts:
    paired: int
    fixed: tuple[str, ...]
    regressed: tuple[str, ...]
    missing_before: tuple[str, ...]
    missing_after: tuple[str, ...]


def validate_verdicts(verdicts: Mapping[str, bool]) -> None:
    """Each recorded start must survive a JSON round trip with its identity and grade."""
    if any(
        not isinstance(key, str) or not key or not isinstance(value, bool)
        for key, value in verdicts.items()
    ):
        raise ValueError("Expected a named binary verdict for each start")


def batch_verdicts(case: EvalCase, outcome: Outcome, score: float) -> dict[str, bool] | None:
    """Apply the same batch grading contract during execution and later regrading."""
    if case.verdicts is None:
        return None
    verdicts = case.verdicts(outcome)
    validate_verdicts(verdicts)
    if not verdicts or sum(verdicts.values()) / len(verdicts) != score:
        raise ValueError("Start verdicts disagree with the batch score")
    return verdicts


def pair_starts(
    planned: Sequence[str], before: Mapping[str, bool], after: Mapping[str, bool]
) -> PairedStarts:
    """Compare measured outcomes in plan order. Missing evidence is never a failed start."""
    validate_verdicts(before)
    validate_verdicts(after)
    expected = set(planned)
    if len(expected) != len(planned):
        raise ValueError("Duplicate start in evaluation plan")
    unexpected = (before.keys() | after.keys()) - expected
    if unexpected:
        raise ValueError(f"Starts outside the evaluation plan: {sorted(unexpected)}")

    paired = [key for key in planned if key in before and key in after]
    return PairedStarts(
        paired=len(paired),
        fixed=tuple(k for k in paired if not before[k] and after[k]),
        regressed=tuple(k for k in paired if before[k] and not after[k]),
        missing_before=tuple(k for k in planned if k not in before),
        missing_after=tuple(k for k in planned if k not in after),
    )
