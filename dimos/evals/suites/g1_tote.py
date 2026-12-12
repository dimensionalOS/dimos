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

"""Frozen empty-tote task; reserve heldout tags until candidate selection ends."""

from pathlib import Path

from dimos.evals.environments.g1_tote import (
    PROTOCOL_PATH,
    ToteEnvironment,
    grade_tote_workflow,
    protocol,
    table_fixture,
)
from dimos.evals.types import EvalCase
from dimos.simulation.scenes.kitchen_living.room import ORIGINAL_TOTE_SCALE


def table_cases(path: Path = PROTOCOL_PATH) -> list[EvalCase]:
    """Build the same tabletop suite for a versioned, surveyed work area."""
    settings = protocol(path)
    measured = table_fixture(settings) is not None
    scale = settings.get("tote_scale", ORIGINAL_TOTE_SCALE)
    return [
        EvalCase(
            id=f"tote_{split}_seed_{seed}",
            inputs=settings["task"]
            if measured
            else "Grasp the empty tote, lift its entire collision surface clear of the table, carry at least 15 cm, place at the declared destination and release into a stable final state.",
            environment=ToteEnvironment(seed=seed, protocol_path=path, tote_scale=scale),
            grade=grade_tote_workflow,
            tags=frozenset({"g1", "tote", split, f"seed_{seed}"}),
            timeout_s=120,
        )
        for split, seeds in (
            ("dev", settings["training_seeds"]),
            ("heldout", settings["heldout_seeds"]),
        )
        for seed in seeds
    ]


SUITE = table_cases()
