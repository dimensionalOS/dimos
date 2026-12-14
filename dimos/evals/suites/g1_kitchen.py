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

"""G1 GlobalMocap interaction checks with measured holds and controller delay."""

from dimos.evals.environments.g1_kitchen import POLICY, KitchenEnvironment, grade_kitchen
from dimos.evals.types import EvalCase

SUITE = [
    EvalCase(
        id=f"g1_kitchen_{scenario}_{delay * 2}ms",
        inputs=f"Run the {scenario} kitchen case at {delay * 2} ms motor delay and verify the physical outcome.",
        environment=KitchenEnvironment(scenario=scenario, delay_steps=delay),
        grade=grade_kitchen,
        tags=frozenset({"g1", "kitchen", POLICY, scenario, f"delay_{delay * 2}ms"}),
        timeout_s=450 if scenario in ("clear_table", "repick") else 60,
    )
    for scenario, delays in (
        ("reverse", (0, 8)),
        ("pivot", (0, 8)),
        ("weave", (0, 8)),
        ("return", (0, 8)),
        # Releasing Q briefly unloaded both feet at 18 ms.
        ("sidestep", (0, 8, 9)),
        # Both heels rose on the right-hand approach at 4 ms.
        ("clear_table", (0, 2, 8)),
        ("repick", (0, 2, 8)),
    )
    for delay in delays
]
