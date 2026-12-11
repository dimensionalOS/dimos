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

"""Fixed approach protocol and seeds; no grasp until physical stages qualify."""

from dimos.evals.environments.g1_reach import ReachEnvironment, grade_reach
from dimos.evals.types import EvalCase

SUITE = [
    EvalCase(
        id=f"g1_tote_approach_seed_{seed}",
        inputs="Reach above then outside the tote handle, with both measured wrists settled at each endpoint and no arm contact. This does not test insertion, a grasp, or operator controls.",
        environment=ReachEnvironment(seed=seed),
        grade=grade_reach,
        tags=frozenset({"g1", "three_point", "approach", "near_handle", f"seed_{seed}"}),
        timeout_s=60.0,
    )
    for seed in (0, 1, 2)
]

SUITE += [
    EvalCase(
        id=f"g1_tote_opposed_overhead_seed_{seed}",
        inputs="Raise the hands before approaching the table, then reach and lower to opposite end handles from above. Both wrists and the prescribed torso must settle. No closure, lift or operator controls are tested.",
        environment=ReachEnvironment(seed=seed, scenario="opposed_overhead"),
        grade=grade_reach,
        tags=frozenset({"g1", "three_point", "approach", "opposed_overhead", f"seed_{seed}"}),
        timeout_s=90.0,
    )
    for seed in (0, 1, 2)
]
