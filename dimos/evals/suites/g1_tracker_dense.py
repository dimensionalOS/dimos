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

"""Matched dense imitation; three predetermined seeds on the apartment/Dex plant."""

from dimos.evals.environments.g1_tracking import TrackingEnvironment, grade_dense
from dimos.evals.types import EvalCase

SUITE = [
    EvalCase(
        id=f"g1_large_box_seed_{seed}",
        inputs="Track the pinned large-box robot motion with the declared initial state, gains and history. This does not claim tote grasping or operator acceptance.",
        environment=TrackingEnvironment(seed=seed),
        grade=grade_dense,
        tags=frozenset({"g1", "dense", "fidelity"}),
        timeout_s=60.0,
    )
    for seed in (0, 1, 2)
]
