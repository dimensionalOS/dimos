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

"""Challenge the frozen tote artifact; do not aggregate with heldout acceptance."""

from dimos.evals.environments.g1_tote import grade_tote_workflow
from dimos.evals.environments.g1_tote_sensitivity import ToteSensitivityEnvironment
from dimos.evals.types import EvalCase

SUITE = [
    EvalCase(
        id=f"tote_sensitivity_mass_{mass}_friction_{friction}",
        inputs="Run the frozen candidate unchanged under an explicitly assumed mass/friction challenge.",
        environment=ToteSensitivityEnvironment(seed=0, mass_factor=mass, grip_friction=friction),
        grade=grade_tote_workflow,
        tags=frozenset({"g1", "tote", "sensitivity", "post_selection"}),
        timeout_s=120,
    )
    for mass, friction in ((1.0, 0.5), (1.0, 0.2), (1.5, 1.0), (2.0, 1.0), (1.5, 0.5))
]
