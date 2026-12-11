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

"""Checkpoint sensitivity, isolated from runtime root guards and Point-LIO.

Use root_with_pose for Mocap; SuperOdom additionally tests one second without
root translation/velocity. Both dense and three-point references are supported.
Shared first 100 frames, then 50 mm translation bias, a one-second 50 mm drift,
0.1 rad heading bias, a 0.3 m/0.1 rad world-frame reset, or one-second dropout.
All three seeds and existing dense fidelity gates are declared before scoring.
Passing does not qualify runtime fallback, estimator accuracy or operator input.
"""

from dimos.evals.environments.g1_tracking import RootErrorConfig, TrackingEnvironment, grade_dense
from dimos.evals.types import EvalCase

ERRORS = (
    RootErrorConfig(),
    RootErrorConfig(kind="bias"),
    RootErrorConfig(kind="drift"),
    RootErrorConfig(kind="heading"),
    RootErrorConfig(kind="relocalization", translation_m=(0.3, 0.0, 0.0)),
    RootErrorConfig(kind="dropout"),
)

SUITE = [
    EvalCase(
        id=f"g1_root_{error.kind}_seed_{seed}",
        inputs="Track the same pinned motion with the declared root measurement error. Keep physical state and reference unchanged; score measured motion. This bypasses runtime guards to characterize the checkpoint, not to qualify a live fallback.",
        environment=TrackingEnvironment(seed=seed, root_error=error),
        grade=grade_dense,
        tags=frozenset({"g1", "root_error", error.kind, f"seed_{seed}"})
        | (frozenset({"root_with_pose"}) if error.kind != "dropout" else frozenset()),
        timeout_s=60.0,
    )
    for seed in (0, 1, 2)
    for error in ERRORS
]
