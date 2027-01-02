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

import numpy as np

from dimos.navigation.gsc_pgo.benchmark import overshoots, timing


def test_scaling_recovers_each_inputs_exponent() -> None:
    rng = np.random.default_rng(0)
    rows = []
    for _ in range(400):
        points, keyframes = rng.uniform(1e3, 1e5), rng.uniform(10, 5000)
        seconds = 1e-6 * points**1.0 * keyframes**2.0 * np.exp(rng.normal(0, 0.05))
        rows.append((seconds, {"points": points, "keyframes": keyframes}))
    fit = timing.scaling(rows)
    assert abs(fit["points"][0] - 1.0) < 3 * fit["points"][1] + 1e-3
    assert abs(fit["keyframes"][0] - 2.0) < 3 * fit["keyframes"][1] + 1e-3


def test_overshoot_summary_counts_stages_and_ranks_by_wait() -> None:
    def record(stage: str, wait: float) -> dict:
        return {"stage": stage, "wait_s": wait, "measured_s": 1.0, "spanned_s": 0.5}

    report = overshoots.summary(
        [record("solve", 0.1), record("fast_match", 2.0), record("solve", 0.5)], worst=2
    )
    assert report["per_stage"] == {"solve": 2, "fast_match": 1}
    assert [entry["wait_s"] for entry in report["worst"]] == [2.0, 0.5]
