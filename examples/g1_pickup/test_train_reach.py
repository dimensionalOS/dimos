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
from train_reach import fit_alignment, fit_approach, fit_placement


def test_separated_approach_outcomes_and_independent_arms() -> None:
    scores = fit_approach(
        [dict(distance=0.52, transfer=0.38, stepped=step, lifted=1 - step) for step in (0, 1)]
    )
    np.testing.assert_allclose(scores[-1], [1, 0])
    rows = [
        dict(tip=[0.0, tip, 0.0], paddle_y=(hand + 1) * tip + 0.002, hand=hand)
        for tip in (-0.01, 0.01)
        for hand in (0, 1)
    ]
    np.testing.assert_allclose(fit_alignment(rows), [[-1, -0.002], [-2, -0.002]])


def test_reflected_placement_learns_after_release_without_outlier_pull() -> None:
    rows = [
        dict(hand=h, pocket=[x, y, 0.0], error=[dx, (2 * h - 1) * 0.005])
        for h in (0, 1)
        for x in (-0.04, 0.04)
        for y in (0.0, 0.08 * (2 * h - 1))
        for dx in (0.007, 0.007, 0.13)
    ]
    np.testing.assert_allclose(fit_placement(rows), np.tile([-0.007, -0.005], (2, 2, 1)))
