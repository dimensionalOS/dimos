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

"""Sample practice configurations based on rolling per-configuration success."""

from __future__ import annotations

from collections import deque

import numpy as np
from numpy.typing import NDArray


class SuccessGuidedSampler:
    """Success Guided Sampling, https://arxiv.org/abs/2610.12465, §3.2.

    Each index names a reset configuration. Feed back one Boolean per completed
    rollout. The caller owns the split, success criterion and random stream.
    Defaults are the paper's manipulation settings. Unvisited configurations
    start at the target success rate.
    """

    def __init__(
        self,
        size: int,
        *,
        history: int = 100,
        target: float = 0.5,
        concentration: float = 1.0,
        temperature: float = 2.0,
        epsilon: float = 1e-4,
    ) -> None:
        self._outcomes: list[deque[bool]] = [deque(maxlen=history) for _ in range(size)]
        self.target = target
        self.concentration = concentration
        self.temperature = temperature
        self.epsilon = epsilon

    def observe(self, index: int, success: bool) -> None:
        self._outcomes[index].append(success)

    def probabilities(self) -> NDArray[np.float64]:
        p = np.array([sum(v) / len(v) if v else self.target for v in self._outcomes])
        weight = (p + self.epsilon) ** (self.concentration * self.target) * (
            1 - p + self.epsilon
        ) ** (self.concentration * (1 - self.target))
        logits = np.log(weight + self.epsilon) / self.temperature
        mass: NDArray[np.float64] = np.exp(logits - logits.max())
        mass /= mass.sum()
        return mass

    def sample(self, rng: np.random.Generator, count: int) -> NDArray[np.int64]:
        p = self.probabilities()
        return rng.choice(len(p), size=count, p=p)
