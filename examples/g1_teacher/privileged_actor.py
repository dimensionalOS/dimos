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

"""NumPy inference for a privileged simulation policy learned with SuperMimic."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray


@dataclass(frozen=True)
class PrivilegedActor:
    """Two affine layers with tanh. Input is the same scaled state as in replay."""

    hidden: NDArray[np.float32]
    hidden_bias: NDArray[np.float32]
    output: NDArray[np.float32]
    output_bias: NDArray[np.float32]

    @classmethod
    def load(cls, path: Path) -> PrivilegedActor:
        with np.load(path) as arrays:
            return cls(**arrays)

    def __call__(self, state: NDArray[np.float32]) -> NDArray[np.float32]:
        x = np.tanh(np.asarray(state, dtype=np.float32) @ self.hidden + self.hidden_bias)
        action: NDArray[np.float32] = np.tanh(x @ self.output + self.output_bias)
        return action
