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

"""Represent learned G1 PD commands within declared command-field bounds."""

from typing import TypeVar

import numpy as np
from numpy.typing import NDArray

_Scalar = TypeVar("_Scalar", np.float32, np.float64)


def posture_ramp(
    start: NDArray[_Scalar], goal: NDArray[_Scalar], elapsed: float, duration: float
) -> tuple[NDArray[_Scalar], bool]:
    """SONIC initialization from measured joints, independent of tracker inputs."""
    alpha = 1.0 if duration <= 0.0 else min(1.0, max(0.0, elapsed / duration))
    return start + alpha * (goal - start), alpha >= 1.0
