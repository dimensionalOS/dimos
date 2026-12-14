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

"""Monocular depth as a module: the contract, without a model.

``DepthPro2`` (``depth_pro_2.py``) implements it with Apple's Depth Pro 2. Another module
takes it as a :class:`MonocularDepthSpec` attribute, which the blueprint fills in, and asks
for the depth of the pictures it needs, when it needs them: a model too slow for every frame
still gives the depth of the exact picture being measured.
"""

from __future__ import annotations

from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from dimos.spec.utils import Spec


class MonocularDepthSpec(Spec, Protocol):
    def estimate(
        self,
        image: NDArray[np.uint8],
        K: list[float],
        D: list[float] | None = None,
        distortion_model: str = "plumb_bob",
    ) -> NDArray[np.float32]:
        """The depth of every pixel of an RGB picture, in metres along the optical axis.

        Args:
            image: RGB pixels, ``(H, W, 3)``.
            K: The camera's 3x3 intrinsics, row-major (``CameraInfo.K``).
            D: Its lens distortion (``CameraInfo.D``); None or zeros for a pinhole.
            distortion_model: ``plumb_bob``, ``rational_polynomial`` or ``equidistant``.

        Returns:
            ``(H, W)`` float32 metres aligned to ``image``; 0 where the model has none.
        """
        ...
