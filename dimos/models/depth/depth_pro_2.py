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

"""Apple's Depth Pro 2 (metric monocular depth) as an isolated Python module.

The model runs in ``native/python/depth_pro_2``, its own uv project, because its package
needs a newer huggingface-hub than dimOS's transformers takes. Its weights are licensed for
non-commercial research only (Apple's ``apple-amlr`` licence); they download from Apple on
first start (H+ 3.6 GB, L 1.3 GB).

Each picture is straightened to a pinhole with its calibration first and the depth mapped
back onto its own pixels, with the calibrated focal length given to the model, as Depth Pro
2 asks for a calibrated camera: its depth is then metric without a scale fit. One module
serves any number of cameras through :class:`~dimos.models.depth.spec.MonocularDepthSpec`
(``estimate``), one picture at a time.
"""

from __future__ import annotations

from typing import Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.core.core import rpc
from dimos.experimental.isolated_python.module import (
    IsolatedPythonModule,
    IsolatedPythonModuleConfig,
)
from dimos.protocol.rpc.spec import DEFAULT_RPC_TIMEOUTS


class DepthPro2Error(RuntimeError):
    """Depth Pro 2 could not load or run."""


class DepthPro2Config(IsolatedPythonModuleConfig):
    """Depth Pro 2 settings.

    Attributes:
        model: The size: ``depthpro2-h`` (H+, the sharpest; about 5 GB of GPU memory at
            1280x720), ``-l``, ``-b`` or ``-s``.
        device: Torch device; ``None`` picks CUDA when it is available.
        max_canvas_scale: How much larger than the picture a straightened wide-angle picture
            may be, to keep its edges.
    """

    model: Literal["depthpro2-h", "depthpro2-l", "depthpro2-b", "depthpro2-s"] = "depthpro2-h"
    device: str | None = None
    max_canvas_scale: float = Field(default=1.5, ge=1.0, le=3.0)
    # The weights download in start (DEFAULT_RPC_TIMEOUTS gives it 20 minutes); a picture
    # takes about a second on a laptop GPU and far longer on a CPU.
    rpc_timeouts: dict[str, float] = Field(
        default_factory=lambda: {**DEFAULT_RPC_TIMEOUTS, "estimate": 300.0}
    )


class DepthPro2(IsolatedPythonModule):
    """Depth Pro 2 metric depth, run in its own Python environment."""

    project_dir = "native/python/depth_pro_2"
    implementation = "depth_pro_2_runtime.runtime:DepthPro2Runtime"
    config: DepthPro2Config

    @rpc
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
        """
        raise NotImplementedError
