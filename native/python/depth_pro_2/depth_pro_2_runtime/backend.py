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

"""Depth Pro 2 inference with Apple's ``depth_pro_2`` package."""

from __future__ import annotations

import os

# Two picture sizes (the head's and the wrist's) take turns; fragmenting the allocator's
# blocks would run a laptop GPU out of memory beside SAM 3.
os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")

from depth_pro_2 import create_model_and_transforms
import numpy as np
from numpy.typing import NDArray
import torch


class Estimator:
    """One loaded Depth Pro 2 model."""

    def __init__(self, model: str, device: str | None = None) -> None:
        self.model, self.transform = create_model_and_transforms(model, device=device)
        self.device = str(next(self.model.parameters()).device)

    @torch.inference_mode()
    def depth(self, image: NDArray[np.uint8], fx: float) -> NDArray[np.float32]:
        """Metres along the optical axis, per pixel of a pinhole RGB picture with focal
        length ``fx`` (pixels)."""
        result = self.model.infer(self.transform(image), f_px=float(fx))["depth"]
        height, width = image.shape[:2]
        return result.float().cpu().numpy().reshape(height, width)  # type: ignore[no-any-return]
