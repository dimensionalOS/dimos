# Copyright 2025-2026 Dimensional Inc.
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

"""The vector that the vector stores keep and return. Importing it does not load torch."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING

import numpy as np

from dimos.types.timestamped import Timestamped

if TYPE_CHECKING:
    import torch


class Embedding(Timestamped):
    """Base class for embeddings with vector data.

    Supports both torch.Tensor (for GPU-accelerated comparisons) and np.ndarray.
    Embeddings are kept as torch.Tensor on device by default for efficiency.
    """

    vector: torch.Tensor | np.ndarray

    def __init__(self, vector: torch.Tensor | np.ndarray, timestamp: float | None = None) -> None:
        self.vector = vector
        if timestamp:
            self.timestamp = timestamp
        else:
            self.timestamp = time.time()

    def __matmul__(self, other: Embedding) -> float:
        """Compute cosine similarity via @ operator."""
        if isinstance(self.vector, np.ndarray):
            return float(self.vector @ other.to_numpy())
        result = self.vector @ other.to_torch(self.vector.device)
        return result.item()

    def to_numpy(self) -> np.ndarray:
        """Convert to numpy array (moves to CPU if needed)."""
        if isinstance(self.vector, np.ndarray):
            return self.vector
        return self.vector.detach().cpu().numpy()

    def to_torch(self, device: str | torch.device | None = None) -> torch.Tensor:
        """Convert to torch tensor on specified device."""
        # Not at the top of the file: core runs without torch, and only a caller
        # that has it asks for a tensor.
        import torch

        if isinstance(self.vector, np.ndarray):
            tensor = torch.from_numpy(self.vector)
            return tensor.to(device) if device else tensor

        if device is not None and self.vector.device != torch.device(device):
            return self.vector.to(device)
        return self.vector
