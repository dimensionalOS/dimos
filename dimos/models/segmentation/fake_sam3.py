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

"""A stand-in for SAM 3 in tests: it finds the pixels of the colour a prompt names."""

from __future__ import annotations

import math

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.models.segmentation.prompted import Segment


class FakeSam3SegmentationConfig(ModuleConfig):
    """What the fake finds.

    Attributes:
        colors: The RGB colour of each prompt word; a prompt uses the first word it contains.
        tolerance: Largest per-channel difference from that colour a pixel may have.
        score: The score of every segment found.
    """

    colors: dict[str, tuple[int, int, int]] = Field(default_factory=dict)
    tolerance: int = 40
    score: float = 0.9


class FakeSam3Segmentation(Module):
    """Satisfies ``PromptedSegmentationSpec`` without a model: blueprints swap it in for tests.

    A prompt yields at most one segment, every pixel of its colour (inside ``boxes``, if
    given). A prompt naming no configured colour finds nothing.
    """

    config: FakeSam3SegmentationConfig

    @rpc
    def segment(
        self,
        image: NDArray[np.uint8],
        text: str | None = None,
        *,
        boxes: list[list[float]] | None = None,
        threshold: float | None = None,
        mask_threshold: float | None = None,
    ) -> list[Segment]:
        """Every pixel of the colour ``text`` names, as one segment."""
        prompt = (text or "").lower()
        color = next(
            (rgb for word, rgb in self.config.colors.items() if word.lower() in prompt), None
        )
        if color is None or self.config.score < (threshold or 0.0):
            return []
        pixels = np.asarray(image, dtype=np.int16)
        mask = np.all(
            np.abs(pixels - np.asarray(color, dtype=np.int16)) <= self.config.tolerance, axis=-1
        )
        if boxes:
            inside = np.zeros_like(mask)
            for x0, y0, x1, y1 in boxes:
                ys = slice(max(int(y0), 0), math.ceil(y1) + 1)
                xs = slice(max(int(x0), 0), math.ceil(x1) + 1)
                inside[ys, xs] = True
            mask &= inside
        rows, cols = np.nonzero(mask)
        if rows.size == 0:
            return []
        box = (float(cols.min()), float(rows.min()), float(cols.max()), float(rows.max()))
        return [Segment(mask, self.config.score, box)]
