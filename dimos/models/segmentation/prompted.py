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

"""Text- and box-prompted segmentation as a module: the contract, without a model.

``Sam3Segmentation`` (``sam3.py``) implements it with SAM 3, ``FakeSam3Segmentation``
(``fake_sam3.py``) without a model for tests. Another module takes either as a
:class:`PromptedSegmentationSpec` attribute, which the blueprint fills in.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from dimos.spec.utils import Spec


@dataclass
class Segment:
    """One instance a prompt found.

    Attributes:
        mask: Pixels of the instance, the image's height by width.
        score: Instance confidence in [0, 1].
        box: ``(x0, y0, x1, y1)`` in pixels.
    """

    mask: NDArray[np.bool_]
    score: float
    box: tuple[float, float, float, float]

    @property
    def area(self) -> int:
        return int(self.mask.sum())


class PromptedSegmentationSpec(Spec, Protocol):
    def segment(
        self,
        image: NDArray[np.uint8],
        text: str | None = None,
        *,
        boxes: list[list[float]] | None = None,
        threshold: float | None = None,
        mask_threshold: float | None = None,
    ) -> list[Segment]:
        """Every instance of ``text`` (and/or inside ``boxes``) in an RGB image, best first.

        Args:
            image: RGB pixels, ``(H, W, 3)``.
            text: A noun phrase, e.g. ``"white bowl"``.
            boxes: ``[[x0, y0, x1, y1], ...]`` in pixels around the instances wanted.
            threshold: Least instance score; ``None`` uses the module's config.
            mask_threshold: Mask pixel probability cut-off; ``None`` uses the module's config.
        """
        ...
