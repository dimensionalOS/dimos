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

"""The SAM 3 module's implementation, loaded only in the isolated process."""

from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

from dimos.core.core import rpc
from dimos.models.segmentation.prompted import Segment
from dimos.models.segmentation.sam3 import Sam3Error, Sam3Segmentation, Sam3SegmentationConfig
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from sam3_runtime.backend import Segmenter

logger = setup_logger()


def _create_backend(config: Sam3SegmentationConfig) -> Segmenter:
    # The intentional first-use boundary for torch and transformers: the runtime starts
    # (and its tests run) without importing them.
    from sam3_runtime.backend import Segmenter

    return Segmenter(config.model_path, config.device)


class Sam3SegmentationRuntime(Sam3Segmentation):
    """Serves ``segment`` beside the model, which ``start`` loads."""

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._backend: Segmenter | None = None
        # RPCs arrive on a thread pool; one inference at a time keeps GPU memory bounded.
        self._inference = threading.Lock()

    @rpc
    def start(self) -> None:
        super().start()
        if self._backend is not None:
            return
        started = time.monotonic()
        try:
            self._backend = _create_backend(self.config)
        except Exception as exc:
            raise Sam3Error(
                f"failed to load SAM 3 from {self.config.model_path!r}: {type(exc).__name__}: {exc}"
            ) from exc
        logger.info(
            "SAM 3 loaded",
            model=self.config.model_path,
            device=self._backend.device,
            load_s=round(time.monotonic() - started, 1),
        )

    @rpc
    def stop(self) -> None:
        self._backend = None
        super().stop()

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
        backend = self._backend
        if backend is None:
            raise Sam3Error("SAM 3 has not been started")
        pixels = np.ascontiguousarray(image, dtype=np.uint8)
        if pixels.ndim != 3 or pixels.shape[2] != 3:
            raise ValueError(f"image must be RGB with shape (H, W, 3), not {pixels.shape}")
        prompt_boxes = [[float(value) for value in box] for box in boxes] if boxes else None
        if prompt_boxes and any(len(box) != 4 for box in prompt_boxes):
            raise ValueError("each box must be [x0, y0, x1, y1] in pixels")
        if not text and not prompt_boxes:
            raise ValueError("segment needs a text prompt, boxes or both")
        with self._inference:
            try:
                segments = backend.segment(
                    pixels,
                    text or None,
                    prompt_boxes,
                    self.config.threshold if threshold is None else threshold,
                    self.config.mask_threshold if mask_threshold is None else mask_threshold,
                )
            except Exception as exc:
                raise Sam3Error(f"SAM 3 inference failed: {type(exc).__name__}: {exc}") from exc
        return sorted(segments, key=lambda segment: -segment.score)
