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

"""SAM 3 as localize stages: a text-prompted detector that keeps its masks, and a box segmenter.

Registered in ``dimos.perception.localize.dandetect`` as detector ``sam3`` and segmenter
``sam3``. Both run on a :class:`PromptedSegmentationSpec` module ref, the blueprint's
``Sam3Segmentation`` (or ``FakeSam3Segmentation`` in tests), which localize hands them.

Detector ``sam3`` returns ``Detection2DSeg`` masks with its boxes, so it needs no segmenter
(``segmenter="none"`` keeps them; segmenter ``sam3`` passes them through too).
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

from dimos.models.segmentation.sam3 import Sam3Error
from dimos.perception.detection.type.detection2d.bbox import box_iou
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
from dimos.perception.detection.type.detection2d.seg import Detection2DSeg
from dimos.protocol.rpc.rpc_utils import RemoteError

if TYPE_CHECKING:
    from dimos.models.segmentation.prompted import PromptedSegmentationSpec, Segment
    from dimos.msgs.sensor_msgs.Image import Image
    from dimos.perception.detection.type.detection2d.bbox import Detection2DBBox


class _Sam3Stage:
    """A localize stage on a SAM 3 module ref."""

    def __init__(self, segmentation: PromptedSegmentationSpec) -> None:
        self._segmentation = segmentation

    def _segment(
        self,
        rgb: NDArray[np.uint8],
        text: str | None,
        *,
        boxes: Sequence[Sequence[float]] | None = None,
        threshold: float | None = None,
        mask_threshold: float | None = None,
    ) -> list[Segment]:
        try:
            return self._segmentation.segment(
                rgb,
                text,
                boxes=[[float(value) for value in box] for box in boxes] if boxes else None,
                threshold=threshold,
                mask_threshold=mask_threshold,
            )
        except RemoteError as error:
            # Custom exceptions cross RPC as RemoteError, whose text carries the remote
            # traceback. Keep the message; the traceback stays on __cause__.
            raise Sam3Error(*error.args) from error

    def stop(self) -> None:
        """The module ref belongs to the blueprint, which stops it."""


def _rgb(image: Image) -> NDArray[np.uint8]:
    return np.ascontiguousarray(image.to_rgb().as_numpy(), dtype=np.uint8)


def _detection(
    segment: Segment, image: Image, track_id: int, class_id: int, name: str, confidence: float
) -> Detection2DSeg:
    x0, y0, x1, y1 = (float(v) for v in segment.box)
    return Detection2DSeg(
        bbox=(x0, y0, x1, y1),
        track_id=track_id,
        class_id=class_id,
        confidence=float(confidence),
        name=name,
        ts=image.ts,
        image=image,
        mask=np.asarray(segment.mask, dtype=bool).astype(np.uint8) * 255,
    )


class Sam3Detector(_Sam3Stage):
    """SAM 3 as a localize detector: one text-prompted pass per query, masks kept.

    Args:
        segmentation: The SAM 3 module ref.
        mask_threshold: Mask pixel probability cut-off; None uses the module's config.
    """

    def __init__(
        self, segmentation: PromptedSegmentationSpec, *, mask_threshold: float | None = None
    ) -> None:
        super().__init__(segmentation)
        self._mask_threshold = mask_threshold

    def query_masks(
        self,
        image: Image,
        queries: list[str],
        threshold: float,
        boxes: list[list[float]] | None = None,
    ) -> ImageDetections2D[Detection2DSeg]:
        """Every instance of each query scoring at least ``threshold``, as masks.

        Each detection's ``class_id`` is its query's index; ``boxes`` (pixels) limit SAM 3
        to instances like the ones inside them.
        """
        rgb = _rgb(image)
        detections: list[Detection2DSeg] = []
        for j, query in enumerate(queries):
            for segment in self._segment(
                rgb, query, boxes=boxes, threshold=threshold, mask_threshold=self._mask_threshold
            ):
                if segment.score < threshold or not np.any(segment.mask):
                    continue
                detection = _detection(segment, image, len(detections), j, query, segment.score)
                if detection.is_valid():
                    detections.append(detection)
        return ImageDetections2D(image, detections)

    def query_score_rows(
        self, image: Image, queries: list[str], threshold: float
    ) -> tuple[NDArray[np.float32], NDArray[np.float32]]:
        """Pixel boxes of every instance found, and their ``(n_boxes, n_queries)`` scores.

        An instance scores only for the query that found it.
        """
        detections = self.query_masks(image, queries, threshold)
        boxes = np.array([det.bbox for det in detections], dtype=np.float32).reshape(-1, 4)
        scores = np.zeros((len(detections), len(queries)), dtype=np.float32)
        for row, det in enumerate(detections):
            scores[row, det.class_id] = det.confidence
        return boxes, scores


class Sam3BoxSegmenter(_Sam3Stage):
    """SAM 3 as a localize segmenter: each box, prompted with its label, to its mask.

    Detections that already carry a mask (detector ``sam3``) pass through unchanged. A box
    SAM 3 finds no instance for is dropped.

    Args:
        segmentation: The SAM 3 module ref.
        threshold: Least instance score for a box's mask.
    """

    def __init__(self, segmentation: PromptedSegmentationSpec, *, threshold: float = 0.0) -> None:
        super().__init__(segmentation)
        self._threshold = threshold

    def segment(self, detections: ImageDetections2D[Any]) -> ImageDetections2D[Any]:
        image = detections.image
        rgb: NDArray[np.uint8] | None = None
        segmented: list[Detection2DBBox] = []
        for det in detections:
            if isinstance(det, Detection2DSeg):
                segmented.append(det)
                continue
            rgb = _rgb(image) if rgb is None else rgb
            found = self._segment(
                rgb, det.name or None, boxes=[det.bbox], threshold=self._threshold
            )
            best = max(found, key=lambda s: box_iou(s.box, det.bbox), default=None)
            if best is None or box_iou(best.box, det.bbox) <= 0.0:
                continue
            segmented.append(
                _detection(best, image, det.track_id, det.class_id, det.name, det.confidence)
            )
        return ImageDetections2D(image, segmented)
