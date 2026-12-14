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

"""CPU-capable YOLO-E mask refinement for externally supplied boxes."""

from __future__ import annotations

from dataclasses import replace
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.detection.detectors.ultralytics_utils import detections_from_results
from dimos.perception.detection.detectors.yoloe import Yoloe2DDetector, YoloePromptMode
from dimos.perception.detection.type.detection2d.bbox import Detection2DBBox, box_iou
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
from dimos.perception.detection.type.detection2d.seg import Detection2DSeg
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class YoloeVisualPromptDetector(Protocol):
    """Subset of YOLO-E used for box-prompted mask refinement."""

    def set_prompts(
        self,
        text: list[str] | None = None,
        bboxes: NDArray[np.float64] | None = None,
    ) -> None: ...

    def predict_image(self, image: Image) -> ImageDetections2D: ...

    def stop(self) -> None: ...


class _YoloeVisualPromptSegmentationDetector(Yoloe2DDetector):
    """YOLO-E box prompting pinned to its mask-capable predictor."""

    def predict_image(self, image: Image) -> ImageDetections2D:
        # Not at the top of the file: Ultralytics is optional (the yolo extra).
        from ultralytics.models.yolo.yoloe import YOLOEVPSegPredictor

        # Ultralytics 8.4 defaults visual prompts to its detection predictor,
        # even for segmentation checkpoints. That predictor cannot postprocess
        # the segmentation head's tuple output.
        if self._visual_prompts is None:
            raise RuntimeError("YOLO-E segmentation requires visual box prompts")
        with self._lock:
            results = self.model.predict(
                source=image.to_opencv(),
                device=self.device,
                conf=self.conf,
                iou=0.6,
                verbose=False,
                visual_prompts=self._visual_prompts,  # type: ignore[arg-type]
                predictor=YOLOEVPSegPredictor,
            )
        detections = detections_from_results(image, results)
        return self._apply_filters(image, detections)


class YoloeBoxSegmenter:
    """Turn external box detections into masks using YOLO-E visual prompts."""

    def __init__(
        self,
        confidence: float = 0.05,
        detector: YoloeVisualPromptDetector | None = None,
    ) -> None:
        self._detector = detector or _YoloeVisualPromptSegmentationDetector(
            model_name="yoloe-11s-seg.pt",
            prompt_mode=YoloePromptMode.PROMPT,
            max_area_ratio=None,
            conf=confidence,
        )

    def segment(
        self, detections: ImageDetections2D[Detection2DBBox]
    ) -> ImageDetections2D[Detection2DSeg]:
        """Refine every input box into one mask while preserving its metadata."""
        if not detections:
            return ImageDetections2D(detections.image, [])

        boxes = np.asarray([detection.bbox for detection in detections], dtype=np.float64)
        self._detector.set_prompts(bboxes=boxes)
        candidates = self._detector.predict_image(detections.image)

        masks_by_prompt: dict[int, list[Detection2DSeg]] = {}
        for candidate in candidates:
            if isinstance(candidate, Detection2DSeg):
                masks_by_prompt.setdefault(candidate.class_id, []).append(candidate)

        segmented: list[Detection2DSeg] = []
        for prompt_id, detection in enumerate(detections):
            matches = masks_by_prompt.get(prompt_id, [])
            if not matches:
                continue
            mask = max(
                matches,
                key=lambda candidate: box_iou(detection.bbox, candidate.bbox),
            )
            segmented.append(
                replace(
                    mask,
                    track_id=detection.track_id,
                    class_id=detection.class_id,
                    confidence=detection.confidence,
                    name=detection.name,
                    ts=detection.ts,
                    image=detection.image,
                )
            )

        if len(segmented) != len(detections):
            logger.warning(
                "YOLO-E did not produce a mask for every box",
                boxes=len(detections),
                masks=len(segmented),
            )
        return ImageDetections2D(detections.image, segmented)

    def stop(self) -> None:
        """Release the underlying YOLO-E predictor."""
        self._detector.stop()
