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

"""Offboard object naming for the graph. RGB alone cannot name objects."""

from __future__ import annotations

from typing import Protocol

import numpy as np

from dimos.agents.graph.observation import GraphDetection
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_MAX_AREA_RATIO = 0.45
_ONEFORMER = "shi-labs/oneformer_coco_swin_large"
_THING_SCORE = 0.45


class GraphSegmenter(Protocol):
    """Offboard labeler. Live graph ingest calls this on each named-object pass."""

    def detect(self, image: Image) -> list[GraphDetection]:
        """Return labeled 2D objects in the camera image."""


def complete_detections(
    image: Image | None,
    detections: list[GraphDetection],
    segmenter: GraphSegmenter | None,
) -> list[GraphDetection]:
    """Keep caller detections, otherwise name objects from RGB when a segmenter exists."""
    if detections:
        return detections
    if image is None or segmenter is None:
        return []
    return segmenter.detect(image)


class OneFormerSegmenter:
    """Minimal offboard panoptic pass. Loads the cached ScanNet-era COCO model."""

    def __init__(self) -> None:
        self._bundle: tuple[object, object, dict[int, str], set[str]] | None = None

    def detect(self, image: Image) -> list[GraphDetection]:
        processor, model, id2label, things = self._load()
        rgb = _as_rgb(image)
        import torch

        device = next(model.parameters()).device  # type: ignore[union-attr]
        pixels = np.asarray(rgb, dtype=np.uint8)
        inputs = processor(images=pixels, task_inputs=["panoptic"], return_tensors="pt")  # type: ignore[operator]
        inputs = {
            key: value.to(device) if hasattr(value, "to") else value
            for key, value in inputs.items()
        }
        with (
            torch.inference_mode(),
            torch.autocast(device.type, dtype=torch.float16, enabled=device.type == "cuda"),
        ):
            prediction = model(**inputs)  # type: ignore[operator]
        result = processor.post_process_panoptic_segmentation(  # type: ignore[union-attr]
            prediction,
            target_sizes=[(pixels.shape[0], pixels.shape[1])],
            threshold=_THING_SCORE,
        )[0]
        canvas = np.asarray(result["segmentation"].cpu())
        image_area = float(canvas.shape[0] * canvas.shape[1])
        detections: list[GraphDetection] = []
        for info in result["segments_info"]:
            label = id2label[int(info["label_id"])]
            if label not in things:
                continue
            region = canvas == int(info["id"])
            area = int(np.count_nonzero(region))
            if area <= 0 or (image_area > 0 and area / image_area > _MAX_AREA_RATIO):
                continue
            ys, xs = np.nonzero(region)
            detections.append(
                GraphDetection(
                    label=label,
                    kind="object",
                    uv=(int(np.median(xs)), int(np.median(ys))),
                    bbox=(int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())),
                )
            )
        return detections

    def _load(self) -> tuple[object, object, dict[int, str], set[str]]:
        if self._bundle is not None:
            return self._bundle
        import torch
        from transformers import OneFormerForUniversalSegmentation, OneFormerProcessor

        processor = OneFormerProcessor.from_pretrained(_ONEFORMER)
        model = OneFormerForUniversalSegmentation.from_pretrained(
            _ONEFORMER,
            torch_dtype=torch.float16 if torch.cuda.is_available() else torch.float32,
        ).eval()
        if torch.cuda.is_available():
            model = model.cuda()
        meta = processor.image_processor.metadata
        id2label = {int(key): str(value) for key, value in meta.items() if str(key).isdigit()}
        things = {id2label[int(item)] for item in meta["thing_ids"]}
        logger.info("graph offboard segmenter loaded %s", _ONEFORMER)
        self._bundle = (processor, model, id2label, things)
        return self._bundle


def load_default_segmenter() -> GraphSegmenter | None:
    """Return the offboard OneFormer segmenter, or None when it cannot start."""
    try:
        import torch  # noqa: F401
        from transformers import OneFormerForUniversalSegmentation  # noqa: F401
    except ImportError:
        logger.warning(
            "graph live path has no object namer: install torch and transformers "
            "for offboard OneFormer, or supply object detections"
        )
        return None
    return OneFormerSegmenter()


def _as_rgb(image: Image) -> np.ndarray:
    rgb = image.to_rgb().data
    return np.asarray(rgb)
