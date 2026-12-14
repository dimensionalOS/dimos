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

"""SAM 3 inference with Hugging Face transformers (newer than dimOS pins)."""

from typing import Any

import numpy as np
from numpy.typing import NDArray
from PIL import Image
import torch
from transformers import Sam3Model, Sam3Processor

from dimos.models.segmentation.prompted import Segment


class Segmenter:
    """One loaded SAM 3 checkpoint."""

    def __init__(self, model_path: str, device: str | None = None) -> None:
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.dtype = torch.bfloat16 if self.device.startswith("cuda") else torch.float32
        self.processor = Sam3Processor.from_pretrained(model_path)
        self.model = (
            Sam3Model.from_pretrained(model_path, torch_dtype=self.dtype).to(self.device).eval()
        )

    @torch.inference_mode()
    def segment(
        self,
        image: NDArray[np.uint8],
        text: str | None,
        boxes: list[list[float]] | None,
        threshold: float,
        mask_threshold: float,
    ) -> list[Segment]:
        kwargs: dict[str, Any] = {"images": Image.fromarray(image), "return_tensors": "pt"}
        if text:
            kwargs["text"] = text
        if boxes:
            kwargs["input_boxes"] = [boxes]
            kwargs["input_boxes_labels"] = [[1] * len(boxes)]
        inputs = self.processor(**kwargs).to(self.device)
        if "pixel_values" in inputs:
            inputs["pixel_values"] = inputs["pixel_values"].to(self.dtype)
        outputs = self.model(**inputs)
        result = self.processor.post_process_instance_segmentation(
            outputs,
            threshold=threshold,
            mask_threshold=mask_threshold,
            target_sizes=inputs.get("original_sizes").tolist(),
        )[0]
        masks = result["masks"].cpu().numpy().astype(bool)
        scores = result["scores"].float().cpu().numpy()
        found = result["boxes"].float().cpu().numpy()
        return [
            Segment(mask, float(score), (float(x0), float(y0), float(x1), float(y1)))
            for mask, score, (x0, y0, x1, y1) in zip(masks, scores, found, strict=True)
        ]
