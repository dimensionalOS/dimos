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

"""Spatial feedback on a matched Sim2 camera and rectified source photograph."""

from __future__ import annotations

from collections.abc import Mapping
import json
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

from dimos.perception.survey.calibration import DepthSet as DepthSet
from dimos.perception.survey.depth import compare_depth

if TYPE_CHECKING:
    import cv2
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")


def write_rgb(path: Path, image: NDArray[np.uint8]) -> None:
    if not cv2.imwrite(str(path), image[:, :, ::-1]):
        raise OSError(f"Cannot write {path}")


def inspect_view(
    photo: NDArray[np.uint8],
    rgb: NDArray[np.uint8],
    rendered: NDArray[np.float32],
    valid: NDArray[np.bool_],
    reference: NDArray[np.float32] | None,
    tolerance_m: float,
) -> tuple[NDArray[np.uint8], dict[str, Any]]:
    """Mark discontinuities and rank a local RGB discrepancy, including missing geometry."""
    hit = (rendered > 0) & np.isfinite(rendered)
    z = np.where(hit, rendered, 0).astype(np.float32)
    kernel = np.ones((3, 3), np.uint8)
    edge = valid & (cv2.dilate(z, kernel) - cv2.erode(z, kernel) > np.maximum(0.025, 0.02 * z))
    overlay = photo.copy()
    error = cv2.absdiff(photo, rgb).mean(axis=2)
    h, w = valid.shape
    size = max(1, min(w, h) // 6)
    best = (-1.0, 0, 0)
    for y in range(0, h - size + 1, max(size // 2, 1)):
        for x in range(0, w - size + 1, max(size // 2, 1)):
            block = np.s_[y : y + size, x : x + size]
            subset = valid[block]
            if subset.mean() >= 0.75:
                best = max(best, (float(error[block][subset].mean()), x, y))
    score, x, y = best
    result: dict[str, Any] = {}
    if score >= 0:
        result["region"] = dict(rgb_mae=score, xywh=[x, y, size, size])
    if reference is not None:
        measured = valid & np.isfinite(reference) & (reference > 0)
        paired = measured & hit
        result.update(
            reference_pixels=int(measured.sum()), paired_fraction=float(paired.sum() / valid.sum())
        )
        if paired.any():
            stats = compare_depth(reference, rendered, valid, tolerance_m=tolerance_m)
            result["depth"] = stats.model_dump()
            delta = rendered - reference
            for mask, color in (
                (paired & (delta < -tolerance_m), (255, 95, 24)),
                (paired & (delta > tolerance_m), (151, 64, 255)),
                (measured & ~hit, (255, 208, 0)),
            ):
                overlay[mask] = (photo[mask] * 0.35 + np.array(color) * 0.65).astype(np.uint8)
        else:
            result["depth_status"] = "no jointly valid rays"
            overlay[measured] = (255, 208, 0)
    overlay[edge] = (0, 245, 242)
    overlay[~valid] = 0
    return overlay, result


def review_index(output: Path, report: Mapping[str, Any]) -> None:
    """Static local HTML, including a full-resolution split view for each frame."""
    data = json.dumps(report, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    page = Path(__file__).with_name("camera_review.html").read_text()
    (output / "index.html").write_text(page.replace("{{REPORT}}", data))
