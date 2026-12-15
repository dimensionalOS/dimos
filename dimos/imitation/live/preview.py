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

"""Pure OpenCV image cropping and JPEG preview rendering for Live Imitation."""

from __future__ import annotations

from collections.abc import Mapping, Sequence

import numpy as np
from numpy.typing import NDArray


def crop_and_resize(
    rgb: NDArray[np.uint8], crop: tuple[int, int, int] | None, out_size: int
) -> NDArray[np.uint8]:
    """Extract a square crop (or centered square) from ``rgb`` and resize to ``out_size``."""
    import cv2

    height, width = rgb.shape[:2]
    if crop is not None:
        crop_x, crop_y, size = crop
        size = max(1, min(size, height, width))
        start_x = max(0, min(crop_x, width - size))
        start_y = max(0, min(crop_y, height - size))
        patch = rgb[start_y : start_y + size, start_x : start_x + size]
    else:
        side = min(height, width)
        start_x = (width - side) // 2
        start_y = (height - side) // 2
        patch = rgb[start_y : start_y + side, start_x : start_x + side]
    resized = cv2.resize(patch, (out_size, out_size), interpolation=cv2.INTER_AREA)
    return np.asarray(resized, dtype=np.uint8)


def render_setup_preview_jpeg(
    cameras: Sequence[str],
    raw_frames: Mapping[str, NDArray[np.uint8]],
    crops: Mapping[str, tuple[int, int, int]],
    selected_camera: str = "",
    size: int = 384,
) -> bytes:
    """Render full uncropped camera views with live square crop boxes overlaid as JPEG bytes."""
    import cv2

    target_h = max(128, min(int(size), 720))
    tiles: list[NDArray[np.uint8]] = []
    for cam in cameras:
        frame = raw_frames.get(cam)
        is_sel = cam == selected_camera
        if frame is None:
            tile = np.zeros((target_h, int(target_h * 4 / 3), 3), dtype=np.uint8)
            cv2.putText(
                tile,
                f"{cam}: waiting...",
                (16, target_h // 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (140, 140, 140),
                2,
            )
        else:
            height, width = frame.shape[:2]
            cur = crops.get(cam)
            if cur is None:
                side = min(height, width)
                crop_x, crop_y, crop_size = (width - side) // 2, (height - side) // 2, side
            else:
                crop_x, crop_y, crop_size = cur
            bgr = np.asarray(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR), dtype=np.uint8)
            dimmed = (bgr.astype(np.float32) * 0.45).astype(np.uint8)
            dimmed[crop_y : crop_y + crop_size, crop_x : crop_x + crop_size] = bgr[
                crop_y : crop_y + crop_size, crop_x : crop_x + crop_size
            ]
            box_col = (0, 255, 255) if is_sel else (180, 180, 80)
            cv2.rectangle(
                dimmed, (crop_x, crop_y), (crop_x + crop_size, crop_y + crop_size), box_col, 3
            )
            scale = target_h / float(height)
            tile = np.asarray(
                cv2.resize(dimmed, (round(width * scale), target_h), interpolation=cv2.INTER_AREA),
                dtype=np.uint8,
            )
            label = f"{cam} [SELECTED]" if is_sel else cam
            cv2.putText(tile, label, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, box_col, 2)
        tiles.append(tile)
    if not tiles:
        return b""
    canvas = np.hstack(tiles)
    ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return bytes(buf.tobytes()) if ok else b""


def render_preview_jpeg(
    cameras: Sequence[str],
    raw_frames: Mapping[str, NDArray[np.uint8]],
    crops: Mapping[str, tuple[int, int, int]],
    overlay_frames: Mapping[str, NDArray[np.uint8]],
    size: int = 384,
) -> bytes:
    """Render side-by-side cropped policy views (with optional 50% replay overlay) as JPEG bytes."""
    import cv2

    side = max(64, min(int(size), 720))
    tiles: list[NDArray[np.uint8]] = []
    for cam in cameras:
        frame = raw_frames.get(cam)
        if frame is None:
            tile = np.zeros((side, side, 3), dtype=np.uint8)
            cv2.putText(
                tile,
                f"{cam}: waiting...",
                (16, side // 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (140, 140, 140),
                2,
            )
        else:
            crop = crops.get(cam)
            rgb = crop_and_resize(frame, crop, side)
            ov_raw = overlay_frames.get(cam)
            label = cam
            if ov_raw is not None:
                ov_rgb = crop_and_resize(ov_raw, crop, side)
                rgb = np.asarray(cv2.addWeighted(rgb, 0.5, ov_rgb, 0.5, 0.0), dtype=np.uint8)
                label = f"{cam} (replay overlay)"
            tile = np.asarray(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), dtype=np.uint8)
            cv2.putText(tile, label, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
        tiles.append(tile)
    if not tiles:
        return b""
    canvas = np.hstack(tiles)
    ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return bytes(buf.tobytes()) if ok else b""
