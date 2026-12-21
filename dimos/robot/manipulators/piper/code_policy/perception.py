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

"""Visual perception primitives for Code-as-Policy bin search and tennis ball retrieval."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import math
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray

from dimos.robot.manipulators.piper.code_policy.calibration_data import (
    PiperHCalibration,
    fk_T,
)

UInt8Image = NDArray[np.uint8]


@dataclass(frozen=True)
class BinDetection:
    """2D detection of the grey storage bin cavity."""

    bbox_xywh: tuple[int, int, int, int]
    center_uv: tuple[float, float]
    area_px: float
    contour: NDArray[np.int32]
    interior_mask: UInt8Image


@dataclass(frozen=True)
class TennisBallDetection:
    """2D detection and occlusion assessment of the yellow-green tennis ball."""

    center_uv: tuple[float, float]
    bbox_xywh: tuple[int, int, int, int]
    area_px: float
    equiv_diameter_px: float
    circularity: float
    confidence: float
    adjacent_cloth_ratio: float
    occluder_offset_uv: tuple[float, float] | None


@dataclass(frozen=True)
class ClothCandidate:
    """Graspable dark cloth region inside the bin."""

    grasp_uv: tuple[float, float]
    centroid_uv: tuple[float, float]
    grasp_yaw_rad: float
    area_px: float
    covers_ball: bool
    distance_to_ball_px: float | None


@dataclass(frozen=True)
class PerceptionSummary:
    """Structured perception output for a single camera frame."""

    view_name: str
    bin_det: BinDetection | None
    ball_det: TennisBallDetection | None
    cloth_candidates: list[ClothCandidate]

    def to_dict(self) -> dict[str, Any]:
        return {
            "view_name": self.view_name,
            "bin": None
            if self.bin_det is None
            else {
                "bbox_xywh": list(self.bin_det.bbox_xywh),
                "center_uv": [
                    round(self.bin_det.center_uv[0], 1),
                    round(self.bin_det.center_uv[1], 1),
                ],
                "area_px": round(self.bin_det.area_px, 1),
            },
            "tennis_ball": None
            if self.ball_det is None
            else {
                "center_uv": [
                    round(self.ball_det.center_uv[0], 1),
                    round(self.ball_det.center_uv[1], 1),
                ],
                "bbox_xywh": list(self.ball_det.bbox_xywh),
                "area_px": round(self.ball_det.area_px, 1),
                "equiv_diameter_px": round(self.ball_det.equiv_diameter_px, 1),
                "circularity": round(self.ball_det.circularity, 3),
                "confidence": round(self.ball_det.confidence, 3),
                "adjacent_cloth_ratio": round(self.ball_det.adjacent_cloth_ratio, 3),
                "occluder_offset_uv": None
                if self.ball_det.occluder_offset_uv is None
                else [
                    round(self.ball_det.occluder_offset_uv[0], 1),
                    round(self.ball_det.occluder_offset_uv[1], 1),
                ],
            },
            "cloth_candidates": [
                {
                    "grasp_uv": [round(c.grasp_uv[0], 1), round(c.grasp_uv[1], 1)],
                    "centroid_uv": [round(c.centroid_uv[0], 1), round(c.centroid_uv[1], 1)],
                    "grasp_yaw_deg": round(math.degrees(c.grasp_yaw_rad), 1),
                    "area_px": round(c.area_px, 1),
                    "covers_ball": c.covers_ball,
                    "distance_to_ball_px": None
                    if c.distance_to_ball_px is None
                    else round(c.distance_to_ball_px, 1),
                }
                for c in self.cloth_candidates
            ],
        }


def build_wrist_gripper_exclusion_mask(height: int, width: int) -> UInt8Image:
    """Return uint8 mask (255=valid scene, 0=occluded by wrist gripper jaws)."""
    mask = np.full((height, width), 255, dtype=np.uint8)
    left_jaw = np.array(
        [
            [0, int(height * 0.62)],
            [int(width * 0.40), int(height * 0.68)],
            [int(width * 0.36), height - 1],
            [0, height - 1],
        ],
        dtype=np.int32,
    )
    right_jaw = np.array(
        [
            [width - 1, int(height * 0.62)],
            [int(width * 0.84), int(height * 0.68)],
            [int(width * 0.86), height - 1],
            [width - 1, height - 1],
        ],
        dtype=np.int32,
    )
    cv2.fillConvexPoly(mask, left_jaw, 0)
    cv2.fillConvexPoly(mask, right_jaw, 0)
    return mask


def build_fixed_tabletop_roi_mask(height: int, width: int) -> UInt8Image:
    """Foreground tabletop ROI mask for oblique fixed cameras to exclude shelves/room background."""
    mask = np.zeros((height, width), dtype=np.uint8)
    x0, x1 = int(width * 0.20), int(width * 0.84)
    y0, y1 = int(height * 0.44), height
    mask[y0:y1, x0:x1] = 255
    return mask


def _dark_cloth_binary_mask(rgb: UInt8Image) -> UInt8Image:
    """Achromatic dark-fabric detector immune to low-intensity HSV saturation noise."""
    max_ch = np.max(rgb, axis=2).astype(np.int16)
    min_ch = np.min(rgb, axis=2).astype(np.int16)
    return ((max_ch < 48) & ((max_ch - min_ch) < 28)).astype(np.uint8) * 255


def workspace_mask_from_3d_bounds(
    image_shape: tuple[int, int],
    joints_6d: Sequence[float],
    calib: PiperHCalibration,
    x_bounds: tuple[float, float] = (0.145, 0.465),
    y_bounds: tuple[float, float] = (-0.235, 0.235),
    plane_height_m: float = 0.045,
) -> UInt8Image:
    """Build a 2D valid-pixel mask in the wrist camera from 3D base-frame (X, Y) bounds."""
    height, width = image_shape[:2]
    k_mat = calib.scaled_intrinsics(width, height)
    grid_step = 4
    us = np.arange(0, width, grid_step, dtype=np.float64)
    vs = np.arange(0, height, grid_step, dtype=np.float64)
    uu, vv = np.meshgrid(us, vs)
    pts = np.stack([uu.ravel(), vv.ravel()], axis=1).reshape(-1, 1, 2)
    norm_xy = cv2.undistortPoints(pts, k_mat, calib.dist_wrist[:4]).reshape(-1, 2)
    rays_cam = np.hstack([norm_xy, np.ones((len(norm_xy), 1), dtype=np.float64)])

    t_bw = fk_T(joints_6d) @ calib.T_flange_wrist
    origin = t_bw[:3, 3]
    dirs = (t_bw[:3, :3] @ rays_cam.T).T
    p_plane = calib.p_table + plane_height_m * calib.n_table
    num = float(np.dot(p_plane - origin, calib.n_table))
    den = dirs @ calib.n_table
    valid_ray = den < -1e-4
    scale = np.where(valid_ray, num / np.where(valid_ray, den, -1.0), -1.0)
    hits = origin[None, :] + scale[:, None] * dirs
    in_box = (
        valid_ray
        & (hits[:, 0] >= x_bounds[0])
        & (hits[:, 0] <= x_bounds[1])
        & (hits[:, 1] >= y_bounds[0])
        & (hits[:, 1] <= y_bounds[1])
    )
    coarse = (in_box.reshape(len(vs), len(us)).astype(np.uint8)) * 255
    full_mask = cv2.resize(coarse, (width, height), interpolation=cv2.INTER_NEAREST)
    jaw_mask = build_wrist_gripper_exclusion_mask(height, width)
    return cv2.bitwise_and(full_mask, jaw_mask)


def detect_bin_2d(
    rgb: UInt8Image,
    valid_mask: UInt8Image | None = None,
    is_wrist_view: bool = False,
) -> BinDetection | None:
    """Segment the dark/grey storage bin on the brighter wooden tabletop."""
    height, width = rgb.shape[:2]
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    max_ch = np.max(rgb, axis=2).astype(np.int16)
    min_ch = np.min(rgb, axis=2).astype(np.int16)
    # Neutral grey plastic bin walls (low chroma spread, medium-dark intensity) + dark cloth interior.
    grey_or_dark = ((max_ch < 135) & ((max_ch - min_ch) < 38)).astype(np.uint8) * 255
    # Include optic yellow-green ball pixels so a ball touching the inner wall remains inside the bin hull.
    ball_hue = (
        (hsv[:, :, 0] >= 29) & (hsv[:, :, 0] <= 58) & (hsv[:, :, 1] >= 95) & (hsv[:, :, 2] >= 42)
    ).astype(np.uint8) * 255
    combined = cv2.bitwise_or(grey_or_dark, ball_hue)

    if is_wrist_view:
        combined = cv2.bitwise_and(combined, build_wrist_gripper_exclusion_mask(height, width))
    elif valid_mask is None:
        combined = cv2.bitwise_and(combined, build_fixed_tabletop_roi_mask(height, width))

    if valid_mask is not None:
        combined = cv2.bitwise_and(combined, valid_mask)

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11))
    cleaned = cv2.morphologyEx(combined, cv2.MORPH_CLOSE, kernel, iterations=2)
    cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, kernel, iterations=1)

    contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = 0.025 * float(height * width)
    best_contour: NDArray[np.int32] | None = None
    best_score = -1.0
    img_cx, img_cy = 0.5 * width, 0.58 * height
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if area < min_area:
            continue
        hull = cv2.convexHull(cnt)
        moments = cv2.moments(hull)
        if moments["m00"] <= 1e-3:
            continue
        cx = float(moments["m10"] / moments["m00"])
        cy = float(moments["m01"] / moments["m00"])
        dist_penalty = math.hypot((cx - img_cx) / width, (cy - img_cy) / height)
        score = area * max(0.25, 1.15 - dist_penalty)
        if score > best_score:
            best_score = score
            best_contour = hull.astype(np.int32)

    if best_contour is None:
        return None

    x, y, w, h = cv2.boundingRect(best_contour)
    hull_mask = np.zeros((height, width), dtype=np.uint8)
    cv2.drawContours(hull_mask, [best_contour], -1, 255, thickness=cv2.FILLED)
    erode_px = max(6, int(min(w, h) * 0.065))
    erode_kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (erode_px * 2 + 1, erode_px * 2 + 1)
    )
    interior = cv2.erode(hull_mask, erode_kernel, iterations=1)
    if is_wrist_view:
        interior = cv2.bitwise_and(interior, build_wrist_gripper_exclusion_mask(height, width))
    if valid_mask is not None:
        interior = cv2.bitwise_and(interior, valid_mask)

    moments = cv2.moments(best_contour)
    cx = float(moments["m10"] / max(1.0, moments["m00"]))
    cy = float(moments["m01"] / max(1.0, moments["m00"]))
    return BinDetection(
        bbox_xywh=(int(x), int(y), int(w), int(h)),
        center_uv=(cx, cy),
        area_px=float(cv2.contourArea(best_contour)),
        contour=best_contour,
        interior_mask=interior,
    )


def detect_tennis_ball_2d(
    rgb: UInt8Image,
    search_mask: UInt8Image | None = None,
    is_wrist_view: bool = False,
) -> TennisBallDetection | None:
    """Detect optic yellow-green tennis ball (including partial occlusion by black fabric)."""
    height, width = rgb.shape[:2]
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    r_ch = rgb[:, :, 0].astype(np.int16)
    g_ch = rgb[:, :, 1].astype(np.int16)
    b_ch = rgb[:, :, 2].astype(np.int16)

    # Optic yellow-green chartreuse + overhead-lit dome fusion (validated per-component by chartreuse rim pixels).
    normal_chroma = (
        (hsv[:, :, 0] >= 28)
        & (hsv[:, :, 0] <= 62)
        & (hsv[:, :, 1] >= 75)
        & (hsv[:, :, 2] >= 38)
        & (g_ch >= (r_ch * 96) // 100)
        & ((g_ch - b_ch) >= 24)
    )
    soft_chartreuse = (
        (hsv[:, :, 0] >= 25)
        & (hsv[:, :, 0] <= 68)
        & (hsv[:, :, 2] >= 120)
        & (g_ch >= r_ch - 2)
        & ((g_ch - b_ch) >= 12)
    )
    dome_highlight = (
        (search_mask is not None) & (hsv[:, :, 2] >= 175) & (g_ch >= r_ch - 5) & (g_ch >= b_ch - 3)
    )
    chroma_seed = (normal_chroma | soft_chartreuse).astype(np.uint8) * 255
    candidate_union = (normal_chroma | soft_chartreuse | dome_highlight).astype(np.uint8) * 255
    # Keep only connected components that actually contain true yellow-green chartreuse pixels.
    n_cc, cc_labels = cv2.connectedComponents(candidate_union, connectivity=8)
    color_mask = np.zeros((height, width), dtype=np.uint8)
    for cc_id in range(1, n_cc):
        comp = cc_labels == cc_id
        if int(np.count_nonzero(comp & (chroma_seed > 0))) >= 45:
            color_mask[comp] = 255

    if is_wrist_view:
        color_mask = cv2.bitwise_and(color_mask, build_wrist_gripper_exclusion_mask(height, width))
    elif search_mask is None:
        color_mask = cv2.bitwise_and(color_mask, build_fixed_tabletop_roi_mask(height, width))

    if search_mask is not None:
        color_mask = cv2.bitwise_and(color_mask, search_mask)

    k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    cleaned = cv2.morphologyEx(color_mask, cv2.MORPH_OPEN, k_open)
    cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, k_close)

    contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_px = max(25.0, float(height * width) * 0.00008)
    max_diam = 0.28 * float(width)
    dark_cloth_mask = _dark_cloth_binary_mask(rgb)

    best_det: TennisBallDetection | None = None
    best_score = -1.0
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if area < min_px:
            continue
        equiv_diam = 2.0 * math.sqrt(area / math.pi)
        if equiv_diam > max_diam:
            continue
        perimeter = max(1.0, float(cv2.arcLength(cnt, True)))
        circularity = min(1.0, (4.0 * math.pi * area) / (perimeter * perimeter))
        hull = cv2.convexHull(cnt)
        hull_area = max(1.0, float(cv2.contourArea(hull)))
        solidity = area / hull_area
        if solidity < 0.45:
            continue

        moments = cv2.moments(cnt)
        if moments["m00"] <= 1e-3:
            continue
        cx = float(moments["m10"] / moments["m00"])
        cy = float(moments["m01"] / moments["m00"])
        x, y, w, h = cv2.boundingRect(cnt)

        ring_outer = np.zeros((height, width), dtype=np.uint8)
        ring_inner = np.zeros((height, width), dtype=np.uint8)
        rad_in = max(6, int(equiv_diam * 0.52))
        rad_out = max(rad_in + 10, int(equiv_diam * 1.20))
        c_pt = (round(cx), round(cy))
        cv2.circle(ring_outer, c_pt, rad_out, 1, thickness=cv2.FILLED)
        cv2.circle(ring_inner, c_pt, rad_in, 1, thickness=cv2.FILLED)
        ring = (ring_outer > 0) & (ring_inner == 0)
        if search_mask is not None:
            ring &= search_mask > 0
        ring_count = int(np.count_nonzero(ring))
        cloth_in_ring = ring & (dark_cloth_mask > 0)
        cloth_count = int(np.count_nonzero(cloth_in_ring))
        adj_cloth_ratio = float(cloth_count) / float(max(1, ring_count))

        occluder_offset: tuple[float, float] | None = None
        if cloth_count >= 15:
            ys, xs = np.nonzero(cloth_in_ring)
            dx = float(np.mean(xs) - cx)
            dy = float(np.mean(ys) - cy)
            occluder_offset = (dx, dy)

        blob_mask = np.zeros((height, width), dtype=np.uint8)
        cv2.drawContours(blob_mask, [cnt], -1, 255, thickness=cv2.FILLED)
        mean_g_excess = float(np.mean((g_ch - b_ch)[blob_mask > 0]))
        chroma_bonus = min(1.0, mean_g_excess / 75.0)
        confidence = min(1.0, 0.45 * circularity + 0.30 * solidity + 0.25 * chroma_bonus)
        score = area * (0.5 + 0.5 * confidence)
        if score > best_score:
            best_score = score
            best_det = TennisBallDetection(
                center_uv=(cx, cy),
                bbox_xywh=(int(x), int(y), int(w), int(h)),
                area_px=area,
                equiv_diameter_px=equiv_diam,
                circularity=circularity,
                confidence=confidence,
                adjacent_cloth_ratio=adj_cloth_ratio,
                occluder_offset_uv=occluder_offset,
            )
    return best_det


def detect_occluding_cloth_2d(
    rgb: UInt8Image,
    search_mask: UInt8Image | None = None,
    ball_det: TennisBallDetection | None = None,
    is_wrist_view: bool = False,
) -> list[ClothCandidate]:
    """Detect graspable dark cloth masses inside the bin, prioritizing cloth occluding the tennis ball."""
    height, width = rgb.shape[:2]
    cloth_mask = _dark_cloth_binary_mask(rgb)

    if is_wrist_view:
        cloth_mask = cv2.bitwise_and(cloth_mask, build_wrist_gripper_exclusion_mask(height, width))
    elif search_mask is None:
        cloth_mask = cv2.bitwise_and(cloth_mask, build_fixed_tabletop_roi_mask(height, width))

    if search_mask is not None:
        cloth_mask = cv2.bitwise_and(cloth_mask, search_mask)

    excl_r = 0
    if ball_det is not None:
        bx, by = round(ball_det.center_uv[0]), round(ball_det.center_uv[1])
        excl_r = max(10, int(ball_det.equiv_diameter_px * 0.55) + 6)
        cv2.circle(cloth_mask, (bx, by), excl_r, 0, thickness=cv2.FILLED)

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    cleaned = cv2.morphologyEx(cloth_mask, cv2.MORPH_OPEN, kernel)
    cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel)

    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(cleaned, connectivity=8)
    min_area = max(300.0, float(height * width) * 0.0020)
    candidates: list[ClothCandidate] = []

    for label_id in range(1, num_labels):
        area = float(stats[label_id, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        comp_mask = (labels == label_id).astype(np.uint8) * 255
        dist_map = cv2.distanceTransform(comp_mask, cv2.DIST_L2, 5)
        cx, cy = float(centroids[label_id][0]), float(centroids[label_id][1])

        covers_ball = False
        dist_to_ball: float | None = None
        if ball_det is not None:
            bx_f, by_f = ball_det.center_uv
            ys_all, xs_all = np.nonzero(comp_mask > 0)
            min_pix_dist = float(np.min(np.hypot(xs_all - bx_f, ys_all - by_f)))
            dist_to_ball = max(0.0, min_pix_dist - float(excl_r))
            covers_ball = dist_to_ball <= max(35.0, ball_det.equiv_diameter_px * 0.85)

        if covers_ball and ball_det is not None:
            ys, xs = np.nonzero(dist_map >= max(8.0, float(np.max(dist_map)) * 0.42))
            if len(xs) > 0:
                d_ball = np.hypot(xs - ball_det.center_uv[0], ys - ball_det.center_uv[1])
                target_d = max(55.0, ball_det.equiv_diameter_px * 1.25)
                scores = dist_map[ys, xs] - 0.18 * np.abs(d_ball - target_d)
                best_idx = int(np.argmax(scores))
                gu, gv = float(xs[best_idx]), float(ys[best_idx])
            else:
                _, _, _, max_loc = cv2.minMaxLoc(dist_map)
                gu, gv = float(max_loc[0]), float(max_loc[1])
        else:
            _, _, _, max_loc = cv2.minMaxLoc(dist_map)
            gu, gv = float(max_loc[0]), float(max_loc[1])

        contours, _ = cv2.findContours(comp_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        grasp_yaw = 0.0
        if contours:
            rect = cv2.minAreaRect(contours[0])
            (_, _), (rw, rh), angle_deg = rect
            fold_axis_rad = math.radians(angle_deg if rw >= rh else angle_deg + 90.0)
            grasp_yaw = ((fold_axis_rad + math.pi) % math.pi) - 0.5 * math.pi

        candidates.append(
            ClothCandidate(
                grasp_uv=(gu, gv),
                centroid_uv=(cx, cy),
                grasp_yaw_rad=grasp_yaw,
                area_px=area,
                covers_ball=covers_ball,
                distance_to_ball_px=dist_to_ball,
            )
        )

    candidates.sort(
        key=lambda c: (
            1 if c.covers_ball else 0,
            -(c.distance_to_ball_px if c.distance_to_ball_px is not None else 1e6) * 0.1
            + c.area_px * 1e-3,
        ),
        reverse=True,
    )
    return candidates


def analyze_camera_frame(
    rgb: UInt8Image,
    view_name: str,
    valid_mask: UInt8Image | None = None,
    is_wrist_view: bool = False,
    extra_note: str = "",
) -> tuple[PerceptionSummary, UInt8Image]:
    """Run bin + tennis-ball + occluding-cloth perception and return (summary, annotated_rgb)."""
    bin_det = detect_bin_2d(rgb, valid_mask=valid_mask, is_wrist_view=is_wrist_view)
    search_mask = bin_det.interior_mask if bin_det is not None else valid_mask
    ball_det = detect_tennis_ball_2d(rgb, search_mask=search_mask, is_wrist_view=is_wrist_view)
    cloths = detect_occluding_cloth_2d(
        rgb,
        search_mask=search_mask,
        ball_det=ball_det,
        is_wrist_view=is_wrist_view,
    )
    summary = PerceptionSummary(
        view_name=view_name,
        bin_det=bin_det,
        ball_det=ball_det,
        cloth_candidates=cloths,
    )

    canvas = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if bin_det is not None:
        cv2.drawContours(canvas, [bin_det.contour], -1, (255, 190, 40), 2)
        bx, by, _, _ = bin_det.bbox_xywh
        cv2.putText(
            canvas,
            "BIN ROI",
            (bx + 6, max(24, by - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 190, 40),
            2,
        )

    for idx, cloth in enumerate(cloths[:3]):
        cu, cv_i = round(cloth.grasp_uv[0]), round(cloth.grasp_uv[1])
        color = (60, 140, 255) if cloth.covers_ball else (180, 120, 255)
        cv2.circle(canvas, (cu, cv_i), 9, color, 2)
        dx = round(32.0 * math.cos(cloth.grasp_yaw_rad))
        dy = round(32.0 * math.sin(cloth.grasp_yaw_rad))
        cv2.line(canvas, (cu - dx, cv_i - dy), (cu + dx, cv_i + dy), color, 2)
        tag = f"CLOTH#{idx}{'(OCCLUDING)' if cloth.covers_ball else ''}"
        cv2.putText(
            canvas,
            tag,
            (cu + 12, cv_i - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
        )

    if ball_det is not None:
        u_i, v_i = round(ball_det.center_uv[0]), round(ball_det.center_uv[1])
        rad = max(10, round(ball_det.equiv_diameter_px * 0.5))
        cv2.circle(canvas, (u_i, v_i), rad, (0, 255, 80), 3)
        cv2.drawMarker(canvas, (u_i, v_i), (0, 255, 255), cv2.MARKER_CROSS, 18, 2)
        label = (
            f"TENNIS BALL ({u_i},{v_i}) d={ball_det.equiv_diameter_px:.0f}px "
            f"occ={ball_det.adjacent_cloth_ratio:.2f}"
        )
        cv2.putText(
            canvas,
            label,
            (max(10, u_i - 90), max(28, v_i - rad - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (0, 255, 80),
            2,
        )

    hud = f"[{view_name}] ball={'YES' if ball_det else 'NO'} cloths={len(cloths)}"
    if extra_note:
        hud = f"{hud} | {extra_note}"
    cv2.rectangle(
        canvas,
        (0, 0),
        (min(canvas.shape[1], 920), 36),
        (20, 20, 20),
        thickness=cv2.FILLED,
    )
    cv2.putText(canvas, hud, (12, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (240, 240, 240), 2)
    return summary, cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
