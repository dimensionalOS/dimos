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

"""Code-as-Policy perception and polarity-aware insertion primitives for Piper cable-to-fixture assembly."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import math
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from dimos.robot.manipulators.piper.code_policy.calibration_data import (
    DATASET_HOME_JOINTS,
    PIPER_H_Q_HI,
    PIPER_H_Q_LO,
    PiperHCalibration,
    fk_T,
    inv_T,
    pose6_to_T,
)
from dimos.robot.manipulators.piper.code_policy.hardware import GRIPPER_OPEN_M
from dimos.robot.manipulators.piper.code_policy.perception import (
    build_wrist_gripper_exclusion_mask,
    workspace_mask_from_3d_bounds,
)
from dimos.robot.manipulators.piper.code_policy.runtime import PiperCodePolicyEnv

UInt8Image = NDArray[np.uint8]
FloatArray = NDArray[np.float64]


@dataclass(frozen=True)
class ConnectorEndDetection:
    """2D/3D detection, gender, plug axis, and roll/polarity state of one cable connector."""

    end_id: str  # "left_end" or "right_end" or "free_end"
    gender: str  # "male_plug" (stepped inner nose) or "female_shroud" (outer shroud)
    center_uv: tuple[float, float]
    rear_grasp_uv: tuple[float, float]
    tip_uv: tuple[float, float]
    bbox_xywh: tuple[int, int, int, int]
    length_mm: float
    cross_width_mm: float
    roll_state: str  # "upright_latch_up" (wide ~17.5mm base on table) or "on_side" (~11-15mm narrow edge)
    plug_yaw_rad: float  # horizontal base-frame angle of mating direction v_plug (atan2(vy, vx))
    center_xyz_m: tuple[float, float, float]
    rear_grasp_xyz_m: tuple[float, float, float]

    def to_dict(self) -> dict[str, Any]:
        return {
            "end_id": self.end_id,
            "gender": self.gender,
            "center_uv": [round(self.center_uv[0], 1), round(self.center_uv[1], 1)],
            "rear_grasp_uv": [round(self.rear_grasp_uv[0], 1), round(self.rear_grasp_uv[1], 1)],
            "tip_uv": [round(self.tip_uv[0], 1), round(self.tip_uv[1], 1)],
            "bbox_xywh": list(self.bbox_xywh),
            "length_mm": round(self.length_mm, 1),
            "cross_width_mm": round(self.cross_width_mm, 1),
            "roll_state": self.roll_state,
            "plug_yaw_deg": round(math.degrees(self.plug_yaw_rad), 1),
            "center_xyz_m": [round(v, 4) for v in self.center_xyz_m],
            "rear_grasp_xyz_m": [round(v, 4) for v in self.rear_grasp_xyz_m],
        }


@dataclass(frozen=True)
class FixtureSocketDetection:
    """2D/3D detection of one polarized socket inside the 3D-printed fixture."""

    socket_id: str  # "left_socket" or "right_socket"
    accepts_gender: str  # "male_plug" or "female_shroud"
    center_uv: tuple[float, float]
    bbox_xywh: tuple[int, int, int, int]
    mouth_xyz_m: tuple[float, float, float]

    def to_dict(self) -> dict[str, Any]:
        return {
            "socket_id": self.socket_id,
            "accepts_gender": self.accepts_gender,
            "center_uv": [round(self.center_uv[0], 1), round(self.center_uv[1], 1)],
            "bbox_xywh": list(self.bbox_xywh),
            "mouth_xyz_m": [round(v, 4) for v in self.mouth_xyz_m],
        }


def solve_ik_multiseed(
    T_des: FloatArray,
    q_seed: Sequence[float] | FloatArray,
    pos_tol_m: float = 0.0025,
    rot_tol_deg: float = 3.0,
) -> FloatArray | None:
    """Multi-seed bounded nonlinear least-squares IK maximizing joint-limit margin."""
    p_des = np.asarray(T_des[:3, 3], dtype=np.float64)
    r_des = np.asarray(T_des[:3, :3], dtype=np.float64)

    def residual(q: FloatArray) -> FloatArray:
        cur = fk_T(q)
        dp = (cur[:3, 3] - p_des) * 12.0
        dr = Rotation.from_matrix(r_des.T @ cur[:3, :3]).as_rotvec()
        return np.concatenate([dp, dr])

    seeds: list[FloatArray] = [
        np.asarray(q_seed[:6], dtype=np.float64),
        np.asarray(DATASET_HOME_JOINTS, dtype=np.float64),
        np.array([0.0, 1.50, -0.60, 0.0, -0.60, 0.0], dtype=np.float64),
        np.array([0.30, 1.65, -0.75, 1.20, -0.80, 0.80], dtype=np.float64),
        np.array([-0.30, 1.65, -0.75, -1.20, -0.80, -0.80], dtype=np.float64),
        np.array([0.40, 2.00, -0.75, -1.40, 1.15, 1.10], dtype=np.float64),
        np.array([-0.40, 2.00, -0.75, 1.40, 1.15, -1.10], dtype=np.float64),
    ]

    best_q: FloatArray | None = None
    best_score = -1e9
    q_ref = np.asarray(q_seed[:6], dtype=np.float64)
    for raw_seed in seeds:
        q0 = np.clip(raw_seed, PIPER_H_Q_LO + 0.01, PIPER_H_Q_HI - 0.01)
        sol = least_squares(
            residual,
            q0,
            bounds=(PIPER_H_Q_LO, PIPER_H_Q_HI),
            ftol=1e-7,
            xtol=1e-7,
            max_nfev=120,
        )
        t_sol = fk_T(sol.x)
        pos_err = float(np.linalg.norm(t_sol[:3, 3] - p_des))
        rot_err_deg = math.degrees(
            float(np.linalg.norm(Rotation.from_matrix(r_des.T @ t_sol[:3, :3]).as_rotvec()))
        )
        if pos_err <= pos_tol_m and rot_err_deg <= rot_tol_deg:
            min_margin = float(np.min(np.minimum(sol.x - PIPER_H_Q_LO, PIPER_H_Q_HI - sol.x)))
            jump = float(np.linalg.norm(sol.x - q_ref))
            score = min_margin * 2.0 - jump * 0.12 - pos_err * 50.0
            if score > best_score:
                best_score = score
                best_q = np.asarray(sol.x, dtype=np.float64)
    return best_q


def detect_brown_fixture_and_sockets_2d(
    rgb: UInt8Image,
    is_wrist_view: bool = True,
) -> tuple[tuple[int, int, int, int] | None, list[tuple[tuple[float, float], tuple[int, int, int, int]]]]:
    """Detect the 3D-printed brown fixture bbox and its left/right black PCB socket cutouts."""
    h, w = rgb.shape[:2]
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    r_ch = rgb[:, :, 0].astype(np.int16)
    g_ch = rgb[:, :, 1].astype(np.int16)
    b_ch = rgb[:, :, 2].astype(np.int16)

    # Terracotta/brown 3D-printed fixture has warm hue (R - B > 38) and higher saturation than pale wood table.
    brown = (
        (hsv[:, :, 0] >= 3)
        & (hsv[:, :, 0] <= 20)
        & (hsv[:, :, 1] >= 78)
        & (hsv[:, :, 2] >= 55)
        & ((r_ch - b_ch) >= 35)
    ).astype(np.uint8) * 255
    if is_wrist_view:
        brown = cv2.bitwise_and(brown, build_wrist_gripper_exclusion_mask(h, w))

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))
    brown = cv2.morphologyEx(brown, cv2.MORPH_CLOSE, kernel, iterations=2)
    cnts, _ = cv2.findContours(brown, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None, []
    best = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(best) < 3500.0:
        return None, []

    fx, fy, fw, fh = cv2.boundingRect(best)
    fixture_bbox = (int(fx), int(fy), int(fw), int(fh))

    # Inside the front 68% of the fixture bbox (excluding rear wire exit), black/grey PCB sockets
    # have cool plastic chroma ((R - B) < 15, 22 <= B <= 170) distinct from warm brown walls and dark shadow floor.
    roi_mask = np.zeros((h, w), dtype=np.uint8)
    y_cut_start = max(0, fy + int(fh * 0.32))
    roi_mask[y_cut_start : min(h, fy + fh), max(0, fx) : min(w, fx + fw)] = 255
    if is_wrist_view:
        roi_mask = cv2.bitwise_and(roi_mask, build_wrist_gripper_exclusion_mask(h, w))

    sock_mask = (
        (roi_mask > 0)
        & ((r_ch - b_ch) < 15)
        & (b_ch >= 15)
        & (b_ch <= 175)
        & ((g_ch - r_ch) <= 12)
    ).astype(np.uint8) * 255
    sock_mask = cv2.morphologyEx(
        sock_mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    )
    sock_mask = cv2.morphologyEx(
        sock_mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
    )

    scnts_lr: list[tuple[tuple[float, float], tuple[int, int, int, int]]] = []
    mid_x = fx + fw // 2
    for x_lo, x_hi in ((fx, mid_x), (mid_x, fx + fw)):
        sub = np.zeros_like(sock_mask)
        sub[:, max(0, x_lo) : min(w, x_hi)] = sock_mask[:, max(0, x_lo) : min(w, x_hi)]
        sub_cnts, _ = cv2.findContours(sub, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid_sub = [
            c
            for c in sub_cnts
            if cv2.contourArea(c) >= 260.0
            and cv2.boundingRect(c)[2] >= 24
            and cv2.boundingRect(c)[3] >= 18
        ]
        if valid_sub:
            best_c = max(valid_sub, key=cv2.contourArea)
            sx, sy, sw, sh = cv2.boundingRect(best_c)
            moments = cv2.moments(best_c)
            if moments["m00"] > 1e-3:
                cx = float(moments["m10"] / moments["m00"])
                cy = float(moments["m01"] / moments["m00"])
                scnts_lr.append(((cx, cy), (int(sx), int(sy), int(sw), int(sh))))
    return fixture_bbox, scnts_lr


def detect_cable_connectors_wrist(
    rgb: UInt8Image,
    joints_6d: Sequence[float],
    calib: PiperHCalibration,
    x_bounds: tuple[float, float] = (0.165, 0.370),
    y_bounds: tuple[float, float] = (-0.175, 0.165),
) -> tuple[list[ConnectorEndDetection], UInt8Image]:
    """Detect cable sheath and polarized connector ends in a calibrated overhead wrist image."""
    h, w = rgb.shape[:2]
    valid = workspace_mask_from_3d_bounds(
        (h, w),
        joints_6d,
        calib,
        x_bounds=x_bounds,
        y_bounds=y_bounds,
        plane_height_m=0.008,
    )
    # Exclude bottom gripper palm bar as well as side jaws in wrist view.
    valid[int(h * 0.72) :, :] = 0

    # Exclude ONLY large white AprilTag paper sheets (area > 4000 px^2) so silver Teflon wire necks are preserved!
    r_ch = rgb[:, :, 0].astype(np.int16)
    g_ch = rgb[:, :, 1].astype(np.int16)
    b_ch = rgb[:, :, 2].astype(np.int16)
    raw_white = ((r_ch > 152) & (g_ch > 152) & (b_ch > 152)).astype(np.uint8) * 255
    paper_mask = np.zeros((h, w), dtype=np.uint8)
    w_cnts, _ = cv2.findContours(raw_white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for wc in w_cnts:
        if cv2.contourArea(wc) >= 1200.0:
            cv2.drawContours(paper_mask, [wc], -1, 255, thickness=cv2.FILLED)
    if np.any(paper_mask > 0):
        paper_dilated = cv2.dilate(
            paper_mask,
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (55, 55)),
            iterations=1,
        )
        valid = cv2.bitwise_and(valid, cv2.bitwise_not(paper_dilated))

    # Exclude brown fixture area as well.
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    brown = (
        (hsv[:, :, 0] >= 3)
        & (hsv[:, :, 0] <= 21)
        & (hsv[:, :, 1] >= 75)
        & ((r_ch - b_ch) >= 35)
    ).astype(np.uint8) * 255
    valid = cv2.bitwise_and(
        valid,
        cv2.bitwise_not(cv2.dilate(brown, np.ones((25, 25), dtype=np.uint8))),
    )

    # Wood tabletop has R >= 110; black cable sheath & XT30(2+2) connector housings have R < 100 and (R - B) <= 12.
    dark_cable_all = (
        (valid > 0)
        & (r_ch < 100)
        & ((r_ch - b_ch) <= 12)
    ).astype(np.uint8) * 255
    dark_cable_all = cv2.morphologyEx(
        dark_cable_all,
        cv2.MORPH_OPEN,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)),
    )
    dark_cable_all = cv2.morphologyEx(
        dark_cable_all,
        cv2.MORPH_CLOSE,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)),
    )

    # Bluish-silver Teflon wire neck pixels right between sheath and connector housing (B >= 125 and B - R >= 14).
    silver_wire_mask = ((valid > 0) & (b_ch >= 125) & ((b_ch - r_ch) >= 14)).astype(np.uint8) * 255

    # Compute local mm/px on tabletop below camera center.
    t_bw = fk_T(joints_6d) @ calib.T_flange_wrist
    t_wb = inv_T(t_bw)
    p_ref = calib.wrist_pixel_to_plane_3d((0.5 * w, 0.45 * h), joints_6d, 0.008, image_size=(w, h))
    depth_m = max(0.10, float((t_wb[:3, :3] @ p_ref + t_wb[:3, 3])[2]))
    mm_per_px = (depth_m / float(calib.K_wrist[0, 0])) * 1000.0

    # Because 4 silver Teflon wires (~6mm gap) separate each black XT30(2+2) housing from the black braided sheath,
    # connectors appear either as compact rectangular components (~20-34mm x 11-21mm) OR attached at sheath tips.
    cnts, _ = cv2.findContours(dark_cable_all, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    sheath_pts_list: list[NDArray[np.int32]] = []
    conn_blobs: list[NDArray[np.int32]] = []

    for c in cnts:
        area_mm2 = float(cv2.contourArea(c)) * (mm_per_px**2)
        if area_mm2 < 90.0:
            continue
        (_, _), (rw, rh), _ = cv2.minAreaRect(c)
        long_mm = max(rw, rh) * mm_per_px
        short_mm = min(rw, rh) * mm_per_px
        if long_mm >= 55.0:
            sheath_pts_list.append(c.reshape(-1, 2))
            # Check if a connector is fused onto an end of the sheath (thickness > 12.5mm near endpoints)
            comp_mask = np.zeros((h, w), dtype=np.uint8)
            cv2.drawContours(comp_mask, [c], -1, 255, thickness=cv2.FILLED)
            dist = cv2.distanceTransform(comp_mask, cv2.DIST_L2, 5)
            thick_thresh_px = max(13.0, 6.4 / mm_per_px)
            thick_core = (dist >= thick_thresh_px).astype(np.uint8) * 255
            if int(np.count_nonzero(thick_core)) > 25:
                thick_dil = cv2.dilate(
                    thick_core,
                    cv2.getStructuringElement(
                        cv2.MORPH_ELLIPSE,
                        (int(thick_thresh_px * 2.3) | 1, int(thick_thresh_px * 2.3) | 1),
                    ),
                )
                thick_reg = cv2.bitwise_and(comp_mask, thick_dil)
                tcnts, _ = cv2.findContours(thick_reg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                for tc in tcnts:
                    if float(cv2.contourArea(tc)) * (mm_per_px**2) >= 120.0:
                        conn_blobs.append(tc.reshape(-1, 2))
        elif 14.0 <= long_mm <= 44.0 and 8.5 <= short_mm <= 26.0:
            conn_blobs.append(c.reshape(-1, 2))

    all_sheath_xy = (
        np.vstack(sheath_pts_list).astype(np.float64)
        if sheath_pts_list
        else np.empty((0, 2), dtype=np.float64)
    )

    detections: list[ConnectorEndDetection] = []
    conn_blobs.sort(key=lambda pts: float(np.mean(pts[:, 0])))

    for idx, pts in enumerate(conn_blobs):
        cnt_f = pts.reshape(-1, 1, 2).astype(np.int32)
        bx, by, bw, bh = cv2.boundingRect(cnt_f)
        rect = cv2.minAreaRect(cnt_f)
        (rcx, rcy), (rw, rh), angle_deg = rect
        if rw >= rh:
            long_px, short_px = float(rw), float(rh)
            axis_rad = math.radians(angle_deg)
        else:
            long_px, short_px = float(rh), float(rw)
            axis_rad = math.radians(angle_deg + 90.0)

        # Determine true mating plug axis v_plug directly from the adjacent silver Teflon wire neck
        # (or nearest cable sheath endpoint), which is immune to nearly-square housing + latch nub aspect ratios!
        center_uv_arr = np.array([rcx, rcy], dtype=np.float64)
        wy, wx = np.nonzero(silver_wire_mask > 0)
        wire_pts = (
            np.column_stack([wx.astype(np.float64), wy.astype(np.float64)])
            if len(wx) > 0
            else np.empty((0, 2), dtype=np.float64)
        )
        near_wires = (
            wire_pts[
                (np.linalg.norm(wire_pts - center_uv_arr[None, :], axis=1) >= 0.30 * max(rw, rh))
                & (np.linalg.norm(wire_pts - center_uv_arr[None, :], axis=1) <= 1.45 * max(rw, rh))
            ]
            if len(wire_pts) > 0
            else np.empty((0, 2), dtype=np.float64)
        )
        if len(near_wires) >= 8:
            neck_uv = np.median(near_wires, axis=0)
            v_from_neck = center_uv_arr - neck_uv
            if float(np.linalg.norm(v_from_neck)) > 3.0:
                axis_uv = v_from_neck / float(np.linalg.norm(v_from_neck))
        elif len(all_sheath_xy) > 0:
            sheath_dists = np.linalg.norm(all_sheath_xy - center_uv_arr[None, :], axis=1)
            nearest_sheath = all_sheath_xy[np.argsort(sheath_dists)[: min(25, len(sheath_dists))]]
            v_from_sheath = center_uv_arr - np.mean(nearest_sheath, axis=0)
            if float(np.linalg.norm(v_from_sheath)) > 3.0:
                axis_uv = v_from_sheath / float(np.linalg.norm(v_from_sheath))

        perp_uv = np.array([-axis_uv[1], axis_uv[0]], dtype=np.float64)
        centered = pts.astype(np.float64) - center_uv_arr
        proj_along = centered @ axis_uv
        proj_perp = centered @ perp_uv
        long_px = max(10.0, float(np.percentile(proj_along, 98) - np.percentile(proj_along, 2)))
        # Measure shadow-free core plastic cross-width using darker pixels (R < 78) when available.
        r_vals = rgb[pts[:, 1], pts[:, 0], 0]
        core_sel = r_vals < 78
        pts_core = pts[core_sel] if int(np.count_nonzero(core_sel)) >= 40 else pts
        centered_core = pts_core.astype(np.float64) - center_uv_arr
        pa_core = centered_core @ axis_uv
        pp_core = centered_core @ perp_uv
        lo_a, hi_a = np.percentile(pa_core, [18, 82])
        spans = []
        for s_bin in np.linspace(lo_a, hi_a, 7):
            band = pp_core[np.abs(pa_core - s_bin) <= max(2.5, long_px * 0.12)]
            if len(band) >= 3:
                spans.append(float(np.percentile(band, 92) - np.percentile(band, 8)))
        core_width_px = float(np.median(spans)) if spans else short_px

        tip_uv_arr = np.array([rcx, rcy], dtype=np.float64) + 0.46 * long_px * axis_uv
        # Rear grasp point: ~5.5mm behind centroid toward wire exit so front ~19mm mating nose protrudes freely!
        rear_shift_px = min(0.24 * long_px, 5.5 / max(0.15, mm_per_px))
        rear_uv_arr = np.array([rcx, rcy], dtype=np.float64) - rear_shift_px * axis_uv

        p_center = calib.wrist_pixel_to_plane_3d((rcx, rcy), joints_6d, 0.008, image_size=(w, h))
        p_tip = calib.wrist_pixel_to_plane_3d(
            (float(tip_uv_arr[0]), float(tip_uv_arr[1])), joints_6d, 0.008, image_size=(w, h)
        )
        p_rear = calib.wrist_pixel_to_plane_3d(
            (float(rear_uv_arr[0]), float(rear_uv_arr[1])), joints_6d, 0.008, image_size=(w, h)
        )
        v_plug_xy = p_tip[:2] - p_center[:2]
        plug_yaw = math.atan2(float(v_plug_xy[1]), float(v_plug_xy[0]))

        length_mm = long_px * mm_per_px
        cross_width_mm = core_width_px * mm_per_px
        # When XT30(2+2) lies upright on its wide 17-18mm flat base (latch UP +Z), core horizontal width is >=16.3mm;
        # when standing on its 11-12mm narrow edge (latch sideways), core horizontal width is ~11-15.5mm.
        roll_state = "upright_latch_up" if cross_width_mm >= 16.3 else "on_side"

        # Classify gender: compare front-half width vs rear-half width (male plug steps inward at front nose!) + Y position.
        front_band = proj_perp[proj_along * (1.0 if np.dot(tip_uv_arr - np.array([rcx, rcy]), np.array([math.cos(axis_rad), math.sin(axis_rad)])) >= 0 else -1.0) > 0.12 * long_px]
        rear_band = proj_perp[proj_along * (1.0 if np.dot(tip_uv_arr - np.array([rcx, rcy]), np.array([math.cos(axis_rad), math.sin(axis_rad)])) >= 0 else -1.0) < -0.12 * long_px]
        front_span = float(np.percentile(front_band, 95) - np.percentile(front_band, 5)) if len(front_band) >= 6 else core_width_px
        rear_span = float(np.percentile(rear_band, 95) - np.percentile(rear_band, 5)) if len(rear_band) >= 6 else core_width_px
        gender = "male_plug" if (front_span < rear_span * 0.91 or float(p_center[1]) > 0.02) else "female_shroud"
        end_id = "left_end" if float(p_center[1]) >= 0.0 else "right_end"
        if len(conn_blobs) == 2:
            end_id = "left_end" if idx == 0 else "right_end"

        detections.append(
            ConnectorEndDetection(
                end_id=end_id,
                gender=gender,
                center_uv=(float(rcx), float(rcy)),
                rear_grasp_uv=(float(rear_uv_arr[0]), float(rear_uv_arr[1])),
                tip_uv=(float(tip_uv_arr[0]), float(tip_uv_arr[1])),
                bbox_xywh=(int(bx), int(by), int(bw), int(bh)),
                length_mm=length_mm,
                cross_width_mm=cross_width_mm,
                roll_state=roll_state,
                plug_yaw_rad=plug_yaw,
                center_xyz_m=(float(p_center[0]), float(p_center[1]), float(p_center[2])),
                rear_grasp_xyz_m=(float(p_rear[0]), float(p_rear[1]), float(p_rear[2])),
            )
        )

    return detections, dark_cable_all


def annotate_cable_fixture_frame(
    rgb: UInt8Image,
    view_name: str,
    connectors: Sequence[ConnectorEndDetection] = (),
    fixture_bbox: tuple[int, int, int, int] | None = None,
    sockets_2d: Sequence[tuple[tuple[float, float], tuple[int, int, int, int]]] = (),
    note: str = "",
) -> UInt8Image:
    """Render structured visual overlays for cable connectors, polarity state, and fixture sockets."""
    canvas = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if fixture_bbox is not None:
        fx, fy, fw, fh = fixture_bbox
        cv2.rectangle(canvas, (fx, fy), (fx + fw, fy + fh), (40, 170, 255), 2)
        cv2.putText(
            canvas,
            "FIXTURE (TOP LATCH +Z)",
            (fx + 6, max(24, fy - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (40, 170, 255),
            2,
        )

    sock_labels = ["LEFT SOCKET (FEMALE RECEPT)", "RIGHT SOCKET (MALE HEADER)"]
    for idx, (uv, bb) in enumerate(sockets_2d[:2]):
        sx, sy, sw, sh = bb
        cv2.rectangle(canvas, (sx, sy), (sx + sw, sy + sh), (255, 210, 50), 2)
        cv2.drawMarker(
            canvas,
            (round(uv[0]), round(uv[1])),
            (255, 255, 0),
            cv2.MARKER_CROSS,
            16,
            2,
        )
        cv2.putText(
            canvas,
            sock_labels[idx] if idx < len(sock_labels) else f"SOCKET#{idx}",
            (max(8, sx - 20), min(canvas.shape[0] - 12, sy + sh + 20)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (255, 220, 80),
            2,
        )

    for conn in connectors:
        bx, by, bw, bh = conn.bbox_xywh
        color = (80, 255, 100) if conn.roll_state == "upright_latch_up" else (60, 140, 255)
        cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), color, 2)
        cu, cv_i = round(conn.center_uv[0]), round(conn.center_uv[1])
        tu, tv = round(conn.tip_uv[0]), round(conn.tip_uv[1])
        gu, gv = round(conn.rear_grasp_uv[0]), round(conn.rear_grasp_uv[1])
        cv2.arrowedLine(canvas, (cu, cv_i), (tu, tv), (0, 255, 255), 2, tipLength=0.35)
        cv2.circle(canvas, (gu, gv), 6, (255, 80, 255), -1)
        tag = f"{conn.gender.upper()} [{conn.roll_state}] w={conn.cross_width_mm:.1f}mm yaw={math.degrees(conn.plug_yaw_rad):.0f}d"
        cv2.putText(
            canvas,
            tag,
            (max(10, bx - 30), max(38, by - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            color,
            2,
        )

    hud = f"[{view_name}] conns={len(connectors)} sockets={len(sockets_2d)}"
    if note:
        hud = f"{hud} | {note}"
    cv2.rectangle(canvas, (0, 0), (min(canvas.shape[1], 980), 34), (18, 18, 18), thickness=cv2.FILLED)
    cv2.putText(canvas, hud, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (240, 240, 240), 2)
    return cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)


class CableFixturePolicyPrimitives:
    """High-precision Code-as-Policy primitives for polarized dual-end cable insertion."""

    def __init__(self, env: PiperCodePolicyEnv) -> None:
        self.env = env
        self.calib = env.calib

    def register_into_env(self) -> None:
        """Expose cable-fixture perception and manipulation primitives directly into the CaP REPL."""
        self.env.namespace.update(
            {
                "cable_kit": self,
                "observe_cable_scene": self.observe_cable_scene,
                "scan_cable_overhead": self.scan_cable_overhead,
                "roll_connector_upright": self.roll_connector_upright,
                "grasp_and_insert_upright_connector": self.grasp_and_insert_upright_connector,
                "single_grasp_pick_and_pre_align": self.single_grasp_pick_and_pre_align,
                "complete_guarded_socket_insertion": self.complete_guarded_socket_insertion,
            }
        )

    def center_wrist_cam_pose6(
        self,
        target_x: float,
        target_y: float,
        target_z: float = 0.008,
        z_flange: float = 0.242,
        pitch_deg: float = 6.5,
    ) -> list[float]:
        """Compute flange pose6 placing target (x, y, z) directly at the center of the wrist camera."""
        rx, ry, rz = math.pi, math.radians(pitch_deg), math.pi
        r_bf = pose6_to_T([0.0, 0.0, 0.0, rx, ry, rz])[:3, :3]
        t_fw = self.calib.T_flange_wrist
        z_cam = r_bf @ t_fw[:3, 2]
        cam_off = r_bf @ t_fw[:3, 3]
        cam_z = z_flange + float(cam_off[2])
        scale = (target_z - cam_z) / float(z_cam[2])
        cam_xy = np.array([target_x, target_y], dtype=np.float64) - scale * z_cam[:2]
        return [
            float(cam_xy[0] - cam_off[0]),
            float(cam_xy[1] - cam_off[1]),
            float(z_flange),
            rx,
            ry,
            rz,
        ]

    def observe_cable_scene(self, note: str = "") -> dict[str, Any]:
        """Capture all 3 cameras, detect connectors + fixture sockets, and store annotated frames."""
        frames = self.env.cameras.capture_all()
        q7 = self.env.arm.read_state_7d()
        annotated: dict[str, UInt8Image] = {}
        cam_reports: dict[str, Any] = {}

        for cname, rgb in frames.items():
            is_wrist = cname == "wrist"
            fix_bbox, socks_2d = detect_brown_fixture_and_sockets_2d(rgb, is_wrist_view=is_wrist)
            conns: list[ConnectorEndDetection] = []
            if is_wrist:
                conns, _ = detect_cable_connectors_wrist(rgb, q7[:6], self.calib)
            annotated[cname] = annotate_cable_fixture_frame(
                rgb,
                view_name=cname,
                connectors=conns,
                fixture_bbox=fix_bbox,
                sockets_2d=socks_2d,
                note=note,
            )
            cam_reports[cname] = {
                "fixture_bbox": list(fix_bbox) if fix_bbox is not None else None,
                "sockets_2d": [
                    {"center_uv": [round(uv[0], 1), round(uv[1], 1)], "bbox": list(bb)}
                    for uv, bb in socks_2d
                ],
                "connectors": [c.to_dict() for c in conns],
            }

        payload = {
            "robot": self.env.arm.snapshot_dict(),
            "cameras": cam_reports,
        }
        self.env._last_annotated = annotated
        self.env._last_perception = payload
        return payload

    def scan_cable_overhead(
        self,
        focus_x: float = 0.255,
        focus_y: float = 0.020,
        z_flange: float = 0.250,
        note: str = "scan_cable",
    ) -> dict[str, Any]:
        """Move wrist camera directly over (focus_x, focus_y) and run 3-camera cable perception."""
        pose6 = self.center_wrist_cam_pose6(
            target_x=focus_x,
            target_y=focus_y,
            target_z=0.008,
            z_flange=z_flange,
        )
        self.env.arm.move_flange_pose6(
            pose6,
            gripper_m=GRIPPER_OPEN_M,
            duration_s=2.0,
            phase=note,
        )
        return self.observe_cable_scene(note=note)

    def move_transform_smooth(
        self,
        T_flange_des: FloatArray,
        gripper_m: float | None = None,
        duration_s: float = 2.2,
        min_tcp_clearance_m: float = 0.006,
        phase: str = "move_T",
    ) -> FloatArray:
        """Solve multi-seed bounded IK for an arbitrary 4x4 flange transform and move smoothly."""
        cur_7d = self.env.arm.read_state_7d()
        q_sol = solve_ik_multiseed(T_flange_des, cur_7d[:6])
        if q_sol is None:
            raise RuntimeError(f"[{phase}] Multi-seed IK failed for target T={T_flange_des.tolist()}")
        return self.env.arm.move_joints_smooth(
            q_sol,
            gripper_m=gripper_m,
            duration_s=duration_s,
            min_tcp_clearance_m=min_tcp_clearance_m,
            phase=phase,
        )

    def roll_connector_upright(
        self,
        pick_x: float,
        pick_y: float,
        plug_yaw_rad: float,
        latch_dir_xy: tuple[float, float] = (-1.0, 0.0),
        place_x: float | None = None,
        place_y: float | None = None,
        release_yaw_rad: float = 0.0,
        squeeze_width_m: float = 0.007,
    ) -> dict[str, Any]:
        """Roll an on-side connector by 90 deg so its latch faces +Z UP on its wide 18mm base."""
        v_plug_t = np.array([math.cos(plug_yaw_rad), math.sin(plug_yaw_rad), 0.0], dtype=np.float64)
        v_latch_raw = np.array([latch_dir_xy[0], latch_dir_xy[1], 0.0], dtype=np.float64)
        # Orthonormalize v_latch_t perpendicular to v_plug_t in the horizontal table plane.
        v_latch_t = v_latch_raw - float(np.dot(v_latch_raw, v_plug_t)) * v_plug_t
        n_lat = float(np.linalg.norm(v_latch_t))
        if n_lat < 1e-6:
            v_latch_t = np.array([-v_plug_t[1], v_plug_t[0], 0.0], dtype=np.float64)
        else:
            v_latch_t /= n_lat
        v_side_t = np.cross(v_plug_t, v_latch_t)
        r_bc_t = np.column_stack([v_plug_t, v_latch_t, v_side_t])

        z_tbl_pick = self.calib.table_z_at(pick_x, pick_y)
        p_pick = np.array([pick_x, pick_y, z_tbl_pick + 0.011], dtype=np.float64)
        p_hover = np.array([pick_x, pick_y, z_tbl_pick + 0.068], dtype=np.float64)

        px_rel = pick_x + 0.022 if place_x is None else float(place_x)
        py_rel = pick_y * 0.78 if place_y is None else float(place_y)
        z_tbl_rel = self.calib.table_z_at(px_rel, py_rel)
        p_rel = np.array([px_rel, py_rel, z_tbl_rel + 0.0235], dtype=np.float64)
        p_rel_hover = np.array([px_rel, py_rel, z_tbl_rel + 0.078], dtype=np.float64)

        cur_q = self.env.arm.read_state_7d()[:6]
        chosen: tuple[FloatArray, FloatArray, FloatArray, FloatArray] | None = None
        best_margin = -1e9

        for y_sign in (-1.0, 1.0):
            for th_deg in (25.0, 32.0, 18.0, -25.0):
                th = math.radians(th_deg)
                z_fl_b = math.sin(th) * v_plug_t + np.array([0.0, 0.0, -math.cos(th)], dtype=np.float64)
                y_fl_b = y_sign * v_latch_t
                x_fl_b = np.cross(y_fl_b, z_fl_b)
                r_bf_pick = np.column_stack([x_fl_b, y_fl_b, z_fl_b])
                r_cf = r_bc_t.T @ r_bf_pick

                t_pick = np.eye(4, dtype=np.float64)
                t_pick[:3, :3] = r_bf_pick
                t_pick[:3, 3] = p_pick - r_bf_pick @ self.calib.t_flange_tcp
                q_pick = solve_ik_multiseed(t_pick, cur_q)
                if q_pick is None:
                    continue

                vp_r = np.array(
                    [math.cos(release_yaw_rad), math.sin(release_yaw_rad), 0.0], dtype=np.float64
                )
                perp = np.array([-vp_r[1], vp_r[0], 0.0], dtype=np.float64)
                for sgn_l in (1.0, -1.0):
                    vl_r = sgn_l * math.cos(math.radians(66.0)) * perp + np.array(
                        [0.0, 0.0, math.sin(math.radians(66.0))], dtype=np.float64
                    )
                    r_bc_rel = np.column_stack([vp_r, vl_r, np.cross(vp_r, vl_r)])
                    r_bf_rel = r_bc_rel @ r_cf
                    if float(r_bf_rel[2, 2]) > -0.18:
                        continue
                    j_l = self.calib.height_above_table(
                        p_rel + r_bf_rel @ np.array([0.0, 0.013, 0.0], dtype=np.float64)
                    )
                    j_r = self.calib.height_above_table(
                        p_rel + r_bf_rel @ np.array([0.0, -0.013, 0.0], dtype=np.float64)
                    )
                    if min(j_l, j_r) < 0.0075:
                        continue
                    t_rel = np.eye(4, dtype=np.float64)
                    t_rel[:3, :3] = r_bf_rel
                    t_rel[:3, 3] = p_rel - r_bf_rel @ self.calib.t_flange_tcp
                    q_rel = solve_ik_multiseed(t_rel, q_pick)
                    if q_rel is None:
                        continue
                    m_p = float(np.min(np.minimum(q_pick - PIPER_H_Q_LO, PIPER_H_Q_HI - q_pick)))
                    m_r = float(np.min(np.minimum(q_rel - PIPER_H_Q_LO, PIPER_H_Q_HI - q_rel)))
                    score = min(m_p, m_r)
                    if score > best_margin:
                        best_margin = score
                        chosen = (r_bf_pick, r_bf_rel, q_pick, q_rel)

        if chosen is None:
            raise RuntimeError("No collision-free IK pair found for rolling connector upright")

        r_bf_pick, r_bf_rel, q_pick, q_rel = chosen
        t_hover = np.eye(4, dtype=np.float64)
        t_hover[:3, :3] = r_bf_pick
        t_hover[:3, 3] = p_hover - r_bf_pick @ self.calib.t_flange_tcp

        t_rel_hover = np.eye(4, dtype=np.float64)
        t_rel_hover[:3, :3] = r_bf_rel
        t_rel_hover[:3, 3] = p_rel_hover - r_bf_rel @ self.calib.t_flange_tcp

        self.env.set_gripper(0.036, effort=2200, hold_s=0.35, phase="roll_open")
        self.move_transform_smooth(t_hover, gripper_m=0.036, duration_s=1.9, phase="roll_hover_pick")
        self.env.arm.move_joints_smooth(
            q_pick,
            gripper_m=0.036,
            duration_s=1.6,
            min_tcp_clearance_m=0.005,
            phase="roll_descend_pick",
        )
        pinched = self.env.set_gripper(
            squeeze_width_m,
            effort=2800,
            hold_s=0.70,
            phase="roll_pinch",
        )
        grasped_w = float(pinched["gripper_m"])
        self.move_transform_smooth(
            t_hover,
            gripper_m=squeeze_width_m,
            duration_s=1.5,
            phase="roll_lift",
        )
        if grasped_w < 0.0055:
            self.env.set_gripper(GRIPPER_OPEN_M, hold_s=0.35, phase="roll_missed_open")
            return {"grasped": False, "grasped_width_m": round(grasped_w, 5)}

        self.move_transform_smooth(
            t_rel_hover,
            gripper_m=squeeze_width_m,
            duration_s=2.0,
            phase="roll_rotate_air",
        )
        self.env.arm.move_joints_smooth(
            q_rel,
            gripper_m=squeeze_width_m,
            duration_s=1.6,
            min_tcp_clearance_m=0.006,
            phase="roll_lower_upright",
        )
        self.env.set_gripper(0.032, effort=2000, hold_s=0.50, phase="roll_release_upright")
        self.move_transform_smooth(
            t_rel_hover,
            gripper_m=0.045,
            duration_s=1.4,
            phase="roll_retract",
        )
        post_obs = self.scan_cable_overhead(
            focus_x=px_rel,
            focus_y=py_rel,
            z_flange=0.238,
            note="verify_after_roll",
        )
        return {
            "grasped": True,
            "grasped_width_m": round(grasped_w, 5),
            "placed_xy": [round(px_rel, 4), round(py_rel, 4)],
            "min_ik_margin_deg": round(math.degrees(best_margin), 1),
            "post_observation": post_obs,
        }

    def grasp_and_insert_upright_connector(
        self,
        grasp_x: float,
        grasp_y: float,
        plug_yaw_rad: float,
        socket_mouth_x: float,
        socket_mouth_y: float,
        socket_mouth_z: float,
        insert_pitch_deg: float = 10.0,
        squeeze_width_m: float = 0.0045,
        push_depth_past_mouth_m: float = 0.002,
        search_offsets_yz_m: Sequence[tuple[float, float]] = (
            (0.0, 0.0),
            (0.0020, 0.0),
            (-0.0020, 0.0),
            (0.0, 0.0018),
            (0.0, -0.0018),
        ),
    ) -> dict[str, Any]:
        """Grasp an upright (+Z latch) connector at its rear body and insert horizontally (+X) into socket."""
        pitch_rad = math.radians(insert_pitch_deg)
        # Wrap yaw into [-pi/2, pi/2] only if symmetric, NO: plug direction IS directional!
        # Remember R(0, pitch) @ R(yaw, pitch)^T = Rz(-yaw) maps [cos(yaw), sin(yaw), 0] -> [+1, 0, 0] (+X_base)
        # for ANY plug_yaw_rad in [-120 deg, +120 deg] within J6 limits!
        if abs(plug_yaw_rad) > math.radians(112.0):
            raise ValueError(
                f"Connector plug_yaw_deg={math.degrees(plug_yaw_rad):.1f} exceeds single-turn J6 window; pre-align closer to +X first"
            )

        z_tbl = self.calib.table_z_at(grasp_x, grasp_y)
        z_pick = z_tbl + 0.0095
        z_hover = z_tbl + 0.075

        self.env.set_gripper(0.032, effort=2200, hold_s=0.35, phase="ins_open")
        self.env.move_tcp(
            grasp_x,
            grasp_y,
            z_hover,
            yaw_rad=plug_yaw_rad,
            pitch_rad=pitch_rad,
            gripper_m=0.032,
            duration_s=2.0,
            phase="ins_pre_grasp",
        )
        self.env.move_tcp(
            grasp_x,
            grasp_y,
            z_pick,
            yaw_rad=plug_yaw_rad,
            pitch_rad=pitch_rad,
            gripper_m=0.032,
            duration_s=1.7,
            min_tcp_clearance_m=0.005,
            phase="ins_descend_grasp",
        )
        closed = self.env.set_gripper(
            squeeze_width_m,
            effort=3000,
            hold_s=0.80,
            phase="ins_squeeze_rear",
        )
        grasped_w = float(closed["gripper_m"])
        self.env.move_tcp(
            grasp_x,
            grasp_y,
            max(0.115, socket_mouth_z + 0.040),
            yaw_rad=0.0,
            pitch_rad=pitch_rad,
            gripper_m=squeeze_width_m,
            duration_s=2.0,
            phase="ins_lift_and_align_yaw0",
        )

        if grasped_w < 0.0050:
            self.env.set_gripper(GRIPPER_OPEN_M, hold_s=0.35, phase="ins_missed_reopen")
            return {"grasped": False, "grasped_width_m": round(grasped_w, 5)}

        # Pre-insertion alignment 3.2 cm in front of the socket mouth (connector nose ~1.2 cm in front of mouth).
        x_pre = socket_mouth_x - 0.032
        x_goal = min(0.444, socket_mouth_x + push_depth_past_mouth_m)
        self.env.move_tcp(
            x_pre,
            socket_mouth_y,
            socket_mouth_z,
            yaw_rad=0.0,
            pitch_rad=pitch_rad,
            gripper_m=squeeze_width_m,
            duration_s=2.1,
            phase="ins_pre_mouth_align",
        )

        # Capture pre-insertion 3-camera check before horizontal push.
        pre_obs = self.observe_cable_scene(note="pre_insertion_aligned")

        achieved_x = x_pre
        used_offset = (0.0, 0.0)
        for idx, (dy, dz) in enumerate(search_offsets_yz_m):
            ty = socket_mouth_y + float(dy)
            tz = socket_mouth_z + float(dz)
            if idx > 0:
                self.env.move_tcp(
                    x_pre + 0.006,
                    ty,
                    tz,
                    yaw_rad=0.0,
                    pitch_rad=pitch_rad,
                    gripper_m=squeeze_width_m,
                    duration_s=0.9,
                    phase=f"ins_micro_adjust_{idx}",
                )
            snap_push = self.env.move_tcp(
                x_goal,
                ty,
                tz,
                yaw_rad=0.0,
                pitch_rad=pitch_rad,
                gripper_m=squeeze_width_m,
                duration_s=2.0,
                phase=f"ins_push_horiz_{idx}",
            )
            achieved_x = float(snap_push["tcp_xyz"][0])
            used_offset = (float(dy), float(dz))
            # Check if TCP reached within 3.5mm of commanded full insertion depth and connector didn't slip out.
            if achieved_x >= x_goal - 0.0035 and float(snap_push["gripper_m"]) >= 0.0045:
                break

        # Release gently and extract vertically UP out of the top-open U-cutout before pulling back in -X!
        self.env.set_gripper(0.026, effort=1800, hold_s=0.55, phase="ins_release_in_socket")
        self.env.move_tcp(
            achieved_x - 0.002,
            socket_mouth_y + used_offset[0],
            socket_mouth_z + 0.068,
            yaw_rad=0.0,
            pitch_rad=pitch_rad,
            gripper_m=0.036,
            duration_s=1.7,
            phase="ins_vertical_extract_up",
        )
        self.env.move_tcp(
            0.310,
            socket_mouth_y,
            0.155,
            yaw_rad=0.0,
            pitch_rad=pitch_rad,
            gripper_m=GRIPPER_OPEN_M,
            duration_s=1.8,
            phase="ins_retract_clear",
        )
        post_obs = self.observe_cable_scene(note="post_insertion_check")
        return {
            "grasped": True,
            "grasped_width_m": round(grasped_w, 5),
            "x_goal_m": round(x_goal, 4),
            "achieved_tcp_x_m": round(achieved_x, 4),
            "used_offset_yz_m": [round(used_offset[0], 4), round(used_offset[1], 4)],
            "pre_observation": pre_obs,
            "post_observation": post_obs,
        }

    def compute_single_grasp_transforms(
        self,
        pick_x: float,
        pick_y: float,
        plug_yaw_rad: float,
        latch_dir_xy: tuple[float, float],
        pre_xyz: tuple[float, float, float],
        ins_xyz: tuple[float, float, float],
        ins_pitch_deg: float = 5.0,
    ) -> tuple[FloatArray, FloatArray, FloatArray, FloatArray, FloatArray, float]:
        """Solve continuous single-grasp (pick -> pre_align -> insert) flange transforms & joint vectors."""
        vp_t = np.array([math.cos(plug_yaw_rad), math.sin(plug_yaw_rad), 0.0], dtype=np.float64)
        vl_raw = np.array([latch_dir_xy[0], latch_dir_xy[1], 0.0], dtype=np.float64)
        vl_t = vl_raw - float(np.dot(vl_raw, vp_t)) * vp_t
        vl_t /= max(1e-6, float(np.linalg.norm(vl_t)))
        vs_t = np.cross(vp_t, vl_t)  # [0, 0, +1] or [0, 0, -1]
        r_bc_t = np.column_stack([vp_t, vl_t, vs_t])

        pr = math.radians(ins_pitch_deg)
        r_bc_ins = np.column_stack(
            [
                np.array([math.cos(pr), 0.0, -math.sin(pr)], dtype=np.float64),
                np.array([math.sin(pr), 0.0, math.cos(pr)], dtype=np.float64),
                np.array([0.0, -1.0, 0.0], dtype=np.float64),
            ]
        )

        z_tbl = self.calib.table_z_at(pick_x, pick_y)
        p_pick = np.array([pick_x, pick_y, z_tbl + 0.0105], dtype=np.float64)
        p_pre = np.asarray(pre_xyz, dtype=np.float64)
        p_ins = np.asarray(ins_xyz, dtype=np.float64)

        cur_q = self.env.arm.read_state_7d()[:6]
        best: tuple[float, FloatArray, FloatArray, FloatArray, FloatArray, FloatArray] | None = None

        for sy in (-1.0, 1.0):
            for deg in range(-55, 65, 10):
                th = math.radians(float(deg))
                zf_c = np.array([math.cos(th), 0.0, math.sin(th)], dtype=np.float64)
                yf_c = np.array([0.0, sy, 0.0], dtype=np.float64)
                r_cf = np.column_stack([np.cross(yf_c, zf_c), yf_c, zf_c])

                r_pick = r_bc_t @ r_cf
                if float(r_pick[2, 2]) > -0.35:
                    continue
                r_ins = r_bc_ins @ r_cf

                t_pick = np.eye(4, dtype=np.float64)
                t_pick[:3, :3] = r_pick
                t_pick[:3, 3] = p_pick - r_pick @ self.calib.t_flange_tcp

                t_pre = np.eye(4, dtype=np.float64)
                t_pre[:3, :3] = r_ins
                t_pre[:3, 3] = p_pre - r_ins @ self.calib.t_flange_tcp

                t_ins = np.eye(4, dtype=np.float64)
                t_ins[:3, :3] = r_ins
                t_ins[:3, 3] = p_ins - r_ins @ self.calib.t_flange_tcp

                q_pick = solve_ik_multiseed(t_pick, cur_q)
                if q_pick is None:
                    continue
                q_pre = solve_ik_multiseed(t_pre, q_pick)
                if q_pre is None:
                    continue
                # Enforce smooth local branch continuity from pre-align -> insertion stroke!
                q_ins = solve_ik_multiseed(t_ins, q_pre)
                if q_ins is None or float(np.max(np.abs(q_ins - q_pre))) > 0.35:
                    continue

                m_pick = float(np.min(np.minimum(q_pick - PIPER_H_Q_LO, PIPER_H_Q_HI - q_pick)))
                m_pre = float(np.min(np.minimum(q_pre - PIPER_H_Q_LO, PIPER_H_Q_HI - q_pre)))
                m_ins = float(np.min(np.minimum(q_ins - PIPER_H_Q_LO, PIPER_H_Q_HI - q_ins)))
                score = min(m_pick, m_pre, m_ins) - 0.05 * float(np.linalg.norm(q_ins - q_pre))
                if best is None or score > best[0]:
                    best = (score, r_pick, r_ins, q_pick, q_pre, q_ins)

        if best is None:
            raise RuntimeError("No continuous single-grasp IK chain found for pick -> pre_align -> insert")
        score, r_pick, r_ins, q_pick, q_pre, q_ins = best
        return r_pick, r_ins, q_pick, q_pre, q_ins, math.degrees(score)

    def single_grasp_pick_and_pre_align(
        self,
        pick_x: float,
        pick_y: float,
        plug_yaw_rad: float,
        latch_dir_xy: tuple[float, float],
        socket_mouth_x: float,
        socket_mouth_y: float,
        socket_mouth_z: float,
        pre_standoff_m: float = 0.032,
        push_past_mouth_m: float = -0.008,
        ins_pitch_deg: float = 5.0,
        squeeze_width_m: float = 0.0055,
    ) -> dict[str, Any]:
        """Grasp connector on table, roll latch to +Z in-hand without releasing, and align in front of socket."""
        pre_xyz = (socket_mouth_x - pre_standoff_m, socket_mouth_y, socket_mouth_z + 0.001)
        ins_xyz = (socket_mouth_x + push_past_mouth_m, socket_mouth_y, socket_mouth_z)
        r_pick, r_ins, q_pick, q_pre, q_ins, min_margin_deg = self.compute_single_grasp_transforms(
            pick_x=pick_x,
            pick_y=pick_y,
            plug_yaw_rad=plug_yaw_rad,
            latch_dir_xy=latch_dir_xy,
            pre_xyz=pre_xyz,
            ins_xyz=ins_xyz,
            ins_pitch_deg=ins_pitch_deg,
        )

        z_tbl = self.calib.table_z_at(pick_x, pick_y)
        vp_unit = np.array([math.cos(plug_yaw_rad), math.sin(plug_yaw_rad), 0.0], dtype=np.float64)
        vl_raw = np.array([latch_dir_xy[0], latch_dir_xy[1], 0.0], dtype=np.float64)
        vl_unit = vl_raw - float(np.dot(vl_raw, vp_unit)) * vp_unit
        vl_unit /= max(1e-6, float(np.linalg.norm(vl_unit)))

        # Closed-loop free-air tactile search: lift 2.5cm off the table before checking gripper_m >= 8.5mm
        # so tabletop friction can never spoof a solid XT30(2+2) housing grasp!
        probe_offsets = [
            (0.0, 0.0),
            (0.0090, 0.0),
            (-0.0090, 0.0),
            (0.0, 0.0080),
            (0.0, -0.0080),
            (0.0090, 0.0080),
            (0.0090, -0.0080),
            (-0.0090, 0.0080),
            (-0.0090, -0.0080),
        ]
        self.env.arm.gripper_effort = 3200
        grasped_w = 0.0
        self.env.set_gripper(0.036, effort=2200, hold_s=0.25, phase="sg_open")
        self.env.move_tcp(
            pick_x,
            pick_y,
            z_tbl + 0.080,
            yaw_rad=0.0,
            pitch_rad=math.radians(8.0),
            gripper_m=0.036,
            duration_s=1.8,
            phase="sg_hover_pick",
        )
        q_lift_safe = self.env.arm.read_state_7d()[:6].copy()

        for try_idx, (d_ax, d_lat) in enumerate(probe_offsets):
            cand_xy = (
                np.array([pick_x, pick_y, 0.0], dtype=np.float64)
                + d_ax * vp_unit
                + d_lat * vl_unit
            )
            z_t = self.calib.table_z_at(float(cand_xy[0]), float(cand_xy[1]))
            p_cand = np.array([float(cand_xy[0]), float(cand_xy[1]), z_t + 0.0105], dtype=np.float64)
            t_cand = np.eye(4, dtype=np.float64)
            t_cand[:3, :3] = r_pick
            t_cand[:3, 3] = p_cand - r_pick @ self.calib.t_flange_tcp
            q_cand = solve_ik_multiseed(t_cand, q_pick)
            if q_cand is None:
                continue

            # Shoulder-lift free-air check configuration (~3cm above table, guaranteed joint-limit safe!)
            q_air = q_cand.copy()
            q_air[1] = max(float(PIPER_H_Q_LO[1] + 0.02), float(q_cand[1] - 0.10))

            if try_idx > 0:
                self.env.arm.move_joints_smooth(
                    q_air,
                    gripper_m=0.036,
                    duration_s=0.8,
                    min_tcp_clearance_m=0.008,
                    phase=f"sg_reposition_{try_idx}",
                )
            self.env.arm.move_joints_smooth(
                q_cand,
                gripper_m=0.036,
                duration_s=1.4,
                min_tcp_clearance_m=0.004,
                phase=f"sg_descend_pick_{try_idx}",
            )
            self.env.set_gripper(
                squeeze_width_m,
                effort=3200,
                hold_s=0.55,
                phase=f"sg_pinch_{try_idx}",
            )
            # Lift ~3cm into free air via J2 shoulder lift so table friction cannot spoof encoder width!
            self.env.arm.move_joints_smooth(
                q_air,
                gripper_m=squeeze_width_m,
                duration_s=1.0,
                min_tcp_clearance_m=0.004,
                phase=f"sg_air_check_{try_idx}",
            )
            air_snap = self.env.set_gripper(
                squeeze_width_m,
                effort=3200,
                hold_s=0.35,
                phase=f"sg_air_hold_{try_idx}",
            )
            grasped_w = float(air_snap["gripper_m"])
            if grasped_w >= 0.0085:
                q_lift_safe = q_air.copy()
                q_lift_safe[1] = max(float(PIPER_H_Q_LO[1] + 0.02), float(q_cand[1] - 0.22))
                break
            self.env.set_gripper(0.036, effort=2200, hold_s=0.25, phase=f"sg_reopen_{try_idx}")

        self.env.arm.move_joints_smooth(
            q_lift_safe,
            gripper_m=squeeze_width_m if grasped_w >= 0.0085 else GRIPPER_OPEN_M,
            duration_s=1.3,
            min_tcp_clearance_m=0.008,
            phase="sg_lift_connector",
        )
        if grasped_w < 0.0085:
            return {"grasped": False, "grasped_width_m": round(grasped_w, 5)}

        # Move smoothly in joint space to the pre-mouth aligned hover pose (connector latch +Z UP, nose +X forward!)
        self.env.arm.move_joints_smooth(
            q_pre,
            gripper_m=squeeze_width_m,
            duration_s=2.6,
            min_tcp_clearance_m=0.015,
            phase="sg_pre_socket_align",
        )
        self.env.namespace["_sg_active_r_ins"] = r_ins
        self.env.namespace["_sg_active_q_pre"] = q_pre
        self.env.namespace["_sg_active_q_ins"] = q_ins
        self.env.namespace["_sg_active_squeeze_m"] = squeeze_width_m

        obs = self.observe_cable_scene(note="sg_pre_socket_aligned")
        return {
            "grasped": True,
            "grasped_width_m": round(grasped_w, 5),
            "min_margin_deg": round(min_margin_deg, 2),
            "pre_tcp_xyz": [round(v, 4) for v in pre_xyz],
            "planned_ins_tcp_xyz": [round(v, 4) for v in ins_xyz],
            "q_pre_deg": [round(float(np.degrees(v)), 1) for v in q_pre],
            "q_ins_deg": [round(float(np.degrees(v)), 1) for v in q_ins],
            "observation": obs,
        }

    def complete_guarded_socket_insertion(
        self,
        target_tcp_x: float,
        target_tcp_y: float,
        target_tcp_z: float,
        search_offsets_yz_m: Sequence[tuple[float, float]] = (
            (0.0, 0.0),
            (0.0020, 0.0),
            (-0.0020, 0.0),
            (0.0, 0.0018),
            (0.0, -0.0018),
        ),
    ) -> dict[str, Any]:
        """Push the pre-aligned single-grasp connector horizontally into the socket, release, and retract safely."""
        r_ins: FloatArray = self.env.namespace["_sg_active_r_ins"]
        q_ref: FloatArray = self.env.namespace["_sg_active_q_pre"]
        squeeze_m: float = float(self.env.namespace.get("_sg_active_squeeze_m", 0.0055))

        achieved_x = 0.0
        used_offset = (0.0, 0.0)
        q_seated = q_ref.copy()

        for idx, (dy, dz) in enumerate(search_offsets_yz_m):
            ty = float(target_tcp_y + dy)
            tz = float(target_tcp_z + dz)
            if idx > 0:
                p_back = np.array([target_tcp_x - 0.018, ty, tz], dtype=np.float64)
                t_back = np.eye(4, dtype=np.float64)
                t_back[:3, :3] = r_ins
                t_back[:3, 3] = p_back - r_ins @ self.calib.t_flange_tcp
                qb = solve_ik_multiseed(t_back, self.env.arm.read_state_7d()[:6])
                if qb is not None:
                    self.env.arm.move_joints_smooth(
                        qb,
                        gripper_m=squeeze_m,
                        duration_s=0.9,
                        min_tcp_clearance_m=0.015,
                        phase=f"sg_retry_backoff_{idx}",
                    )

            p_goal = np.array([target_tcp_x, ty, tz], dtype=np.float64)
            t_goal = np.eye(4, dtype=np.float64)
            t_goal[:3, :3] = r_ins
            t_goal[:3, 3] = p_goal - r_ins @ self.calib.t_flange_tcp
            qg = solve_ik_multiseed(t_goal, self.env.arm.read_state_7d()[:6])
            if qg is None:
                continue
            self.env.arm.move_joints_smooth(
                qg,
                gripper_m=squeeze_m,
                duration_s=2.2,
                min_tcp_clearance_m=0.015,
                phase=f"sg_push_insert_{idx}",
            )
            snap = self.env.arm.snapshot_dict()
            achieved_x = float(snap["tcp_xyz"][0])
            used_offset = (float(dy), float(dz))
            q_seated = self.env.arm.read_state_7d()[:6]
            if achieved_x >= target_tcp_x - 0.0035:
                break

        # Open jaws cleanly (jaws are at X < 0.435m, completely outside and in front of the 0.443m fixture wall!)
        self.env.set_gripper(0.032, effort=1800, hold_s=0.55, phase="sg_release_seated")

        # Retract straight backward along -X by 4.5 cm BEFORE lifting to home so open jaws never brush the plug!
        p_ret = np.array([achieved_x - 0.048, target_tcp_y + used_offset[0], target_tcp_z + 0.004], dtype=np.float64)
        t_ret = np.eye(4, dtype=np.float64)
        t_ret[:3, :3] = r_ins
        t_ret[:3, 3] = p_ret - r_ins @ self.calib.t_flange_tcp
        q_ret = solve_ik_multiseed(t_ret, q_seated)
        if q_ret is not None:
            self.env.arm.move_joints_smooth(
                q_ret,
                gripper_m=0.042,
                duration_s=1.6,
                min_tcp_clearance_m=0.015,
                phase="sg_retract_minus_x",
            )
        self.env.arm.move_joints_smooth(
            DATASET_HOME_JOINTS,
            gripper_m=GRIPPER_OPEN_M,
            duration_s=2.2,
            phase="sg_return_home",
        )
        post_obs = self.observe_cable_scene(note="sg_post_insertion_home")
        return {
            "target_tcp_xyz": [round(target_tcp_x, 4), round(target_tcp_y, 4), round(target_tcp_z, 4)],
            "achieved_tcp_x_m": round(achieved_x, 4),
            "used_offset_yz_m": [round(used_offset[0], 4), round(used_offset[1], 4)],
            "post_observation": post_obs,
        }
