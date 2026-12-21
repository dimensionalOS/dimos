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

"""Piper-H MDH kinematics, bounded IK, and calibrated wrist hand-eye projection."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

FloatArray = NDArray[np.float64]

# Modified Denavit-Hartenberg parameters (d, a, alpha, theta_offset) for AgileX Piper-H.
PIPER_H_MDH: tuple[tuple[float, float, float, float], ...] = (
    (0.123, 0.0, 0.0, 0.0),
    (0.0, 0.0, -math.pi / 2.0, -3.0058060377846343),
    (0.0, 0.28502999999999995, 0.0, -1.793849405199772),
    (0.25575, -0.02198, math.pi / 2.0, 0.0),
    (0.0, 0.0, -math.pi / 2.0, 0.0),
    (0.0963, 0.0, math.pi / 2.0, 0.0),
)

PIPER_H_Q_LO: FloatArray = np.radians(
    np.array([-148.0, 4.0, -166.0, -128.0, -87.0, -120.0], dtype=np.float64)
)
PIPER_H_Q_HI: FloatArray = np.radians(
    np.array([148.0, 175.0, -4.0, 128.0, 87.0, 120.0], dtype=np.float64)
)

DATASET_HOME_JOINTS: tuple[float, ...] = (
    0.13058554,
    1.0785437,
    -1.0765889,
    -0.05326745,
    1.2567593,
    0.13599606,
)
PARK_JOINTS: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

# Safe flange manipulation envelope in Piper base frame (metres).
WS_X_MIN, WS_X_MAX = 0.115, 0.510
WS_Y_MIN, WS_Y_MAX = -0.350, 0.350
WS_R_MIN, WS_R_MAX = 0.130, 0.535
WS_Z_FLANGE_MIN, WS_Z_FLANGE_MAX = 0.125, 0.410

DEFAULT_CALIBRATION_DICT: dict[str, Any] = {
    "version": 1,
    "apriltag": {
        "family": "DICT_APRILTAG_36h11",
        "tag_id": 13,
        "tag_size_m": 0.1,
    },
    "wrist_camera": {
        "serial": "CP0T963000Z7",
        "width": 1280,
        "height": 720,
        "K": [
            [693.8111935872154, 0.0, 643.5300353601082],
            [0.0, 693.8111935872154, 358.8169508518615],
            [0.0, 0.0, 1.0],
        ],
        "dist": [-0.017680020547370983, 0.021610339851342822, 0.0, 0.0, 0.0],
        "T_flange_cam": [
            [0.030176094020146704, 0.9390650130085731, 0.3424124774199906, -0.06696202878413168],
            [-0.9994230172405267, 0.03368971892418787, -0.004316879503885096, 0.025178757697530623],
            [-0.015589610627886608, -0.3420846447621078, 0.9395398128118113, 0.04110553748616726],
            [0.0, 0.0, 0.0, 1.0],
        ],
    },
    "tcp": {
        "t_flange_tcp_m": [0.0, 0.0, 0.1403],
        "grasp_height_above_table_m": 0.021,
    },
    "table_plane_base": {
        "point_m": [0.36193062796716036, -0.2602373983590059, -0.008332251181555507],
        "normal": [-0.0037409672334223435, 0.019541704941137175, 0.999802043872762],
        "T_base_tag": [
            [0.4685665252204147, -0.8834202944278704, -0.0037409672334223435, 0.36193062796716036],
            [0.88329203199325, 0.46841574267442093, 0.019541704941137175, -0.2602373983590059],
            [-0.015511210787757771, -0.01246095533038104, 0.999802043872762, -0.008332251181555507],
            [0.0, 0.0, 0.0, 1.0],
        ],
    },
}


def wrap_pi(angle_rad: float) -> float:
    """Wrap angle in radians into [-pi, pi)."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def rpy_zyx_to_matrix(roll: float, pitch: float, yaw: float) -> FloatArray:
    """Build 3x3 rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def matrix_to_rpy_zyx(rot: FloatArray) -> tuple[float, float, float]:
    """Extract (roll, pitch, yaw) from 3x3 rotation matrix for ZYX order."""
    pitch = math.asin(max(-1.0, min(1.0, float(-rot[2, 0]))))
    cp = math.cos(pitch)
    if abs(cp) < 1e-9:
        roll = 0.0
        yaw = math.atan2(float(-rot[0, 1]), float(rot[1, 1]))
    else:
        roll = math.atan2(float(rot[2, 1]), float(rot[2, 2]))
        yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    return roll, pitch, yaw


def pose6_to_T(pose6: Sequence[float] | FloatArray) -> FloatArray:
    """Convert [x, y, z, roll, pitch, yaw] to a 4x4 homogeneous transform."""
    x, y, z, roll, pitch, yaw = (float(v) for v in pose6[:6])
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rpy_zyx_to_matrix(roll, pitch, yaw)
    transform[:3, 3] = [x, y, z]
    return transform


def T_to_pose6(transform: FloatArray) -> list[float]:
    """Convert a 4x4 homogeneous transform to [x, y, z, roll, pitch, yaw]."""
    roll, pitch, yaw = matrix_to_rpy_zyx(transform[:3, :3])
    return [
        float(transform[0, 3]),
        float(transform[1, 3]),
        float(transform[2, 3]),
        roll,
        pitch,
        yaw,
    ]


def inv_T(transform: FloatArray) -> FloatArray:
    """Invert a 4x4 rigid-body homogeneous transform."""
    out = np.eye(4, dtype=np.float64)
    rot = transform[:3, :3]
    out[:3, :3] = rot.T
    out[:3, 3] = -(rot.T @ transform[:3, 3])
    return out


def fk_T(joints_6d: Sequence[float] | FloatArray) -> FloatArray:
    """Compute 4x4 base-to-flange forward kinematics for Piper-H."""
    if len(joints_6d) < 6:
        raise ValueError(f"Expected at least 6 joint angles, got {len(joints_6d)}")
    acc = np.eye(4, dtype=np.float64)
    for (d_i, a_i, alpha_i, theta_off), q_i in zip(PIPER_H_MDH, joints_6d[:6], strict=True):
        theta = float(q_i) + theta_off
        ca, sa = math.cos(alpha_i), math.sin(alpha_i)
        ct, st = math.cos(theta), math.sin(theta)
        link = np.array(
            [
                [ct, -st, 0.0, a_i],
                [ca * st, ca * ct, -sa, -sa * d_i],
                [sa * st, sa * ct, ca, ca * d_i],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        acc = acc @ link
    return acc


def solve_ik_bounded(
    T_des: FloatArray,
    q_seed: Sequence[float] | FloatArray,
    pos_tol_m: float = 0.003,
    rot_tol_deg: float = 3.5,
) -> FloatArray | None:
    """Solve joint-bounded damped nonlinear least-squares IK for Piper-H."""
    p_des = np.asarray(T_des[:3, 3], dtype=np.float64)
    r_des = np.asarray(T_des[:3, :3], dtype=np.float64)

    def residual(q: FloatArray) -> FloatArray:
        cur = fk_T(q)
        dp = (cur[:3, 3] - p_des) * 12.0
        dr = Rotation.from_matrix(r_des.T @ cur[:3, :3]).as_rotvec()
        return np.concatenate([dp, dr])

    seeds = [
        np.asarray(q_seed[:6], dtype=np.float64),
        np.asarray(DATASET_HOME_JOINTS, dtype=np.float64),
    ]
    best_q: FloatArray | None = None
    best_score = float("inf")
    for raw_seed in seeds:
        q0 = np.clip(raw_seed, PIPER_H_Q_LO + 0.015, PIPER_H_Q_HI - 0.015)
        sol = least_squares(
            residual,
            q0,
            bounds=(PIPER_H_Q_LO, PIPER_H_Q_HI),
            ftol=1e-10,
            xtol=1e-10,
            max_nfev=260,
        )
        t_sol = fk_T(sol.x)
        pos_err = float(np.linalg.norm(t_sol[:3, 3] - p_des))
        rot_err_deg = math.degrees(
            float(np.linalg.norm(Rotation.from_matrix(r_des.T @ t_sol[:3, :3]).as_rotvec()))
        )
        if pos_err <= pos_tol_m and rot_err_deg <= rot_tol_deg:
            jump = float(np.linalg.norm(sol.x - np.asarray(q_seed[:6], dtype=np.float64)))
            score = pos_err * 100.0 + jump * 0.05
            if score < best_score:
                best_score = score
                best_q = np.asarray(sol.x, dtype=np.float64)
    return best_q


@dataclass(frozen=True)
class PiperHCalibration:
    """Calibrated wrist hand-eye, TCP offset, and tabletop plane model."""

    wrist_serial: str
    wrist_width: int
    wrist_height: int
    K_wrist: FloatArray
    dist_wrist: FloatArray
    T_flange_wrist: FloatArray
    t_flange_tcp: FloatArray
    p_table: FloatArray
    n_table: FloatArray
    T_base_tag: FloatArray
    tag_family: str
    tag_id: int
    tag_size_m: float

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> PiperHCalibration:
        wc = data["wrist_camera"]
        tcp = data["tcp"]
        tp = data["table_plane_base"]
        at = data.get("apriltag", {})
        n_raw = np.asarray(tp["normal"], dtype=np.float64)
        n_unit = n_raw / float(np.linalg.norm(n_raw))
        return cls(
            wrist_serial=str(wc.get("serial", "CP0T963000Z7")),
            wrist_width=int(wc["width"]),
            wrist_height=int(wc["height"]),
            K_wrist=np.asarray(wc["K"], dtype=np.float64),
            dist_wrist=np.asarray(wc["dist"], dtype=np.float64),
            T_flange_wrist=np.asarray(wc["T_flange_cam"], dtype=np.float64),
            t_flange_tcp=np.asarray(tcp["t_flange_tcp_m"], dtype=np.float64),
            p_table=np.asarray(tp["point_m"], dtype=np.float64),
            n_table=n_unit,
            T_base_tag=np.asarray(tp["T_base_tag"], dtype=np.float64),
            tag_family=str(at.get("family", "DICT_APRILTAG_36h11")),
            tag_id=int(at.get("tag_id", 13)),
            tag_size_m=float(at.get("tag_size_m", 0.1)),
        )

    @classmethod
    def load(cls, path: str | Path | None = None) -> PiperHCalibration:
        if path is not None:
            calib_path = Path(path)
            if calib_path.is_file():
                return cls.from_dict(json.loads(calib_path.read_text(encoding="utf-8")))
        return cls.from_dict(DEFAULT_CALIBRATION_DICT)

    def scaled_intrinsics(self, image_width: int, image_height: int) -> FloatArray:
        """Scale wrist camera intrinsics K if captured at a resolution other than calibrated."""
        sx = float(image_width) / float(self.wrist_width)
        sy = float(image_height) / float(self.wrist_height)
        k_scaled = self.K_wrist.copy()
        k_scaled[0, 0] *= sx
        k_scaled[0, 2] *= sx
        k_scaled[1, 1] *= sy
        k_scaled[1, 2] *= sy
        return k_scaled

    def table_z_at(self, x: float, y: float) -> float:
        """Tabletop base-frame Z height (m) at horizontal coordinates (x, y)."""
        nx, ny, nz = (float(v) for v in self.n_table)
        x0, y0, z0 = (float(v) for v in self.p_table)
        return float(z0 - (nx * (x - x0) + ny * (y - y0)) / nz)

    def height_above_table(self, point_base: Sequence[float] | FloatArray) -> float:
        """Signed perpendicular distance (m) of a 3D base point above the tabletop plane."""
        pt = np.asarray(point_base[:3], dtype=np.float64)
        return float(np.dot(pt - self.p_table, self.n_table))

    def tcp_position_from_joints(self, joints_6d: Sequence[float] | FloatArray) -> FloatArray:
        """Compute 3D gripper fingertip TCP position in base frame from 6 joint angles."""
        t_bf = fk_T(joints_6d)
        return np.asarray(t_bf[:3, 3] + t_bf[:3, :3] @ self.t_flange_tcp, dtype=np.float64)

    def tcp_to_flange_pose6(
        self,
        x_tcp: float,
        y_tcp: float,
        z_tcp: float,
        yaw_rad: float = 0.0,
        pitch_rad: float | None = None,
    ) -> list[float]:
        """Compute 6D flange pose placing gripper TCP at (x_tcp, y_tcp, z_tcp) with top-down orientation."""
        rx = math.pi
        if pitch_rad is None:
            r_xy = math.hypot(x_tcp, y_tcp)
            base_pitch = (
                math.radians(1.5)
                if r_xy <= 0.35
                else min(math.radians(15.0), math.radians(1.5) + (r_xy - 0.35) * 1.4)
            )
            # Smoothly add slight forward pitch at high Z transit (>0.17m TCP => >0.31m flange) so J5 stays <85 deg.
            high_z_pitch = max(0.0, (z_tcp - 0.175) * 2.2)
            pitch_rad = min(math.radians(20.0), base_pitch + high_z_pitch)
        rz = wrap_pi(math.pi + yaw_rad)
        r_bf = rpy_zyx_to_matrix(rx, pitch_rad, rz)
        p_tcp = np.array([x_tcp, y_tcp, z_tcp], dtype=np.float64)
        p_flange = p_tcp - (r_bf @ self.t_flange_tcp)
        return [float(p_flange[0]), float(p_flange[1]), float(p_flange[2]), rx, pitch_rad, rz]

    def camera_overhead_flange_pose6(
        self,
        x_target: float,
        y_target: float,
        z_flange: float = 0.315,
        pitch_deg: float = 7.0,
        yaw_rad: float = 0.0,
    ) -> list[float]:
        """Compute flange pose positioning the wrist camera above (x_target, y_target) at z_flange."""
        rx = math.pi
        ry = math.radians(pitch_deg)
        rz = wrap_pi(math.pi + yaw_rad)
        r_bf = rpy_zyx_to_matrix(rx, ry, rz)
        cam_offset = r_bf @ self.T_flange_wrist[:3, 3]
        fx = max(WS_X_MIN + 0.02, min(0.39, x_target - float(cam_offset[0]) - 0.035))
        fy = max(-0.26, min(0.26, y_target - float(cam_offset[1])))
        fz = max(0.24, min(0.345, z_flange))
        return [fx, fy, fz, rx, ry, rz]

    def wrist_ray_in_base(
        self,
        uv: tuple[float, float],
        joints_6d: Sequence[float] | FloatArray,
        image_size: tuple[int, int] | None = None,
    ) -> tuple[FloatArray, FloatArray]:
        """Return (camera_origin_base, unit_ray_dir_base) for wrist pixel (u, v)."""
        k_mat = (
            self.K_wrist
            if image_size is None
            else self.scaled_intrinsics(image_size[0], image_size[1])
        )
        pts = np.array([[[float(uv[0]), float(uv[1])]]], dtype=np.float64)
        norm_xy = cv2.undistortPoints(pts, k_mat, self.dist_wrist[:4]).reshape(2)
        ray_cam = np.array([float(norm_xy[0]), float(norm_xy[1]), 1.0], dtype=np.float64)
        ray_cam /= float(np.linalg.norm(ray_cam))

        t_bw = fk_T(joints_6d) @ self.T_flange_wrist
        origin = np.asarray(t_bw[:3, 3], dtype=np.float64)
        direction = np.asarray(t_bw[:3, :3] @ ray_cam, dtype=np.float64)
        direction /= float(np.linalg.norm(direction))
        return origin, direction

    def wrist_pixel_to_plane_3d(
        self,
        uv: tuple[float, float],
        joints_6d: Sequence[float] | FloatArray,
        height_above_table_m: float,
        image_size: tuple[int, int] | None = None,
    ) -> FloatArray:
        """Intersect wrist camera pixel ray with a plane parallel to the calibrated tabletop."""
        origin, direction = self.wrist_ray_in_base(uv, joints_6d, image_size=image_size)
        p_plane = self.p_table + float(height_above_table_m) * self.n_table
        denom = float(np.dot(direction, self.n_table))
        if abs(denom) < 1e-6:
            raise ValueError("Camera ray is nearly parallel to the tabletop plane")
        scale = float(np.dot(p_plane - origin, self.n_table)) / denom
        return np.asarray(origin + scale * direction, dtype=np.float64)

    def triangulate_wrist_rays_3d(
        self,
        uv1: tuple[float, float],
        joints1_6d: Sequence[float] | FloatArray,
        uv2: tuple[float, float],
        joints2_6d: Sequence[float] | FloatArray,
        image_size: tuple[int, int] | None = None,
    ) -> tuple[FloatArray, float]:
        """Triangulate a 3D base-frame point from two wrist camera viewpoints (returns point, ray_gap_m)."""
        o1, d1 = self.wrist_ray_in_base(uv1, joints1_6d, image_size=image_size)
        o2, d2 = self.wrist_ray_in_base(uv2, joints2_6d, image_size=image_size)
        w0 = o1 - o2
        b = float(np.dot(d1, d2))
        denom = 1.0 - b * b
        if denom < 1e-5:
            raise ValueError("Camera rays are nearly parallel; increase stereo baseline")
        d = float(np.dot(d1, w0))
        e = float(np.dot(d2, w0))
        s1 = (b * e - d) / denom
        s2 = (e - b * d) / denom
        p1 = o1 + s1 * d1
        p2 = o2 + s2 * d2
        midpoint = 0.5 * (p1 + p2)
        ray_gap = float(np.linalg.norm(p1 - p2))
        return np.asarray(midpoint, dtype=np.float64), ray_gap

    def validate_flange_pose6(
        self,
        pose6: Sequence[float],
        min_tcp_clearance_m: float = 0.008,
        label: str = "target",
    ) -> None:
        """Raise ValueError if flange pose violates workspace bounds or tabletop collision floor."""
        x, y, z = float(pose6[0]), float(pose6[1]), float(pose6[2])
        radius = math.hypot(x, y)
        if not (WS_X_MIN <= x <= WS_X_MAX):
            raise ValueError(f"[{label}] flange X={x:.3f}m outside [{WS_X_MIN}, {WS_X_MAX}]m")
        if not (WS_Y_MIN <= y <= WS_Y_MAX):
            raise ValueError(f"[{label}] flange Y={y:.3f}m outside [{WS_Y_MIN}, {WS_Y_MAX}]m")
        if not (WS_R_MIN <= radius <= WS_R_MAX):
            raise ValueError(f"[{label}] flange R={radius:.3f}m outside [{WS_R_MIN}, {WS_R_MAX}]m")
        if not (WS_Z_FLANGE_MIN <= z <= WS_Z_FLANGE_MAX):
            raise ValueError(
                f"[{label}] flange Z={z:.3f}m outside [{WS_Z_FLANGE_MIN}, {WS_Z_FLANGE_MAX}]m"
            )
        t_bf = pose6_to_T(pose6)
        p_tcp = t_bf[:3, 3] + t_bf[:3, :3] @ self.t_flange_tcp
        clearance = self.height_above_table(p_tcp)
        if clearance < min_tcp_clearance_m:
            raise ValueError(
                f"[{label}] TCP clearance {clearance * 1000:.1f}mm below minimum "
                f"{min_tcp_clearance_m * 1000:.1f}mm"
            )
