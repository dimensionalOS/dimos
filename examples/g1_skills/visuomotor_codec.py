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

"""Deployable observation, goal, and continuous 10 Hz action codecs for visuomotor G1 skills.

All encoded inputs come strictly from onboard cameras, joint/Dex1 encoders, pelvis IMU,
and high-level semantic goals (zero simulator ground-truth poses). Rotations use the
continuous 6D Gram-Schmidt representation (Zhou et al., CVPR 2019) so regression and
temporal ensembling never suffer from quaternion double-cover sign flips.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.onboard_workspace import HEAD_RGBD, simulated_head_mount
from dimos.robot.unitree.g1.skill_control import (
    SkillAction,
    SkillGoal,
    SkillProprioception,
    SkillSensorPacket,
    wrist_to_grip,
)

# Canonical image resolution fed into visuomotor policies and stored in demo shards.
# Preserves the 4:3 aspect ratio of the onboard head RGB-D and Dex1 wrist cameras.
DEFAULT_IMAGE_SIZE: tuple[int, int] = (160, 120)  # (width, height)
DEPTH_MIN_M: float = 0.10
DEPTH_MAX_M: float = 2.50

PROPRIO_DIM: int = 44
GOAL_DIM: int = 14
CONTINUOUS_ACTION_DIM: int = 25
ACTION_DIM: int = 26  # 25 continuous + 1 binary done flag

_VERBS: tuple[str, ...] = ("pick", "place", "carry")
_BOTTLE_FAMILIES: tuple[str, ...] = ("amber", "chestnut", "wine")
_NUM_TOTE_SLOTS: int = 6


def quat_wxyz_to_rot6d(quat_wxyz: NDArray[Any]) -> NDArray[np.float64]:
    """Convert unit WXYZ quaternion(s) ``(..., 4)`` to continuous 6D rotation ``(..., 6)``."""
    q = np.asarray(quat_wxyz, dtype=np.float64)
    lead = q.shape[:-1]
    q_flat = q.reshape(-1, 4)
    norms = np.linalg.norm(q_flat, axis=-1, keepdims=True)
    q_unit = q_flat / np.maximum(norms, 1e-8)
    mats = Rotation.from_quat(q_unit, scalar_first=True).as_matrix()  # (N, 3, 3)
    # First two columns concatenated: [c0_x, c0_y, c0_z, c1_x, c1_y, c1_z].
    r6 = np.concatenate([mats[:, :, 0], mats[:, :, 1]], axis=-1)
    return np.asarray(r6.reshape(*lead, 6), dtype=np.float64)


def rot6d_to_quat_wxyz(rot6d: NDArray[Any]) -> NDArray[np.float64]:
    """Orthonormalize continuous 6D rotation(s) ``(..., 6)`` into unit WXYZ quaternions ``(..., 4)``."""
    r = np.asarray(rot6d, dtype=np.float64)
    lead = r.shape[:-1]
    r_flat = r.reshape(-1, 6)
    a1 = r_flat[:, 0:3]
    a2 = r_flat[:, 3:6]

    n1 = np.linalg.norm(a1, axis=-1, keepdims=True)
    b1 = np.where(n1 > 1e-8, a1 / np.maximum(n1, 1e-8), np.array([[1.0, 0.0, 0.0]]))

    proj = np.sum(b1 * a2, axis=-1, keepdims=True) * b1
    b2_raw = a2 - proj
    n2 = np.linalg.norm(b2_raw, axis=-1, keepdims=True)
    # Fallback perpendicular vector if a1 and a2 are nearly collinear.
    fallback = np.where(
        np.abs(b1[:, 0:1]) < 0.9,
        np.array([[1.0, 0.0, 0.0]]),
        np.array([[0.0, 1.0, 0.0]]),
    )
    fallback = fallback - np.sum(b1 * fallback, axis=-1, keepdims=True) * b1
    fallback = fallback / np.maximum(np.linalg.norm(fallback, axis=-1, keepdims=True), 1e-8)
    b2 = np.where(n2 > 1e-8, b2_raw / np.maximum(n2, 1e-8), fallback)

    b3 = np.cross(b1, b2)
    mats = np.stack([b1, b2, b3], axis=-1)  # (N, 3, 3), columns = b1, b2, b3
    quats = Rotation.from_matrix(mats).as_quat(scalar_first=True)
    # Canonicalize hemisphere (w >= 0) for neat diagnostics; mathematically identical rotation.
    flip = quats[:, 0:1] < 0.0
    quats = np.where(flip, -quats, quats)
    return np.asarray(quats.reshape(*lead, 4), dtype=np.float64)


def encode_proprio(proprio: SkillProprioception) -> NDArray[np.float32]:
    """Encode deployable robot proprioception into a fixed 44D float32 vector.

    Layout (44D):
      [0:6]   left/right Dex1 grip pad midpoints in pelvis frame (m)
      [6:18]  left/right wrist continuous 6D orientations in pelvis frame
      [18:20] left/right commanded/measured jaw openings in [0, 1]
      [20:22] left/right Dex1 finger shaft positions (rad, 0.0 if unavailable)
      [22:24] left/right Dex1 finger motor efforts (Nm, 0.0 if unavailable)
      [24:27] waist yaw, roll, pitch joint angles (rad)
      [27:41] left (7) + right (7) arm joint angles (rad)
      [41:44] unit gravity vector in pelvis frame from onboard IMU
    """
    grips = np.asarray(proprio.grips, dtype=np.float64).reshape(6)
    rot6d = quat_wxyz_to_rot6d(proprio.wrist_quat).reshape(12)
    openings = np.asarray(proprio.openings, dtype=np.float64).reshape(2)
    shafts = np.nan_to_num(
        np.asarray(proprio.finger_shaft_rad, dtype=np.float64).reshape(2), nan=0.0
    )
    efforts = np.nan_to_num(
        np.asarray(proprio.finger_effort, dtype=np.float64).reshape(2), nan=0.0
    )

    enc = np.asarray(proprio.encoder_q, dtype=np.float64).reshape(-1)
    if enc.size >= 29:
        waist = enc[12:15]
        arms = enc[15:29]
    else:
        waist = np.array([0.0, 0.0, float(proprio.torso_pitch)], dtype=np.float64)
        arms = np.zeros(14, dtype=np.float64)

    if proprio.pelvis_quat_wxyz is not None and np.isfinite(proprio.pelvis_quat_wxyz).all():
        q = np.asarray(proprio.pelvis_quat_wxyz, dtype=np.float64)
        q = q / max(float(np.linalg.norm(q)), 1e-8)
        rot = Rotation.from_quat(q, scalar_first=True)
        gravity_pelvis = np.asarray(
            rot.inv().apply(np.array([0.0, 0.0, -1.0], dtype=np.float64)), dtype=np.float64
        )
    else:
        gravity_pelvis = np.array([0.0, 0.0, -1.0], dtype=np.float64)

    vec = np.concatenate(
        [grips, rot6d, openings, shafts, efforts, waist, arms, gravity_pelvis], axis=0
    )
    assert vec.shape == (PROPRIO_DIM,)
    return np.asarray(vec, dtype=np.float32)


def encode_goal(goal: SkillGoal) -> NDArray[np.float32]:
    """Encode purely semantic skill goal conditioning into a fixed 14D float32 vector.

    Layout (14D):
      [0:3]   verb one-hot: (pick, place, carry)
      [3:5]   hand one-hot: (left, right); [1, 1] for bimanual carry
      [5:8]   bottle family one-hot from target_id: (amber, chestnut, wine)
      [8:14]  tote slot index one-hot (0..5) when provided in metadata["slot_idx"]
    """
    vec = np.zeros(GOAL_DIM, dtype=np.float32)
    if goal.verb in _VERBS:
        vec[_VERBS.index(goal.verb)] = 1.0
    if goal.hand == 0:
        vec[3] = 1.0
    elif goal.hand == 1:
        vec[4] = 1.0
    elif goal.verb == "carry":
        vec[3] = 1.0
        vec[4] = 1.0

    target_lower = str(goal.target_id or "").lower()
    for i, family in enumerate(_BOTTLE_FAMILIES):
        if family in target_lower:
            vec[5 + i] = 1.0
            break

    slot_idx = goal.metadata.get("slot_idx") if goal.metadata else None
    if slot_idx is not None:
        idx = int(slot_idx)
        if 0 <= idx < _NUM_TOTE_SLOTS:
            vec[8 + idx] = 1.0
    return vec


def action_to_vec(action: SkillAction) -> NDArray[np.float32]:
    """Encode a 10 Hz ``SkillAction`` into a 26D float32 vector (25 continuous + 1 done).

    Uses pelvis-frame Dex1 grip pad midpoints and continuous 6D wrist rotations.
    """
    grips = wrist_to_grip(action.wrists, action.wrist_quat).reshape(6)
    rot6d = quat_wxyz_to_rot6d(action.wrist_quat).reshape(12)
    openings = np.asarray(action.openings, dtype=np.float64).reshape(2)
    pitch = np.array([float(action.pitch)], dtype=np.float64)
    yaw = np.array([0.0 if action.yaw is None else float(action.yaw)], dtype=np.float64)
    drive = np.asarray(action.drive, dtype=np.float64).reshape(3)
    done = np.array([1.0 if action.done else 0.0], dtype=np.float64)
    vec = np.concatenate([grips, rot6d, openings, pitch, yaw, drive, done], axis=0)
    assert vec.shape == (ACTION_DIM,)
    return np.asarray(vec, dtype=np.float32)


def vec_to_action(
    vec: NDArray[Any],
    *,
    emit_yaw: bool = True,
    done: bool | None = None,
    done_threshold: float = 0.5,
) -> SkillAction:
    """Decode a 25D or 26D action vector back into an executable ``SkillAction``."""
    arr = np.asarray(vec, dtype=np.float64).reshape(-1)
    if arr.size not in (CONTINUOUS_ACTION_DIM, ACTION_DIM):
        raise ValueError(f"Expected 25D or 26D action vector, got shape {arr.shape}")
    grips = arr[0:6].reshape(2, 3)
    rot6d = arr[6:18].reshape(2, 6)
    quats = rot6d_to_quat_wxyz(rot6d)
    openings = (
        float(np.clip(arr[18], 0.0, 1.0)),
        float(np.clip(arr[19], 0.0, 1.0)),
    )
    pitch = float(np.clip(arr[20], -0.6, 0.75))
    yaw: float | None = float(np.clip(arr[21], -0.9, 0.9)) if emit_yaw else None
    drive = np.asarray(arr[22:25], dtype=np.float64)
    is_done = bool(done) if done is not None else (
        bool(arr[25] >= done_threshold) if arr.size == ACTION_DIM else False
    )
    return SkillAction.from_grips(
        grips=grips,
        wrist_quat=quats,
        openings=openings,
        pitch=pitch,
        yaw=yaw,
        drive=drive,
        done=is_done,
    )


def resize_rgb(
    rgb: NDArray[np.uint8] | None, size: tuple[int, int] = DEFAULT_IMAGE_SIZE
) -> NDArray[np.uint8]:
    """Resize an RGB uint8 image to ``(height, width, 3)`` using area downsampling."""
    width, height = size
    if rgb is None or rgb.size == 0:
        return np.zeros((height, width, 3), dtype=np.uint8)
    if rgb.shape[1] == width and rgb.shape[0] == height:
        return np.asarray(rgb, dtype=np.uint8)
    interp = cv2.INTER_AREA if rgb.shape[1] >= width else cv2.INTER_LINEAR
    return np.asarray(cv2.resize(rgb, (width, height), interpolation=interp), dtype=np.uint8)


def resize_depth_mm(
    depth_m: NDArray[np.float32] | None, size: tuple[int, int] = DEFAULT_IMAGE_SIZE
) -> NDArray[np.uint16]:
    """Resize metric float32 depth (meters) to ``(height, width)`` uint16 millimeters.

    Uses nearest-neighbor interpolation so zero (no-return) pixels never bleed fake
    intermediate depth halos along bottle and tote silhouettes.
    """
    width, height = size
    if depth_m is None or depth_m.size == 0:
        return np.zeros((height, width), dtype=np.uint16)
    d = np.nan_to_num(depth_m, nan=0.0, posinf=0.0, neginf=0.0)
    if d.shape[1] != width or d.shape[0] != height:
        d = cv2.resize(d, (width, height), interpolation=cv2.INTER_NEAREST)
    mm = np.clip(np.rint(d * 1000.0), 0.0, 65535.0).astype(np.uint16)
    return mm


def depth_mm_to_channels(depth_mm: NDArray[np.uint16]) -> NDArray[np.float32]:
    """Convert uint16 millimeter depth ``(..., H, W)`` to 2 float32 channels: ``[norm_depth, valid_mask]``."""
    depth_m = depth_mm.astype(np.float32) * 0.001
    valid = ((depth_m >= DEPTH_MIN_M) & (depth_m <= DEPTH_MAX_M)).astype(np.float32)
    norm = np.clip((depth_m - DEPTH_MIN_M) / (DEPTH_MAX_M - DEPTH_MIN_M), 0.0, 1.0) * valid
    return np.stack([norm, valid], axis=-3)


@lru_cache(maxsize=1)
def _head_camera_mount() -> tuple[NDArray[np.float64], Rotation, KeypointKinematics]:
    """Cached torso_link -> head camera_optical rigid mount and G1 FK solver."""
    reg = simulated_head_mount("camera_optical")
    origin = np.asarray(reg.origin_m, dtype=np.float64)
    rot = Rotation.from_quat(reg.rotation_xyzw)
    return origin, rot, KeypointKinematics()


def _head_camera_world_pose(
    proprio: SkillProprioception,
) -> tuple[NDArray[np.float64], Rotation] | None:
    """Compute world-frame head camera optical pose strictly from onboard odom + encoders."""
    if (
        proprio.pelvis_pos is None
        or proprio.pelvis_quat_wxyz is None
        or not np.isfinite(proprio.pelvis_pos).all()
        or not np.isfinite(proprio.pelvis_quat_wxyz).all()
    ):
        return None
    cam_origin_t, cam_rot_t, kk = _head_camera_mount()
    enc = np.asarray(proprio.encoder_q, dtype=np.float64).reshape(-1)
    q_full = enc[:29] if enc.size >= 29 else np.zeros(29, dtype=np.float64)
    loc = kk.local(q_full)
    pel_pos = np.asarray(proprio.pelvis_pos, dtype=np.float64)
    pel_q = np.asarray(proprio.pelvis_quat_wxyz, dtype=np.float64)
    pel_rot = Rotation.from_quat(pel_q / max(float(np.linalg.norm(pel_q)), 1e-8), scalar_first=True)
    torso_pos_w = pel_pos + pel_rot.apply(loc.positions[1])
    torso_rot_w = pel_rot * Rotation.from_quat(loc.orientations[1], scalar_first=True)
    cam_pos_w = torso_pos_w + torso_rot_w.apply(cam_origin_t)
    cam_rot_w = torso_rot_w * cam_rot_t
    return cam_pos_w, cam_rot_w


def project_world_point_to_head_uv(
    point_world: NDArray[Any] | tuple[float, float, float] | list[float],
    proprio: SkillProprioception,
    *,
    intrinsics: tuple[float, float, float, float] | None = None,
) -> tuple[float, float] | None:
    """Project a 3D world point to resolution-independent head-camera ``(u_norm, v_norm)`` in ``[0, 1]^2``.

    Uses strictly onboard odometry + waist/torso FK + calibrated intrinsics.
    Returns ``None`` if the point lies behind the camera or outside the image margin.
    """
    pose = _head_camera_world_pose(proprio)
    if pose is None:
        return None
    cam_pos_w, cam_rot_w = pose
    pt_w = np.asarray(point_world, dtype=np.float64).reshape(3)
    if not np.isfinite(pt_w).all():
        return None
    pc = cam_rot_w.inv().apply(pt_w - cam_pos_w)
    if float(pc[2]) <= 0.08:
        return None
    if intrinsics is not None:
        fx, fy, cx, cy = intrinsics
        w_intr = max(1.0, 2.0 * float(cx))
        h_intr = max(1.0, 2.0 * float(cy))
    else:
        fx, fy, cx, cy = (
            float(HEAD_RGBD.fx),
            float(HEAD_RGBD.fy),
            float(HEAD_RGBD.cx),
            float(HEAD_RGBD.cy),
        )
        w_intr, h_intr = float(HEAD_RGBD.width), float(HEAD_RGBD.height)
    u_norm = (fx * (float(pc[0]) / float(pc[2])) + cx) / w_intr
    v_norm = (fy * (float(pc[1]) / float(pc[2])) + cy) / h_intr
    if -0.15 <= u_norm <= 1.15 and -0.15 <= v_norm <= 1.15:
        return (float(np.clip(u_norm, 0.0, 1.0)), float(np.clip(v_norm, 0.0, 1.0)))
    return None


def _detect_blue_tote_uv_onboard(
    sensors: SkillSensorPacket | None,
) -> tuple[tuple[float, float], float] | None:
    """Purely onboard RGB-D blue-tote centroid detector (zero simulator ground truth)."""
    if sensors is None or sensors.head_rgb is None or sensors.head_rgb.size == 0:
        return None
    rgb = np.asarray(sensors.head_rgb)
    h, w = rgb.shape[:2]
    r = rgb[:, :, 0].astype(np.float32)
    g = rgb[:, :, 1].astype(np.float32)
    b = rgb[:, :, 2].astype(np.float32)
    mask = (b > 70.0) & (b > 1.25 * r + 15.0) & (b > 1.12 * g + 8.0)
    depth_m: NDArray[np.float32] | None = None
    if sensors.head_depth is not None and sensors.head_depth.shape[:2] == (h, w):
        depth_m = np.asarray(sensors.head_depth, dtype=np.float32)
        valid_d = (depth_m >= 0.25) & (depth_m <= 1.45)
        if int((mask & valid_d).sum()) >= 25:
            mask = mask & valid_d
    ys, xs = np.nonzero(mask)
    if xs.size < 25:
        return None
    u_norm = float(np.median(xs)) / float(w)
    v_norm = float(np.median(ys)) / float(h)
    med_z = 0.65
    if depth_m is not None:
        zs = depth_m[ys, xs]
        zs = zs[(zs >= 0.25) & (zs <= 1.45)]
        if zs.size > 0:
            med_z = float(np.median(zs))
    return (u_norm, v_norm), med_z


def resolve_deployable_goal_uv(
    goal: SkillGoal,
    proprio: SkillProprioception,
    sensors: SkillSensorPacket | None,
) -> tuple[float, float] | None:
    """Resolve a 2D spatial goal ``(u_norm, v_norm)`` strictly from onboard data & semantic goals.

    Zero access to simulator privileged state:
      1. Explicit 2D click/detector ``metadata["target_uv_norm"]`` if provided.
      2. Explicit 3D world goal ``metadata["target_world_xyz"]`` or SetDownTote ``goal_xy_m``
         projected through onboard odom + waist FK + head camera intrinsics.
      3. Onboard RGB-D blue-tote centroid (+ slot offset for ``Place``).
      4. Spatial Desktop ``offer.position`` (``goal.target_pos_pelvis``) projected onboard.
    """
    meta = goal.metadata or {}
    intr = sensors.head_intrinsics if sensors is not None else None

    raw_uv = meta.get("target_uv_norm")
    if raw_uv is not None and len(raw_uv) >= 2:
        u, v = float(raw_uv[0]), float(raw_uv[1])
        if 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0:
            return (u, v)

    raw_wxyz = meta.get("target_world_xyz")
    if raw_wxyz is not None and len(raw_wxyz) >= 3:
        return project_world_point_to_head_uv(
            (float(raw_wxyz[0]), float(raw_wxyz[1]), float(raw_wxyz[2])),
            proprio,
            intrinsics=intr,
        )

    subskill = str(meta.get("subskill", "")).lower()
    if subskill == "set_down_tote" and "goal_xy_m" in meta:
        gx, gy = float(meta["goal_xy_m"][0]), float(meta["goal_xy_m"][1])
        gz = float(meta.get("dest_height_m", 0.777)) + 0.04
        return project_world_point_to_head_uv((gx, gy, gz), proprio, intrinsics=intr)

    if subskill == "grasp_tote" or (goal.verb == "carry" and subskill == ""):
        det = _detect_blue_tote_uv_onboard(sensors)
        if det is not None:
            return det[0]

    if goal.verb == "place":
        det = _detect_blue_tote_uv_onboard(sensors)
        if det is not None:
            (tu, tv), tz = det
            slot_xy = meta.get("slot_local_xy")
            if slot_xy is not None and len(slot_xy) >= 2:
                pose = _head_camera_world_pose(proprio)
                if pose is not None and proprio.pelvis_quat_wxyz is not None:
                    cam_pos_w, cam_rot_w = pose
                    if intr is not None:
                        fx, fy, cx, cy = intr
                        w_intr, h_intr = max(1.0, 2.0 * float(cx)), max(1.0, 2.0 * float(cy))
                    else:
                        fx, fy, cx, cy = (
                            float(HEAD_RGBD.fx),
                            float(HEAD_RGBD.fy),
                            float(HEAD_RGBD.cx),
                            float(HEAD_RGBD.cy),
                        )
                        w_intr, h_intr = float(HEAD_RGBD.width), float(HEAD_RGBD.height)
                    u_px = tu * w_intr
                    v_px = tv * h_intr
                    pc_tote = np.array(
                        [(u_px - cx) * tz / fx, (v_px - cy) * tz / fy, tz], dtype=np.float64
                    )
                    tote_w = cam_pos_w + cam_rot_w.apply(pc_tote)
                    # Tote local frame aligned to robot heading (+x_tote = robot right, +y_tote = robot fwd).
                    pel_rot = Rotation.from_quat(proprio.pelvis_quat_wxyz, scalar_first=True)
                    fwd = pel_rot.apply(np.array([1.0, 0.0, 0.0], dtype=np.float64))
                    pyaw = float(np.arctan2(float(fwd[1]), float(fwd[0])))
                    tote_rot_est = Rotation.from_euler("z", pyaw - 0.5 * np.pi)
                    slot_w = tote_w + tote_rot_est.apply(
                        np.array([float(slot_xy[0]), float(slot_xy[1]), 0.0], dtype=np.float64)
                    )
                    proj = project_world_point_to_head_uv(slot_w, proprio, intrinsics=intr)
                    if proj is not None:
                        return proj
            return (tu, tv)

    if goal.target_pos_pelvis is not None and np.isfinite(goal.target_pos_pelvis).all():
        return project_world_point_to_head_uv(goal.target_pos_pelvis, proprio, intrinsics=intr)
    return None


def compute_teacher_goal_uv(
    skill: str,
    goal: SkillGoal,
    proprio: SkillProprioception,
    privileged: Any,
    *,
    intrinsics: tuple[float, float, float, float] | None = None,
) -> tuple[float, float] | None:
    """Compute ground-truth 2D spatial goal ``(u_norm, v_norm)`` during offline teacher demo collection."""
    if privileged is None:
        return None
    meta = goal.metadata or {}
    pt_w: NDArray[np.float64] | None = None
    if skill == "pick":
        snap = privileged.bottles.get(goal.target_id)
        if snap is not None:
            pt_w = np.asarray(snap.pos_world, dtype=np.float64) + np.array([0.0, 0.0, 0.095])
    elif skill == "place":
        t_rot = Rotation.from_quat(privileged.tote.quat_wxyz_world, scalar_first=True)
        slot_xy = meta.get("slot_local_xy", (0.0, 0.0))
        pt_w = np.asarray(privileged.tote.pos_world, dtype=np.float64) + t_rot.apply(
            np.array([float(slot_xy[0]), float(slot_xy[1]), 0.060], dtype=np.float64)
        )
    elif skill == "grasp_tote":
        pt_w = np.asarray(privileged.tote.pos_world, dtype=np.float64) + np.array([0.0, 0.0, 0.092])
    elif skill == "set_down_tote":
        gxy = meta.get("goal_xy_m", (1.253, 0.520))
        pt_w = np.array([float(gxy[0]), float(gxy[1]), float(privileged.dest_height_m) + 0.04])
    elif skill == "carry":
        pt_w = np.asarray(privileged.tote.pos_world, dtype=np.float64) + np.array([0.0, 0.0, 0.092])
    if pt_w is None:
        return None
    return project_world_point_to_head_uv(pt_w, proprio, intrinsics=intrinsics)


def render_spatial_goal_heatmap_np(
    uv_norm: tuple[float, float] | None,
    size: tuple[int, int] = DEFAULT_IMAGE_SIZE,
    *,
    sigma_norm: float = 0.045,
) -> NDArray[np.float32]:
    """Render a ``(1, H, W)`` float32 2D Gaussian goal heatmap in ``[0, 1]``."""
    w, h = int(size[0]), int(size[1])
    if uv_norm is None or uv_norm[0] < 0.0 or uv_norm[1] < 0.0:
        return np.zeros((1, h, w), dtype=np.float32)
    u, v = float(uv_norm[0]), float(uv_norm[1])
    xs = (np.arange(w, dtype=np.float32) + 0.5) / float(w)
    ys = (np.arange(h, dtype=np.float32) + 0.5) / float(h)
    dx2 = (xs[None, :] - u) ** 2
    dy2 = (ys[:, None] - v) ** 2
    s2 = max(1e-5, float(sigma_norm) ** 2)
    gmap = np.exp(-0.5 * (dx2 + dy2) / s2).astype(np.float32)
    return gmap[None, :, :]


@dataclass(frozen=True)
class EncodedObservation:
    """Compact preprocessed multi-camera + proprioception observation for one 10 Hz step."""

    head_rgb: NDArray[np.uint8]  # (H, W, 3)
    head_depth_mm: NDArray[np.uint16]  # (H, W)
    left_wrist_rgb: NDArray[np.uint8]  # (H, W, 3)
    right_wrist_rgb: NDArray[np.uint8]  # (H, W, 3)
    proprio: NDArray[np.float32]  # (44,)
    goal: NDArray[np.float32]  # (14,)


def encode_observation(
    proprio: SkillProprioception,
    sensors: SkillSensorPacket | None,
    goal: SkillGoal,
    *,
    image_size: tuple[int, int] = DEFAULT_IMAGE_SIZE,
) -> EncodedObservation:
    """Preprocess one 10 Hz step into compact multi-camera + proprioception arrays."""
    pkt = sensors if sensors is not None else SkillSensorPacket()
    return EncodedObservation(
        head_rgb=resize_rgb(pkt.head_rgb, image_size),
        head_depth_mm=resize_depth_mm(pkt.head_depth, image_size),
        left_wrist_rgb=resize_rgb(pkt.left_wrist_rgb, image_size),
        right_wrist_rgb=resize_rgb(pkt.right_wrist_rgb, image_size),
        proprio=encode_proprio(proprio),
        goal=encode_goal(goal),
    )


@dataclass
class NormalizerStats:
    """Channel-wise z-score normalization statistics saved inside model checkpoints."""

    proprio_mean: NDArray[np.float32]
    proprio_std: NDArray[np.float32]
    action_mean: NDArray[np.float32]
    action_std: NDArray[np.float32]

    @classmethod
    def fit(
        cls,
        proprio: NDArray[np.float32],
        actions_cont: NDArray[np.float32],
        *,
        min_std: float = 1e-2,
    ) -> NormalizerStats:
        p = np.asarray(proprio, dtype=np.float64).reshape(-1, PROPRIO_DIM)
        a = np.asarray(actions_cont, dtype=np.float64).reshape(-1, CONTINUOUS_ACTION_DIM)
        p_mean = p.mean(axis=0).astype(np.float32)
        p_std = np.maximum(p.std(axis=0), min_std).astype(np.float32)
        a_mean = a.mean(axis=0).astype(np.float32)
        a_std = np.maximum(a.std(axis=0), min_std).astype(np.float32)
        return cls(
            proprio_mean=p_mean,
            proprio_std=p_std,
            action_mean=a_mean,
            action_std=a_std,
        )

    def to_dict(self) -> dict[str, list[float]]:
        return {
            "proprio_mean": self.proprio_mean.tolist(),
            "proprio_std": self.proprio_std.tolist(),
            "action_mean": self.action_mean.tolist(),
            "action_std": self.action_std.tolist(),
        }

    @classmethod
    def from_dict(cls, payload: dict[str, Any]) -> NormalizerStats:
        return cls(
            proprio_mean=np.asarray(payload["proprio_mean"], dtype=np.float32),
            proprio_std=np.asarray(payload["proprio_std"], dtype=np.float32),
            action_mean=np.asarray(payload["action_mean"], dtype=np.float32),
            action_std=np.asarray(payload["action_std"], dtype=np.float32),
        )
