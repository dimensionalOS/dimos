"""Vectorized differentiable NablaEngine GPU environment for standing tote skills.

Supports both Stage C standing bimanual manipulation teachers:
- ``grasp_tote``: reach around the loaded 6-bottle tote on Desk 10, clamp both Dex1
  jaws onto the WestGrip / EastGrip rim handles, lift >= 8 cm clear with 6/6 bottles
  upright, and tuck smoothly into the canonical carry band.
- ``set_down_tote``: starting from wide randomized Desk-11 arrival standoffs holding
  the loaded 6-bottle tote, lower gently onto randomized ``goal_xy_m``, keep all 6
  bottles upright, open both Dex1 jaws, and withdraw cleanly to zero robot contact.

Uses exact ``SONIC_KP`` / ``SONIC_KD``, exact Dex1 convex hulls & mimic equalities,
5x 50 Hz interpolated sub-chunks per 10 Hz decision (matching ``SkillChunkExecutor``),
per-world pad friction DR (``foot_pairs``), and pelvis sway perturbations so trained
teachers transfer zero-shot into ``G1SkillHarness`` (frozen SONIC v1.1 + Dex1).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Literal

import mujoco
from nablaengine import torch_ffi
import numpy as np
import torch

TaskMode = Literal["grasp_tote", "set_down_tote"]

# Comfortable forward-ready upper-body center posture (waist[3], left_arm[7], right_arm[7]).
# Keeps both hands high ABOVE Desk 10 (z ~ 0.88 m) in SONIC's natural elbow-down manifold.
READY_UPPER_DDS = np.array(
    [
        0.0,
        0.0,
        0.05,  # waist_yaw, waist_roll, waist_pitch center
        -0.55,
        0.25,
        0.12,
        0.65,
        0.0,
        0.0,
        0.0,  # left arm
        -0.55,
        -0.25,
        -0.12,
        0.65,
        0.0,
        0.0,
        0.0,  # right arm
    ],
    dtype=np.float32,
)

# Full physical per-joint half-range around READY_UPPER_DDS covering the real 66-deg
# oblique rim-pinch wrist angles (wrist_roll +-1.52, wrist_pitch +1.15, wrist_yaw +-1.19,
# elbow +1.55, waist_pitch -0.28) verified from passing G1SkillHarness trajectories.
ACTION_HALF_RANGE_DDS = np.array(
    [
        0.0,
        0.0,
        0.52,  # waist_pitch in [-0.47, 0.57] (clamped to [-0.45, 0.52] matching MotionWristRetargeter)
        1.35,
        0.75,
        1.10,
        1.20,
        1.85,
        1.55,
        1.55,  # left arm + full wrist articulation
        1.35,
        0.75,
        1.10,
        1.20,
        1.85,
        1.55,
        1.55,  # right arm + full wrist articulation
    ],
    dtype=np.float32,
)
# Verified real G1SkillHarness rim-clamped carry postures (P10 low -> P90 high, exact span=0.280 m).
# Interpolating along (CARRY_HIGH - CARRY_LOW) keeps forearm pitch constant so wrists translate
# cleanly vertically across tote_z in [0.85, 0.94] m with 100% 4-pad rim clamping!
CARRY_LOW_UPPER_DDS = np.array(
    [
        0.0, 0.0, -0.155,
        -1.234, 0.322, 0.002, 1.143, -1.455, 0.968, 1.140,
        -1.234, -0.322, -0.002, 1.143, 1.455, 0.968, -1.140,
    ],
    dtype=np.float32,
)
CARRY_UPPER_DDS = np.array(
    [
        0.0, 0.0, -0.151,
        -1.308, 0.323, 0.000, 1.211, -1.449, 0.983, 1.142,
        -1.308, -0.323, 0.000, 1.211, 1.449, 0.983, -1.142,
    ],
    dtype=np.float32,
)
CARRY_HIGH_UPPER_DDS = np.array(
    [
        0.0, 0.0, -0.165,
        -1.367, 0.332, 0.003, 1.272, -1.470, 0.968, 1.161,
        -1.367, -0.332, -0.003, 1.272, 1.470, 0.968, -1.161,
    ],
    dtype=np.float32,
)
DEFAULT_UPPER_DDS = np.array(
    [
        0.0,
        0.0,
        0.0,  # waist_yaw, waist_roll, waist_pitch
        0.2,
        0.2,
        0.0,
        0.6,
        0.0,
        0.0,
        0.0,  # left arm
        0.2,
        -0.2,
        0.0,
        0.6,
        0.0,
        0.0,
        0.0,  # right arm
    ],
    dtype=np.float32,
)
# Verified real G1SkillHarness SONIC relaxed standing start pose (grips_z ~ -0.20 m, waist_pitch ~ +0.15).
SONIC_STAND_UPPER_DDS = np.array(
    [
        0.0,
        0.0,
        0.153,
        -0.015,
        0.297,
        -0.628,
        0.994,
        -0.187,
        -0.044,
        0.145,
        -0.015,
        -0.297,
        0.628,
        0.994,
        0.187,
        -0.044,
        -0.145,
    ],
    dtype=np.float32,
)

# Exact Dex1 opening [0, 1] -> finger_1_joint slide position (m) from Dex1Calibration.
_FULL_STROKE_RAD = math.radians(322.0)
_FINGER_CLOSED_M = -0.02
_FINGER_OPEN_M = 0.0245
_CMD_CLOSED_RAD = 0.5
_CMD_OPEN_RAD = 5.4
_M_PER_RAD = (_FINGER_OPEN_M - _FINGER_CLOSED_M) / _FULL_STROKE_RAD
DEX1_SLIDE_CLOSED_M = _FINGER_CLOSED_M + _CMD_CLOSED_RAD * _M_PER_RAD  # -0.01604 m
DEX1_SLIDE_OPEN_M = _FINGER_CLOSED_M + _CMD_OPEN_RAD * _M_PER_RAD  # +0.02276 m

# Exact 6 bottle slots in tote local frame (from benchmarks.py:TOTE_SLOTS_LOCAL).
TOTE_SLOTS_LOCAL_NP = np.array(
    [
        [-0.084, 0.0387],
        [0.0, 0.0387],
        [0.084, 0.0387],
        [-0.084, -0.0387],
        [0.0, -0.0387],
        [0.084, -0.0387],
    ],
    dtype=np.float32,
)

# Tote rim handle targets in tote local frame (WestGrip = left hand, EastGrip = right hand).
WEST_GRIP_LOCAL = (-0.142, 0.0, 0.104)
EAST_GRIP_LOCAL = (0.142, 0.0, 0.104)
GRIP_PIVOT_M = 0.154

# Nominal desk geometry from reset.json.
DESK_SOURCE_Z = 0.725
DESK_DEST_Z = 0.777
MARK_XY_SOURCE = (-0.152, 0.520)
TOTE_NOMINAL_SOURCE_XY = (-0.595, 0.520)
GOAL_NOMINAL_DEST_XY = (1.253, 0.520)
DEST_EDGE_X = 1.1084


def quat_rotate_vec(q_wxyz: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    """Rotate vector(s) ``v`` (..., 3) by unit quaternion(s) ``q_wxyz`` (..., 4)."""
    w = q_wxyz[..., :1]
    u = q_wxyz[..., 1:]
    v_b = v.expand_as(u)
    t = 2.0 * torch.cross(u, v_b, dim=-1)
    return v_b + w * t + torch.cross(u, t, dim=-1)


def quat_inv_rotate_vec(q_wxyz: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    """Rotate vector(s) ``v`` (..., 3) by inverse of unit quaternion(s) ``q_wxyz`` (..., 4)."""
    q_inv = torch.cat([q_wxyz[..., :1], -q_wxyz[..., 1:]], dim=-1)
    return quat_rotate_vec(q_inv, v)


def yaw_to_quat_wxyz(yaw: torch.Tensor) -> torch.Tensor:
    """Convert planar yaw angle(s) (...,) to unit WXYZ quaternion(s) (..., 4)."""
    half = 0.5 * yaw
    zeros = torch.zeros_like(half)
    return torch.stack([torch.cos(half), zeros, zeros, torch.sin(half)], dim=-1)


def euler_zyx_to_quat_wxyz(
    yaw: torch.Tensor, pitch: torch.Tensor, roll: torch.Tensor
) -> torch.Tensor:
    """Convert ZYX Euler angles (yaw, pitch, roll in rad) to unit WXYZ quaternions (..., 4)."""
    cy, sy = torch.cos(0.5 * yaw), torch.sin(0.5 * yaw)
    cp, sp = torch.cos(0.5 * pitch), torch.sin(0.5 * pitch)
    cr, sr = torch.cos(0.5 * roll), torch.sin(0.5 * roll)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return torch.stack([w, x, y, z], dim=-1)


def opening_to_finger_slide(opening: torch.Tensor) -> torch.Tensor:
    """Differentiably map Dex1 opening in [0, 1] to finger slide position in meters."""
    o = torch.clamp(opening, 0.0, 1.0)
    return DEX1_SLIDE_CLOSED_M + o * (DEX1_SLIDE_OPEN_M - DEX1_SLIDE_CLOSED_M)


def finger_slide_to_opening(slide_m: torch.Tensor) -> torch.Tensor:
    return torch.clamp(
        (slide_m - DEX1_SLIDE_CLOSED_M) / (DEX1_SLIDE_OPEN_M - DEX1_SLIDE_CLOSED_M),
        0.0,
        1.0,
    )


@dataclass
class StandingToteEnvConfig:
    xml_path: Path
    task: TaskMode = "grasp_tote"
    num_envs: int = 1024
    max_steps: int = 45  # 4.5 s at 10 Hz
    wide: bool = True
    device: str = "cuda:0"
    solver_iterations: int = 10
    substeps_per_50hz: int = 10  # 10 * 0.002 s = 0.02 s (50 Hz)
    ticks_per_decision: int = 5  # 5 * 0.02 s = 0.10 s (10 Hz)
    max_joint_step_rad: float = 0.22  # max joint target delta per 10 Hz tick
    max_pitch_step_rad: float = 0.14  # covers MotionWristRetargeter waist pitch speed
    max_opening_step: float = 0.40  # matches ExecutorLimits 4.0 /s
    grad_decay: float = 0.92
    friction_range: tuple[float, float] = (0.72, 1.32)
    pelvis_sway_xy_m: float = 0.008
    pelvis_sway_z_m: float = 0.006
    pelvis_sway_yaw_rad: float = 0.015
    strict_bottles: bool = False


class NablaStandingToteEnv:
    """Batched GPU differentiable environment over ``nablaengine.torch_ffi``."""

    OBS_DIM: int = 99
    ACT_DIM: int = 17  # waist_pitch(1) + left_arm(7) + right_arm(7) + openings(2)

    def __init__(self, cfg: StandingToteEnvConfig) -> None:
        self.cfg = cfg
        self.device = torch.device(cfg.device)
        self.n = int(cfg.num_envs)
        self.model = mujoco.MjModel.from_xml_path(str(cfg.xml_path))
        meta_path = cfg.xml_path.with_suffix(".meta.json")
        self.meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}

        # Register all hand-object contact pairs for per-world GPU friction DR.
        hand_pairs = [
            p
            for p in range(self.model.npair)
            if (
                mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, int(self.model.pair_geom1[p]))
                or ""
            ).startswith("col_")
            or (
                mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, int(self.model.pair_geom2[p]))
                or ""
            ).startswith("col_")
        ]
        dev_idx = self.device.index if self.device.index is not None else 0
        torch_ffi.init(
            model=self.model,
            foot_pairs=hand_pairs,
            com_body=None,
            device=dev_idx,
            contact_forces=True,
            contact_surrogate=False,
        )

        # Index map into qpos / qvel / ctrl / body xpos.
        self._resolve_indices()
        self.default_upper_dds = torch.tensor(DEFAULT_UPPER_DDS, device=self.device)
        self.sonic_stand_upper_dds = torch.tensor(SONIC_STAND_UPPER_DDS, device=self.device)
        self.ready_upper_dds = torch.tensor(READY_UPPER_DDS, device=self.device)
        self.carry_low_upper_dds = torch.tensor(CARRY_LOW_UPPER_DDS, device=self.device)
        self.carry_upper_dds = torch.tensor(CARRY_UPPER_DDS, device=self.device)
        self.carry_high_upper_dds = torch.tensor(CARRY_HIGH_UPPER_DDS, device=self.device)
        self.action_half_range = torch.tensor(ACTION_HALF_RANGE_DDS, device=self.device)
        self.q_min = torch.tensor(self._upper_ranges[:, 0], dtype=torch.float32, device=self.device)
        self.q_max = torch.tensor(self._upper_ranges[:, 1], dtype=torch.float32, device=self.device)

        self.west_grip_local = torch.tensor(WEST_GRIP_LOCAL, dtype=torch.float32, device=self.device)
        self.east_grip_local = torch.tensor(EAST_GRIP_LOCAL, dtype=torch.float32, device=self.device)
        self.grip_pivot_vec = torch.tensor([GRIP_PIVOT_M, 0.0, 0.0], dtype=torch.float32, device=self.device)
        self.unit_x = torch.tensor([1.0, 0.0, 0.0], dtype=torch.float32, device=self.device)
        self.unit_y = torch.tensor([0.0, 1.0, 0.0], dtype=torch.float32, device=self.device)
        self.unit_z = torch.tensor([0.0, 0.0, 1.0], dtype=torch.float32, device=self.device)
        self.tote_slots_local = torch.tensor(TOTE_SLOTS_LOCAL_NP, dtype=torch.float32, device=self.device)

        # Live differentiable state buffers (allocated on reset).
        self.qpos = torch.zeros((self.n, self.model.nq), dtype=torch.float32, device=self.device)
        self.qvel = torch.zeros((self.n, self.model.nv), dtype=torch.float32, device=self.device)
        self.warm = torch.zeros((self.n, self.model.nv), dtype=torch.float32, device=self.device)
        self.friction = torch.ones((self.n,), dtype=torch.float32, device=self.device)
        self.com_zero = torch.zeros((self.n, 3), dtype=torch.float32, device=self.device)

        self.pelvis_nom = torch.zeros((self.n, 4), dtype=torch.float32, device=self.device)
        self.pelvis_drift_x = torch.zeros((self.n,), dtype=torch.float32, device=self.device)
        self.pelvis_com_gain = torch.zeros((self.n,), dtype=torch.float32, device=self.device)
        self.goal_world = torch.zeros((self.n, 3), dtype=torch.float32, device=self.device)
        self.cmd_upper_dds = self.default_upper_dds.unsqueeze(0).repeat(self.n, 1)
        self.cmd_openings = torch.ones((self.n, 2), dtype=torch.float32, device=self.device)
        self.prev_q_upper_dds = self.default_upper_dds.unsqueeze(0).repeat(self.n, 1)
        self.prev_tote_pelvis = torch.zeros((self.n, 3), dtype=torch.float32, device=self.device)
        self.step_count = torch.zeros((self.n,), dtype=torch.long, device=self.device)
        self.xpos = torch.zeros((self.n, self.model.nbody, 3), dtype=torch.float32, device=self.device)
        self.xquat = torch.zeros((self.n, self.model.nbody, 4), dtype=torch.float32, device=self.device)

    def _resolve_indices(self) -> None:
        m = self.model

        def _j_qpos(name: str) -> int:
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
            assert j >= 0, f"Missing joint {name}"
            return int(m.jnt_qposadr[j])

        def _a_idx(name: str) -> int:
            a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{name}")
            assert a >= 0, f"Missing actuator act_{name}"
            return int(a)

        def _b_idx(name: str) -> int:
            b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
            assert b >= 0, f"Missing body {name}"
            return int(b)

        dds_names = [
            "main__waist_yaw_joint",
            "main__waist_roll_joint",
            "main__waist_pitch_joint",
            "main__left_shoulder_pitch_joint",
            "main__left_shoulder_roll_joint",
            "main__left_shoulder_yaw_joint",
            "main__left_elbow_joint",
            "main__left_wrist_roll_joint",
            "main__left_wrist_pitch_joint",
            "main__left_wrist_yaw_joint",
            "main__right_shoulder_pitch_joint",
            "main__right_shoulder_roll_joint",
            "main__right_shoulder_yaw_joint",
            "main__right_elbow_joint",
            "main__right_wrist_roll_joint",
            "main__right_wrist_pitch_joint",
            "main__right_wrist_yaw_joint",
        ]
        self.dds_qpos_idx = torch.tensor([_j_qpos(n) for n in dds_names], dtype=torch.long, device=self.device)
        self.dds_act_idx = torch.tensor([_a_idx(n) for n in dds_names], dtype=torch.long, device=self.device)

        ranges = []
        for n in dds_names:
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
            ranges.append(m.jnt_range[j].copy())
        # Allow full MotionWristRetargeter waist pitch range [-0.45, +0.52] rad.
        ranges[2] = np.array([-0.45, 0.52], dtype=np.float64)
        self._upper_ranges = np.asarray(ranges, dtype=np.float32)

        self.lf1_q = _j_qpos("main__left_hand__finger_1_joint")
        self.lf2_q = _j_qpos("main__left_hand__finger_2_joint")
        self.rf1_q = _j_qpos("main__right_hand__finger_1_joint")
        self.rf2_q = _j_qpos("main__right_hand__finger_2_joint")
        self.lf1_a = _a_idx("main__left_hand__finger_1_joint")
        self.lf2_a = _a_idx("main__left_hand__finger_2_joint")
        self.rf1_a = _a_idx("main__right_hand__finger_1_joint")
        self.rf2_a = _a_idx("main__right_hand__finger_2_joint")

        self.tote_q = _j_qpos("tote_free")
        self.bottle_qs: list[int] = []
        self.bottle_bids: list[int] = []
        for bname in ("Chestnut01", "Chestnut02", "Amber01", "Amber02", "Wine01", "Wine02"):
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{bname}_free")
            if j >= 0:
                self.bottle_qs.append(int(m.jnt_qposadr[j]))
                self.bottle_bids.append(_b_idx(bname))

        self.pelvis_bid = _b_idx("pelvis_yaw")
        self.left_wrist_bid = _b_idx("main__left_wrist_yaw_link")
        self.right_wrist_bid = _b_idx("main__right_wrist_yaw_link")
        self.tote_bid = _b_idx("tote")
        self.pelvis_z_nom = float(self.meta.get("pelvis_z_nominal", 0.793))

        # Build exact vectorized GPU lookup masks over model.npair for NablaEngine contact_table()!
        lf1_bid = _b_idx("main__left_hand__finger_1")
        lf2_bid = _b_idx("main__left_hand__finger_2")
        rf1_bid = _b_idx("main__right_hand__finger_1")
        rf2_bid = _b_idx("main__right_hand__finger_2")
        desk_src_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "desk_source")
        desk_dst_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "desk_dest")
        obj_bids = {self.tote_bid, *self.bottle_bids}
        robot_bids = {b for b in range(1, m.nbody) if b not in obj_bids}

        npair = max(1, int(m.npair))
        m_lf1 = np.zeros(npair, dtype=np.float32)
        m_lf2 = np.zeros(npair, dtype=np.float32)
        m_rf1 = np.zeros(npair, dtype=np.float32)
        m_rf2 = np.zeros(npair, dtype=np.float32)
        m_src = np.zeros(npair, dtype=np.float32)
        m_dst = np.zeros(npair, dtype=np.float32)
        m_rob = np.zeros(npair, dtype=np.float32)
        for p in range(m.npair):
            g1, g2 = int(m.pair_geom1[p]), int(m.pair_geom2[p])
            b1, b2 = int(m.geom_bodyid[g1]), int(m.geom_bodyid[g2])
            if (b1 == lf1_bid and b2 == self.tote_bid) or (b2 == lf1_bid and b1 == self.tote_bid):
                m_lf1[p] = 1.0
            if (b1 == lf2_bid and b2 == self.tote_bid) or (b2 == lf2_bid and b1 == self.tote_bid):
                m_lf2[p] = 1.0
            if (b1 == rf1_bid and b2 == self.tote_bid) or (b2 == rf1_bid and b1 == self.tote_bid):
                m_rf1[p] = 1.0
            if (b1 == rf2_bid and b2 == self.tote_bid) or (b2 == rf2_bid and b1 == self.tote_bid):
                m_rf2[p] = 1.0
            if (b1 == self.tote_bid and g2 == desk_src_gid) or (b2 == self.tote_bid and g1 == desk_src_gid):
                m_src[p] = 1.0
            if (b1 == self.tote_bid and g2 == desk_dst_gid) or (b2 == self.tote_bid and g1 == desk_dst_gid):
                m_dst[p] = 1.0
            if (b1 in robot_bids and b2 in obj_bids) or (b2 in robot_bids and b1 in obj_bids):
                m_rob[p] = 1.0
        self.pair_lf1_tote = torch.tensor(m_lf1, device=self.device)
        self.pair_lf2_tote = torch.tensor(m_lf2, device=self.device)
        self.pair_rf1_tote = torch.tensor(m_rf1, device=self.device)
        self.pair_rf2_tote = torch.tensor(m_rf2, device=self.device)
        self.pair_tote_src = torch.tensor(m_src, device=self.device)
        self.pair_tote_dst = torch.tensor(m_dst, device=self.device)
        self.pair_robot_obj = torch.tensor(m_rob, device=self.device)

    def _extract_contact_forces(
        self, con: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """Decode exact per-pad & tote-desk normal contact forces (N) from NablaEngine contact table."""
        tab = torch_ffi.contact_table(con)
        pidx = tab["pair"].long().clamp(0, self.pair_lf1_tote.shape[0] - 1)
        fn = torch.where(
            tab["valid"],
            torch.clamp(tab["force_normal"], min=0.0),
            torch.zeros_like(tab["force_normal"]),
        )
        return (
            (fn * self.pair_lf1_tote[pidx]).sum(dim=-1),
            (fn * self.pair_lf2_tote[pidx]).sum(dim=-1),
            (fn * self.pair_rf1_tote[pidx]).sum(dim=-1),
            (fn * self.pair_rf2_tote[pidx]).sum(dim=-1),
            (fn * self.pair_tote_src[pidx]).sum(dim=-1),
            (fn * self.pair_tote_dst[pidx]).sum(dim=-1),
            (fn * self.pair_robot_obj[pidx]).sum(dim=-1),
        )

    def _build_ctrl(
        self,
        pelvis_cmd: torch.Tensor,
        upper_dds: torch.Tensor,
        openings: torch.Tensor,
    ) -> torch.Tensor:
        """Assemble full ``(N, nu)`` actuator target vector differentiably."""
        ctrl = torch.zeros((self.n, self.model.nu), dtype=torch.float32, device=self.device)
        ctrl[:, 0:4] = pelvis_cmd
        ctrl[:, self.dds_act_idx] = upper_dds
        l_slide = opening_to_finger_slide(openings[:, 0])
        r_slide = opening_to_finger_slide(openings[:, 1])
        ctrl[:, self.lf1_a] = l_slide
        ctrl[:, self.lf2_a] = l_slide
        ctrl[:, self.rf1_a] = r_slide
        ctrl[:, self.rf2_a] = r_slide
        return ctrl

    def detach_state(self) -> None:
        """Truncate BPTT graph between SHAC rollouts without resetting physics."""
        self.qpos = self.qpos.detach()
        self.qvel = self.qvel.detach()
        self.warm = self.warm.detach()
        self.cmd_upper_dds = self.cmd_upper_dds.detach()
        self.cmd_openings = self.cmd_openings.detach()
        self.prev_q_upper_dds = self.prev_q_upper_dds.detach()
        self.prev_tote_pelvis = self.prev_tote_pelvis.detach()
        self.xpos = self.xpos.detach()
        self.xquat = self.xquat.detach()

    @torch.no_grad()
    def reset(self, env_ids: torch.Tensor | None = None) -> torch.Tensor:
        """Reset specified (or all) worlds to wide randomized Desk 10 / Desk 11 configurations."""
        if env_ids is None:
            ids = torch.arange(self.n, device=self.device)
        else:
            ids = env_ids.to(self.device)
        k = int(ids.numel())
        if k == 0:
            return self.compute_obs()

        wide = self.cfg.wide
        qp = torch.zeros((k, self.model.nq), dtype=torch.float32, device=self.device)
        qv = torch.zeros((k, self.model.nv), dtype=torch.float32, device=self.device)

        # Friction DR across Dex1 hand contact pairs.
        lo_f, hi_f = self.cfg.friction_range
        self.friction[ids] = lo_f + (hi_f - lo_f) * torch.rand(k, device=self.device)

        # Standing start posture: 70% real SONIC relaxed stand + 30% default stand for grasp_tote.
        use_sonic = (torch.rand((k, 1), device=self.device) < 0.70)
        upper_init = torch.where(
            use_sonic,
            self.sonic_stand_upper_dds.unsqueeze(0).expand(k, -1),
            self.default_upper_dds.unsqueeze(0).expand(k, -1),
        ).clone()
        upper_init[:, 2] += (torch.rand(k, device=self.device) - 0.5) * 0.08
        upper_init[:, 3:] += (torch.rand((k, 14), device=self.device) - 0.5) * 0.12
        upper_init = torch.clamp(upper_init, self.q_min, self.q_max)
        qp[:, self.dds_qpos_idx] = upper_init

        if self.cfg.task == "grasp_tote":
            # Robot standing in front of Desk 10 facing -x (yaw = pi).
            r_max = 0.049 if wide else 0.038
            yaw_max = 0.050 if wide else 0.045
            rad = torch.sqrt(torch.rand(k, device=self.device)) * r_max
            ang = torch.rand(k, device=self.device) * (2.0 * math.pi)
            px = MARK_XY_SOURCE[0] + rad * torch.cos(ang)
            py = MARK_XY_SOURCE[1] + rad * torch.sin(ang)
            # Wide pz covers the exact +-6 cm vertical shift of tote_pel_z caused by real SONIC
            # pelvis pitch (-7 deg .. +10 deg) during forward reach and waist lean!
            pz = torch.full((k,), self.pelvis_z_nom, device=self.device) + (
                -0.055 + 0.120 * torch.rand(k, device=self.device)
            )
            pyaw = math.pi + (torch.rand(k, device=self.device) * 2.0 - 1.0) * yaw_max
            qp[:, 0] = px
            qp[:, 1] = py
            qp[:, 2] = pz
            qp[:, 3] = pyaw

            # Open Dex1 jaws at reset.
            open_slide = torch.full((k,), DEX1_SLIDE_OPEN_M, device=self.device)
            qp[:, self.lf1_q] = open_slide
            qp[:, self.lf2_q] = open_slide
            qp[:, self.rf1_q] = open_slide
            qp[:, self.rf2_q] = open_slide

            # Tote resting on Desk 10 at yaw = +pi/2 + jitter.
            tx_jit = 0.032 if wide else 0.022
            ty_jit = 0.028 if wide else 0.020
            tyaw_jit = 0.08 if wide else 0.06
            tx = TOTE_NOMINAL_SOURCE_XY[0] + (torch.rand(k, device=self.device) * 2.0 - 1.0) * tx_jit
            ty = TOTE_NOMINAL_SOURCE_XY[1] + (torch.rand(k, device=self.device) * 2.0 - 1.0) * ty_jit
            tz = torch.full((k,), DESK_SOURCE_Z + 0.001, device=self.device)
            tyaw = (math.pi / 2.0) + (torch.rand(k, device=self.device) * 2.0 - 1.0) * tyaw_jit
            tquat = yaw_to_quat_wxyz(tyaw)
            qp[:, self.tote_q : self.tote_q + 3] = torch.stack([tx, ty, tz], dim=-1)
            qp[:, self.tote_q + 3 : self.tote_q + 7] = tquat

            # Place bottles upright inside the 6 tote slots.
            ct, st = torch.cos(tyaw), torch.sin(tyaw)
            for bi, bq in enumerate(self.bottle_qs):
                sx, sy = float(TOTE_SLOTS_LOCAL_NP[bi, 0]), float(TOTE_SLOTS_LOCAL_NP[bi, 1])
                bx = tx + ct * sx - st * sy
                by = ty + st * sx + ct * sy
                bz = tz + 0.011  # just above tote floor (0.009 m)
                byaw = tyaw + (torch.rand(k, device=self.device) * 2.0 - 1.0) * 0.15
                qp[:, bq : bq + 3] = torch.stack([bx, by, bz], dim=-1)
                qp[:, bq + 3 : bq + 7] = yaw_to_quat_wxyz(byaw)

            # Goal for grasp_tote is canonical carry tuck in pelvis frame (stored as world target updated per step).
            self.goal_world[ids] = torch.stack(
                [px - 0.34, py, pz + 0.235],
                dim=-1,
            )
            # Desk 10 faces -x, so SONIC backward CoM shift during reach is +x.
            self.pelvis_drift_x[ids] = -0.015 + 0.050 * torch.rand(k, device=self.device)
            self.pelvis_com_gain[ids] = 0.08 * torch.rand(k, device=self.device)
            self.cmd_openings[ids] = 1.0
        else:
            # set_down_tote: Robot standing in front of Desk 11 facing +x (yaw ~ 0),
            # initialized along the exact real G1SkillHarness rim-clamped carry height manifold
            # (CARRY_LOW -> CARRY_HIGH, alpha in [0.0, 1.5]) reaching tote_z up to ~0.95 m!
            alpha_h = 1.5 * torch.rand((k, 1), device=self.device)
            upper_init = self.carry_low_upper_dds.unsqueeze(0) + alpha_h * (
                self.carry_high_upper_dds - self.carry_low_upper_dds
            ).unsqueeze(0)
            # Tiny symmetric pitch/elbow jitter for extra robustness without tilting wrists.
            sp_jit = (torch.rand(k, device=self.device) - 0.5) * 0.03
            upper_init[:, 2] += (torch.rand(k, device=self.device) - 0.5) * 0.05
            upper_init[:, 3] += sp_jit
            upper_init[:, 10] += sp_jit
            upper_init[:, 6] -= sp_jit
            upper_init[:, 13] -= sp_jit
            upper_init = torch.clamp(upper_init, self.q_min, self.q_max)
            qp[:, self.dds_qpos_idx] = upper_init

            gx_lo, gx_hi = (-0.025, 0.045) if wide else (-0.020, 0.030)
            gy_lim = 0.140 if wide else 0.060
            gx = GOAL_NOMINAL_DEST_XY[0] + gx_lo + (gx_hi - gx_lo) * torch.rand(k, device=self.device)
            gy = GOAL_NOMINAL_DEST_XY[1] + (torch.rand(k, device=self.device) * 2.0 - 1.0) * gy_lim
            # Cover full G1SkillHarness SONIC standoff variance (including SONIC backward CoM shift
            # during forward reach: goal_x - pelvis_x up to 0.56 m, lateral +-14 cm, and constant
            # -5.5 deg nose-up SONIC pelvis pitch which shifts Desk 11 ~4 cm lower in pelvis frame!).
            err_x = -0.145 + 0.185 * torch.rand(k, device=self.device)
            err_y = (torch.rand(k, device=self.device) * 2.0 - 1.0) * 0.140
            yaw_err = (torch.rand(k, device=self.device) * 2.0 - 1.0) * 0.110
            px = torch.clamp(gx - 0.425 + err_x, max=DEST_EDGE_X - 0.225)
            py = gy + err_y
            pz = torch.full((k,), self.pelvis_z_nom, device=self.device) + (
                -0.030 + 0.095 * torch.rand(k, device=self.device)
            )
            # Desk 11 faces +x, so SONIC backward CoM shift during forward reach is -x.
            self.pelvis_drift_x[ids] = -0.060 + 0.075 * torch.rand(k, device=self.device)
            self.pelvis_com_gain[ids] = -0.16 * torch.rand(k, device=self.device)
            qp[:, 0] = px
            qp[:, 1] = py
            qp[:, 2] = pz
            qp[:, 3] = yaw_err

            closed_slide = torch.full((k,), DEX1_SLIDE_CLOSED_M, device=self.device)
            qp[:, self.lf1_q] = closed_slide
            qp[:, self.lf2_q] = closed_slide
            qp[:, self.rf1_q] = closed_slide
            qp[:, self.rf2_q] = closed_slide

            # Temporary tote far out of collision to evaluate exact arm FK via 1 kinematics tick.
            qp[:, self.tote_q : self.tote_q + 3] = torch.stack([px, py, pz + 1.5], dim=-1)
            qp[:, self.tote_q + 3 : self.tote_q + 7] = yaw_to_quat_wxyz(yaw_err - math.pi / 2.0)
            for bi, bq in enumerate(self.bottle_qs):
                qp[:, bq : bq + 3] = torch.stack([px + 0.1 * bi, py, pz + 2.0], dim=-1)
                qp[:, bq + 3 : bq + 7] = yaw_to_quat_wxyz(yaw_err)

            self.qpos[ids] = qp
            self.qvel[ids] = 0.0
            self.warm[ids] = 0.0
            self.pelvis_nom[ids] = qp[:, 0:4]
            self.cmd_upper_dds[ids] = upper_init
            self.cmd_openings[ids] = 0.0
            ctrl_fk = self._build_ctrl(self.pelvis_nom, self.cmd_upper_dds, self.cmd_openings)
            out_fk = torch_ffi.step(
                self.qpos, self.qvel, self.warm, ctrl_fk, self.friction, self.com_zero,
                iterations=1, substeps=1, kinematics=True,
            )
            xp_fk, xq_fk = out_fk[4][ids], out_fk[5][ids]
            lg_w = xp_fk[:, self.left_wrist_bid] + quat_rotate_vec(xq_fk[:, self.left_wrist_bid], self.grip_pivot_vec)
            rg_w = xp_fk[:, self.right_wrist_bid] + quat_rotate_vec(xq_fk[:, self.right_wrist_bid], self.grip_pivot_vec)
            mid_w = 0.5 * (lg_w + rg_w)
            # Align tote rim midpoint (z=+0.104 in tote frame) dead-center between closed Dex1 jaws,
            # WITH randomized sagittal tote swing around the WestGrip-EastGrip handle axis (tote X = roll
            # in ZYX Euler: +-18 deg keeps BOTH rims 100% clamped!) plus small +-4 deg lateral tilt!
            tyaw = yaw_err - math.pi / 2.0
            tpitch = (torch.rand(k, device=self.device) * 2.0 - 1.0) * math.radians(4.0)
            troll = (torch.rand(k, device=self.device) * 2.0 - 1.0) * math.radians(18.0)
            tquat = euler_zyx_to_quat_wxyz(tyaw, tpitch, troll)
            rim_mid_local = torch.tensor([0.0, 0.0, 0.104], dtype=torch.float32, device=self.device).expand(k, 3)
            tpos = mid_w - quat_rotate_vec(tquat, rim_mid_local)
            qp[:, self.tote_q : self.tote_q + 3] = tpos
            qp[:, self.tote_q + 3 : self.tote_q + 7] = tquat

            for bi, bq in enumerate(self.bottle_qs):
                b_loc = torch.tensor(
                    [float(TOTE_SLOTS_LOCAL_NP[bi, 0]), float(TOTE_SLOTS_LOCAL_NP[bi, 1]), 0.011],
                    dtype=torch.float32,
                    device=self.device,
                ).expand(k, 3)
                bpos = tpos + quat_rotate_vec(tquat, b_loc)
                qp[:, bq : bq + 3] = bpos
                qp[:, bq + 3 : bq + 7] = tquat

            self.goal_world[ids] = torch.stack(
                [gx, gy, torch.full((k,), DESK_DEST_Z, device=self.device)],
                dim=-1,
            )
            self.cmd_openings[ids] = 0.0

        self.qpos[ids] = qp
        self.qvel[ids] = qv
        self.warm[ids] = 0.0
        self.pelvis_nom[ids] = qp[:, 0:4]
        self.cmd_upper_dds[ids] = upper_init
        self.prev_q_upper_dds[ids] = upper_init
        self.step_count[ids] = 0

        # Run 2 zero-control settle ticks (0.04 s) so kinematics xpos/xquat are populated
        # and bottles settle cleanly on the tote floor (only if resetting all envs, else compute kin).
        ctrl_hold = self._build_ctrl(self.pelvis_nom, self.cmd_upper_dds, self.cmd_openings)
        if k == self.n:
            for _ in range(3):
                out = torch_ffi.step(
                    self.qpos,
                    self.qvel,
                    self.warm,
                    ctrl_hold,
                    self.friction,
                    self.com_zero,
                    iterations=self.cfg.solver_iterations,
                    substeps=self.cfg.substeps_per_50hz,
                    kinematics=True,
                )
                self.qpos, self.qvel, self.warm = out[0], out[1], out[2]
                self.xpos, self.xquat = out[4], out[5]
        else:
            out = torch_ffi.step(
                self.qpos,
                self.qvel,
                self.warm,
                ctrl_hold,
                self.friction,
                self.com_zero,
                iterations=1,
                substeps=1,
                kinematics=True,
            )
            self.xpos[ids] = out[4][ids]
            self.xquat[ids] = out[5][ids]

        # Initialize previous tote pelvis position for finite-diff velocity.
        pelvis_pos = self.xpos[:, self.pelvis_bid]
        pelvis_quat = self.xquat[:, self.pelvis_bid]
        tote_pel = quat_inv_rotate_vec(pelvis_quat, self.xpos[:, self.tote_bid] - pelvis_pos)
        self.prev_tote_pelvis[ids] = tote_pel[ids]
        return self.compute_obs()

    def _world_to_pelvis(self, p_world: torch.Tensor) -> torch.Tensor:
        pel_pos = self.xpos[:, self.pelvis_bid]
        pel_quat = self.xquat[:, self.pelvis_bid]
        return quat_inv_rotate_vec(pel_quat, p_world - pel_pos)

    def compute_obs(self) -> torch.Tensor:
        """Compute 99D pelvis-frame privileged observation (100% parity with G1SkillHarness)."""
        q_upper = self.qpos[:, self.dds_qpos_idx]
        dq_upper = (q_upper - self.prev_q_upper_dds) / 0.1
        prev_cmd_17 = torch.cat(
            [self.cmd_upper_dds[:, 2:3], self.cmd_upper_dds[:, 3:17], self.cmd_openings],
            dim=-1,
        )
        openings = torch.stack(
            [
                finger_slide_to_opening(self.qpos[:, self.lf1_q]),
                finger_slide_to_opening(self.qpos[:, self.rf1_q]),
            ],
            dim=-1,
        )

        pel_pos = self.xpos[:, self.pelvis_bid]
        pel_quat = self.xquat[:, self.pelvis_bid]

        lw_pos = self.xpos[:, self.left_wrist_bid]
        lw_quat = self.xquat[:, self.left_wrist_bid]
        rw_pos = self.xpos[:, self.right_wrist_bid]
        rw_quat = self.xquat[:, self.right_wrist_bid]

        lg_world = lw_pos + quat_rotate_vec(lw_quat, self.grip_pivot_vec)
        rg_world = rw_pos + quat_rotate_vec(rw_quat, self.grip_pivot_vec)
        lg_pel = quat_inv_rotate_vec(pel_quat, lg_world - pel_pos)
        rg_pel = quat_inv_rotate_vec(pel_quat, rg_world - pel_pos)

        lx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(lw_quat, self.unit_x))
        lz_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(lw_quat, self.unit_z))
        rx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(rw_quat, self.unit_x))
        rz_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(rw_quat, self.unit_z))

        tote_pos = self.xpos[:, self.tote_bid]
        tote_quat = self.xquat[:, self.tote_bid]
        tote_pel = quat_inv_rotate_vec(pel_quat, tote_pos - pel_pos)
        tx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(tote_quat, self.unit_x))
        tz_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(tote_quat, self.unit_z))

        west_world = tote_pos + quat_rotate_vec(tote_quat, self.west_grip_local)
        east_world = tote_pos + quat_rotate_vec(tote_quat, self.east_grip_local)
        west_pel = quat_inv_rotate_vec(pel_quat, west_world - pel_pos)
        east_pel = quat_inv_rotate_vec(pel_quat, east_world - pel_pos)

        rel_l = west_pel - lg_pel
        rel_r = east_pel - rg_pel

        if self.cfg.task == "grasp_tote":
            goal_pel = torch.tensor([0.34, 0.0, 0.235], dtype=torch.float32, device=self.device).expand(self.n, 3)
        else:
            goal_pel = quat_inv_rotate_vec(pel_quat, self.goal_world - pel_pos)

        tote_vel_pel = (tote_pel - self.prev_tote_pelvis) / 0.1
        progress = (self.step_count.float() / float(self.cfg.max_steps)).unsqueeze(-1)

        return torch.cat(
            [
                q_upper,  # 17
                dq_upper,  # 17
                prev_cmd_17,  # 17
                openings,  # 2
                lg_pel,  # 3
                rg_pel,  # 3
                lx_pel,  # 3
                lz_pel,  # 3
                rx_pel,  # 3
                rz_pel,  # 3
                tote_pel,  # 3
                tx_pel,  # 3
                tz_pel,  # 3
                west_pel,  # 3
                east_pel,  # 3
                rel_l,  # 3
                rel_r,  # 3
                goal_pel,  # 3
                tote_vel_pel,  # 3
                progress,  # 1
            ],
            dim=-1,
        )

    def step(
        self, action: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, dict[str, torch.Tensor]]:
        """Differentiable 10 Hz step (5 interpolated 50 Hz ticks = 50x 2ms physics steps)."""
        act = torch.clamp(action, -1.0, 1.0)
        prev_q_upper = self.qpos[:, self.dds_qpos_idx].detach()
        pel_pos_prev = self.xpos[:, self.pelvis_bid].detach()
        pel_quat_prev = self.xquat[:, self.pelvis_bid].detach()
        prev_tote_pel = quat_inv_rotate_vec(pel_quat_prev, self.xpos[:, self.tote_bid].detach() - pel_pos_prev)

        # Rate-limited absolute joint targets around READY_UPPER_DDS (eliminates unbounded
        # delta drift while staying 100% rate-limited for zero-shot SONIC tracking!).
        start_upper = self.cmd_upper_dds
        start_open = self.cmd_openings

        zeros_wr = torch.zeros((self.n, 2), dtype=torch.float32, device=self.device)
        act_full_17 = torch.cat([zeros_wr, act[:, 0:1], act[:, 1:15]], dim=-1)
        desired_upper = torch.clamp(
            self.ready_upper_dds + self.action_half_range * act_full_17,
            self.q_min,
            self.q_max,
        )
        max_step_vec = torch.full((17,), self.cfg.max_joint_step_rad, dtype=torch.float32, device=self.device)
        max_step_vec[0:2] = 0.0
        max_step_vec[2] = self.cfg.max_pitch_step_rad
        delta_upper = torch.clamp(desired_upper - start_upper, -max_step_vec, max_step_vec)
        target_upper = torch.clamp(start_upper + delta_upper, self.q_min, self.q_max)

        raw_open = 0.5 * (act[:, 15:17] + 1.0)
        dopen = torch.clamp(raw_open - start_open, -self.cfg.max_opening_step, self.cfg.max_opening_step)
        target_open = torch.clamp(start_open + dopen, 0.0, 1.0)

        # Gentle standing SONIC pelvis sway + smooth SONIC CoM backward reach drift.
        sway = torch.zeros_like(self.pelvis_nom)
        if self.cfg.pelvis_sway_xy_m > 0.0:
            t_phase = self.step_count.float().unsqueeze(-1) * 0.35
            sway[:, 0:1] = self.cfg.pelvis_sway_xy_m * torch.sin(t_phase)
            sway[:, 1:2] = self.cfg.pelvis_sway_xy_m * torch.cos(t_phase * 0.7)
            sway[:, 2:3] = self.cfg.pelvis_sway_z_m * torch.sin(t_phase * 1.1)
            sway[:, 3:4] = self.cfg.pelvis_sway_yaw_rad * torch.cos(t_phase * 0.5)
        drift_ramp = torch.clamp(self.step_count.float() / 15.0, 0.0, 1.0)
        # Dynamic waist-pitch-coupled SONIC CoM balance shift: leaning waist forward shifts pelvis back!
        com_shift = self.pelvis_com_gain * torch.relu(target_upper[:, 2] + 0.10)
        sway[:, 0] = sway[:, 0] + self.pelvis_drift_x * drift_ramp + com_shift
        pelvis_cmd = self.pelvis_nom + sway

        # Execute 5 interpolated 50 Hz ticks; request exact contact table on final tick!
        n_ticks = self.cfg.ticks_per_decision
        con_table: torch.Tensor | None = None
        for ti in range(1, n_ticks + 1):
            alpha = float(ti) / float(n_ticks)
            u_t = start_upper + alpha * (target_upper - start_upper)
            o_t = start_open + alpha * (target_open - start_open)
            ctrl_t = self._build_ctrl(pelvis_cmd, u_t, o_t)
            want_con = ti == n_ticks
            out = torch_ffi.step(
                self.qpos,
                self.qvel,
                self.warm,
                ctrl_t,
                self.friction,
                self.com_zero,
                iterations=self.cfg.solver_iterations,
                substeps=self.cfg.substeps_per_50hz,
                grad_decay=self.cfg.grad_decay,
                kinematics=True,
                contacts=want_con,
            )
            self.qpos, self.qvel, self.warm = out[0], out[1], out[2]
            if want_con:
                con_table = out[3]
                self.xpos, self.xquat = out[5], out[6]
            else:
                self.xpos, self.xquat = out[4], out[5]

        self.cmd_upper_dds = target_upper
        self.cmd_openings = target_open
        self.prev_q_upper_dds = prev_q_upper
        self.prev_tote_pelvis = prev_tote_pel
        self.step_count = self.step_count + 1

        assert con_table is not None
        reward, info = self._compute_reward(act, con_table)
        done = self.step_count >= self.cfg.max_steps
        obs = self.compute_obs()
        return obs, reward, done, info

    def _compute_reward(
        self, act: torch.Tensor, con_table: torch.Tensor
    ) -> tuple[torch.Tensor, dict[str, torch.Tensor]]:
        f_lf1, f_lf2, f_rf1, f_rf2, f_tote_src, f_tote_dst, f_robot_obj = (
            self._extract_contact_forces(con_table)
        )
        pel_pos = self.xpos[:, self.pelvis_bid]
        pel_quat = self.xquat[:, self.pelvis_bid]
        lw_pos = self.xpos[:, self.left_wrist_bid]
        lw_quat = self.xquat[:, self.left_wrist_bid]
        rw_pos = self.xpos[:, self.right_wrist_bid]
        rw_quat = self.xquat[:, self.right_wrist_bid]

        lg_world = lw_pos + quat_rotate_vec(lw_quat, self.grip_pivot_vec)
        rg_world = rw_pos + quat_rotate_vec(rw_quat, self.grip_pivot_vec)
        lg_pel = quat_inv_rotate_vec(pel_quat, lg_world - pel_pos)
        rg_pel = quat_inv_rotate_vec(pel_quat, rg_world - pel_pos)

        tote_pos = self.xpos[:, self.tote_bid]
        tote_quat = self.xquat[:, self.tote_bid]
        tote_z_world = quat_rotate_vec(tote_quat, self.unit_z)
        tote_upright = tote_z_world[:, 2]  # cos(tilt)

        west_world = tote_pos + quat_rotate_vec(tote_quat, self.west_grip_local)
        east_world = tote_pos + quat_rotate_vec(tote_quat, self.east_grip_local)
        d_l = torch.norm(lg_world - west_world, dim=-1)
        d_r = torch.norm(rg_world - east_world, dim=-1)

        # Bounded [0, 1] bottle stability & containment score (zero exploding negative spikes!).
        bottle_score_sum = torch.zeros((self.n,), dtype=torch.float32, device=self.device)
        bottle_score_min = torch.ones((self.n,), dtype=torch.float32, device=self.device)
        bottles_ok = torch.ones((self.n,), dtype=torch.bool, device=self.device)
        n_bottles = max(1, len(self.bottle_bids))
        for bid in self.bottle_bids:
            bpos = self.xpos[:, bid]
            bquat = self.xquat[:, bid]
            bz = torch.clamp(quat_rotate_vec(bquat, self.unit_z)[:, 2], 0.0, 1.0)
            brel = quat_inv_rotate_vec(tote_quat, bpos - tote_pos)
            out_x = torch.relu(torch.abs(brel[:, 0]) - 0.132)
            out_y = torch.relu(torch.abs(brel[:, 1]) - 0.080)
            out_z = torch.relu(torch.abs(brel[:, 2] - 0.009) - 0.028)
            in_score = torch.exp(-18.0 * (out_x + out_y + out_z))
            b_score = bz.pow(4 if self.cfg.strict_bottles else 3) * in_score
            bottle_score_sum = bottle_score_sum + b_score
            bottle_score_min = torch.minimum(bottle_score_min, b_score)
            b_ok = (bz >= math.cos(math.radians(35.0))) & (torch.abs(brel[:, 0]) <= 0.135) & (
                torch.abs(brel[:, 1]) <= 0.083
            ) & (torch.abs(brel[:, 2] - 0.009) <= 0.032)
            bottles_ok = bottles_ok & b_ok
        bottle_mean = bottle_score_sum / float(n_bottles)
        bottle_stab = (
            (0.2 * bottle_mean + 0.8 * bottle_score_min)
            if self.cfg.strict_bottles
            else bottle_mean
        )
        tote_stab = torch.clamp(tote_upright, 0.0, 1.0).pow(12 if self.cfg.strict_bottles else 4)
        stability = tote_stab * bottle_stab  # in [0, 1]

        # Gentle bounded posture & velocity smoothness regularizer.
        q_upper = self.qpos[:, self.dds_qpos_idx]
        dq_upper = (q_upper - self.prev_q_upper_dds) / 0.1
        posture_pen = 0.005 * torch.clamp((q_upper[:, 3:] - self.ready_upper_dds[3:]).pow(2).sum(dim=-1), 0.0, 20.0)
        smooth_pen = 0.003 * torch.clamp(dq_upper.pow(2).sum(dim=-1), 0.0, 40.0)

        if self.cfg.task == "grasp_tote":
            # 1. Strong multi-scale bilateral reach funnel to WestGrip (left) & EastGrip (right) top rims.
            r_reach = (
                2.0 * (torch.exp(-3.5 * d_l) + torch.exp(-3.5 * d_r))
                + 2.5 * (torch.exp(-18.0 * d_l) + torch.exp(-18.0 * d_r))
            )

            # 2. Exact 66-deg oblique rim-pinch orientation (both finger-tip axis X and jaw-slide axis Y!).
            # Tightly gated near the rim (exp(-7*d)) so arms MUST reach the rim before earning orient reward.
            lx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(lw_quat, self.unit_x))
            ly_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(lw_quat, self.unit_y))
            rx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(rw_quat, self.unit_x))
            ry_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(rw_quat, self.unit_y))
            des_lx = torch.tensor([0.398, 0.085, -0.914], device=self.device)
            des_ly = torch.tensor([-0.400, 0.915, -0.050], device=self.device)
            des_rx = torch.tensor([0.398, -0.085, -0.914], device=self.device)
            des_ry = torch.tensor([0.400, 0.915, 0.050], device=self.device)
            close_gate_l = torch.exp(-7.0 * d_l)
            close_gate_r = torch.exp(-7.0 * d_r)
            align_l = 0.5 * torch.clamp((lx_pel * des_lx).sum(dim=-1), 0.0, 1.0) + 0.5 * torch.clamp(
                (ly_pel * des_ly).sum(dim=-1), 0.0, 1.0
            )
            align_r = 0.5 * torch.clamp((rx_pel * des_rx).sum(dim=-1), 0.0, 1.0) + 0.5 * torch.clamp(
                (ry_pel * des_ry).sum(dim=-1), 0.0, 1.0
            )
            r_orient = 1.4 * (close_gate_l * align_l + close_gate_r * align_r)

            # 3. Jaw pinch timing: keep jaws open during final approach (4..14 cm), clamp tightly on rim!
            near_l = torch.sigmoid((0.038 - d_l) * 90.0)
            near_r = torch.sigmoid((0.038 - d_r) * 90.0)
            appr_l = torch.sigmoid((0.14 - d_l) * 35.0) * (1.0 - near_l)
            appr_r = torch.sigmoid((0.14 - d_r) * 35.0) * (1.0 - near_r)
            o_l, o_r = self.cmd_openings[:, 0], self.cmd_openings[:, 1]
            r_pinch = (
                2.0 * (near_l * (1.0 - o_l) + near_r * (1.0 - o_r))
                + 0.35 * (appr_l * torch.clamp(o_l, 0.0, 0.7) + appr_r * torch.clamp(o_r, 0.0, 0.7))
            )

            # 4. EXACT 4-pad bilateral rim-clamping contact force reward matching benchmarks.py!
            l_clamp = torch.minimum(f_lf1, f_lf2)
            r_clamp = torch.minimum(f_rf1, f_rf2)
            l_c = torch.clamp(l_clamp / 2.5, 0.0, 1.0)
            r_c = torch.clamp(r_clamp / 2.5, 0.0, 1.0)
            # Dense per-pad stepping stone when near the rim so PPO discovers opposing jaw contact immediately.
            pad_step = (
                0.5 * near_l * (torch.clamp(f_lf1 / 1.5, 0.0, 1.0) + torch.clamp(f_lf2 / 1.5, 0.0, 1.0))
                + 0.5 * near_r * (torch.clamp(f_rf1 / 1.5, 0.0, 1.0) + torch.clamp(f_rf2 / 1.5, 0.0, 1.0))
            )
            r_clamp = pad_step + 4.0 * (l_c + r_c) + 6.0 * (l_c * r_c)

            # 5. Lift clearance & carry tuck STRICTLY gated on true 4-pad rim clamping + bottle stability!
            # Loaded 6-bottle tote weighs 6.70 N: penalize smashing the tote downward into Desk 10
            # above 8 N (eliminating the 60 N desk-pinning local optimum!) and provide
            # a smooth multi-scale unloading gradient from 80 N -> 6.7 N -> 0 N -> full clearance!
            clamp_gate = 0.05 + 0.95 * (l_c * r_c)
            smash_pen = 0.12 * torch.clamp(f_tote_src - 8.0, 0.0, 70.0)
            unloaded = (
                0.35 * torch.exp(-0.03 * f_tote_src)
                + 0.65 * torch.exp(-0.25 * f_tote_src)
            )
            clearance = torch.clamp(tote_pos[:, 2] - DESK_SOURCE_Z, 0.0, 0.22)
            r_lift = (
                14.0 * unloaded
                + 14.0 * torch.clamp(clearance / 0.03, 0.0, 1.0)
                + 28.0 * (clearance / 0.12)
            ) * stability * clamp_gate

            grip_mid = 0.5 * (lg_pel + rg_pel)
            carry_mid_target = torch.tensor([0.34, 0.0, 0.235], device=self.device)
            tuck_err = torch.norm(grip_mid - carry_mid_target, dim=-1)
            lifted_gate = torch.sigmoid((clearance - 0.04) * 45.0)
            r_tuck = 12.0 * lifted_gate * torch.exp(-7.0 * tuck_err) * stability * clamp_gate

            # EXACT physical success check matching benchmarks.py:grade_grasp_tote bit-for-bit!
            tote_lifted = (
                (f_tote_src <= 0.1)
                & (clearance >= 0.08)
                & (tote_upright >= math.cos(math.radians(18.0)))
            )
            both_clamped = (l_clamp >= 0.5) & (r_clamp >= 0.5)
            tucked = (
                (grip_mid[:, 0] >= 0.24)
                & (grip_mid[:, 0] <= 0.44)
                & (grip_mid[:, 2] >= 0.14)
                & (grip_mid[:, 2] <= 0.34)
            )
            passed = tote_lifted & both_clamped & tucked & bottles_ok
            r_success = 16.0 * passed.float()

            reach_stab = (0.55 + 0.45 * stability) if not self.cfg.strict_bottles else (0.25 + 0.75 * stability)
            reward = (
                (r_reach + r_orient + r_pinch + r_clamp) * reach_stab
                + r_lift
                + r_tuck
                + r_success
                - smash_pen
                - posture_pen
                - smooth_pen
            )

            info = {
                "passed": passed.float(),
                "clamped": both_clamped.float(),
                "clearance_m": clearance,
                "d_rim_m": 0.5 * (d_l + d_r),
                "tote_upright": tote_upright,
                "bottles_ok": bottles_ok.float(),
                "tucked": tucked.float(),
            }
        else:
            # set_down_tote: carry & center tote over goal_world, lower gently onto DESK_DEST_Z,
            # open jaws ONLY once seated & centered, and withdraw cleanly with zero contact!
            err_xy = torch.norm(tote_pos[:, :2] - self.goal_world[:, :2], dim=-1)
            err_z = torch.abs(tote_pos[:, 2] - DESK_DEST_Z)
            o_l, o_r = self.cmd_openings[:, 0], self.cmd_openings[:, 1]
            l_clamp = torch.minimum(f_lf1, f_lf2)
            r_clamp = torch.minimum(f_rf1, f_rf2)
            holding = torch.clamp(l_clamp / 2.0, 0.0, 1.0) * torch.clamp(r_clamp / 2.0, 0.0, 1.0)

            tote_on_dest = (f_tote_dst >= 1.0) & (tote_upright >= math.cos(math.radians(15.0)))
            airborne = (err_z > 0.015) | (f_tote_dst < 3.0)

            # Strict Sim2SONIC anti-fling guard: NEVER open jaws or drop rim clamp until tote is
            # physically supported on Desk 11 (f_tote_dst >= 3 N, err_z <= 1.5 cm)!
            r_hold_air = airborne.float() * (
                2.0 * ((1.0 - o_l) + (1.0 - o_r)) + 4.0 * holding
                - 8.0 * (torch.relu(o_l - 0.10) + torch.relu(o_r - 0.10))
            )

            # Center over goal_xy BEFORE lowering: strong multi-scale XY centering + height tracking.
            xy_align = 0.4 * torch.exp(-7.0 * err_xy) + 0.6 * torch.exp(-28.0 * err_xy)
            centered_gate = torch.sigmoid((0.055 - err_xy) * 60.0)
            des_z = DESK_DEST_Z + 0.075 * (1.0 - centered_gate)
            r_place = (
                7.0 * xy_align
                + 4.0 * torch.exp(-18.0 * torch.abs(tote_pos[:, 2] - des_z))
                + 4.0 * torch.clamp(f_tote_dst / 8.0, 0.0, 1.0) * xy_align
            ) * stability

            # Gate release & withdrawal STRICTLY on physical desk support + tight XY centering!
            seated_centered = (
                torch.clamp(f_tote_dst / 4.0, 0.0, 1.0)
                * torch.exp(-28.0 * err_xy)
                * torch.sigmoid((0.065 - err_xy) * 70.0)
            )
            zero_contact = f_robot_obj <= 0.05
            hand_clear = torch.clamp(
                0.5 * (lg_world[:, 2] + rg_world[:, 2]) - (DESK_DEST_Z + 0.14), 0.0, 0.18
            )
            r_release = (
                seated_centered
                * (
                    2.5 * (o_l + o_r)
                    + 6.0 * zero_contact.float()
                    + 10.0 * (hand_clear / 0.10)
                )
                * stability
            )

            # Require <= 55 mm precision in training (less than half of the 120 mm benchmark tolerance!).
            passed = (
                tote_on_dest
                & zero_contact
                & (err_xy <= 0.055)
                & (o_l >= 0.65)
                & (o_r >= 0.65)
                & (hand_clear >= 0.05)
                & bottles_ok
            )
            reward = r_hold_air + r_place + r_release + 10.0 * passed.float() - posture_pen - smooth_pen
            info = {
                "passed": passed.float(),
                "tote_on_dest": tote_on_dest.float(),
                "zero_contact": zero_contact.float(),
                "err_xy_m": err_xy,
                "err_z_m": err_z,
                "tote_upright": tote_upright,
                "bottles_ok": bottles_ok.float(),
                "hand_clear_m": hand_clear,
            }

        return reward, info
