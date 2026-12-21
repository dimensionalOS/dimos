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
        0.12,  # waist_yaw, waist_roll, waist_pitch (slight forward lean over desk)
        -0.55,
        0.25,
        0.12,
        0.55,
        0.0,
        0.0,
        0.0,  # left arm raised above desk
        -0.55,
        -0.25,
        -0.12,
        0.55,
        0.0,
        0.0,
        0.0,  # right arm raised above desk
    ],
    dtype=np.float32,
)

# Safe per-joint half-range around READY_UPPER_DDS for bounded absolute targets.
# Matches SONIC's comfortable standing manipulation envelope (zero elbow-up flips!).
ACTION_HALF_RANGE_DDS = np.array(
    [
        0.0,
        0.0,
        0.25,  # waist_pitch in [-0.13, 0.37]
        1.10,
        0.60,
        0.95,
        0.95,
        1.10,
        0.95,
        0.95,  # left arm
        1.10,
        0.60,
        0.95,
        0.95,
        1.10,
        0.95,
        0.95,  # right arm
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
    max_pitch_step_rad: float = 0.09  # matches ExecutorLimits 0.9 rad/s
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
        self.ready_upper_dds = torch.tensor(READY_UPPER_DDS, device=self.device)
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
        # Clamp waist pitch to safe standing envelope [-0.15, 0.38] rad.
        ranges[2] = np.array([-0.15, 0.38], dtype=np.float64)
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

        # Default standing upper-body posture.
        upper_init = self.default_upper_dds.unsqueeze(0).repeat(k, 1)
        upper_init[:, 3:] += (torch.rand((k, 14), device=self.device) - 0.5) * 0.04
        qp[:, self.dds_qpos_idx] = upper_init

        if self.cfg.task == "grasp_tote":
            # Robot standing in front of Desk 10 facing -x (yaw = pi).
            r_max = 0.049 if wide else 0.038
            yaw_max = 0.050 if wide else 0.045
            rad = torch.sqrt(torch.rand(k, device=self.device)) * r_max
            ang = torch.rand(k, device=self.device) * (2.0 * math.pi)
            px = MARK_XY_SOURCE[0] + rad * torch.cos(ang)
            py = MARK_XY_SOURCE[1] + rad * torch.sin(ang)
            pz = torch.full((k,), self.pelvis_z_nom, device=self.device) + (
                torch.rand(k, device=self.device) - 0.5
            ) * 0.012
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
            self.cmd_openings[ids] = 1.0
        else:
            # set_down_tote: Robot standing in front of Desk 11 facing +x (yaw ~ 0), holding tote.
            gx_lo, gx_hi = (-0.025, 0.045) if wide else (-0.020, 0.030)
            gy_lim = 0.140 if wide else 0.060
            gx = GOAL_NOMINAL_DEST_XY[0] + gx_lo + (gx_hi - gx_lo) * torch.rand(k, device=self.device)
            gy = GOAL_NOMINAL_DEST_XY[1] + (torch.rand(k, device=self.device) * 2.0 - 1.0) * gy_lim
            err_x = -0.035 + 0.080 * torch.rand(k, device=self.device)
            err_y = (torch.rand(k, device=self.device) * 2.0 - 1.0) * 0.045
            yaw_err = (torch.rand(k, device=self.device) * 2.0 - 1.0) * 0.080
            px = torch.clamp(gx - 0.425 + err_x, max=DEST_EDGE_X - 0.225)
            py = gy + err_y
            pz = torch.full((k,), self.pelvis_z_nom, device=self.device)
            qp[:, 0] = px
            qp[:, 1] = py
            qp[:, 2] = pz
            qp[:, 3] = yaw_err

            # Tote carried in front of pelvis at carry band, rotated -pi/2 (WestGrip=left +y, EastGrip=right -y).
            carry_x = 0.335 + 0.020 * torch.rand(k, device=self.device)
            carry_z = 0.220 + 0.035 * torch.rand(k, device=self.device)
            cp, sp = torch.cos(yaw_err), torch.sin(yaw_err)
            tx = px + cp * carry_x
            ty = py + sp * carry_x
            tz = pz + carry_z - 0.104
            tyaw = yaw_err - math.pi / 2.0 + (torch.rand(k, device=self.device) * 2.0 - 1.0) * 0.03
            qp[:, self.tote_q : self.tote_q + 3] = torch.stack([tx, ty, tz], dim=-1)
            qp[:, self.tote_q + 3 : self.tote_q + 7] = yaw_to_quat_wxyz(tyaw)

            ct, st = torch.cos(tyaw), torch.sin(tyaw)
            for bi, bq in enumerate(self.bottle_qs):
                sx, sy = float(TOTE_SLOTS_LOCAL_NP[bi, 0]), float(TOTE_SLOTS_LOCAL_NP[bi, 1])
                bx = tx + ct * sx - st * sy
                by = ty + st * sx + ct * sy
                bz = tz + 0.011
                qp[:, bq : bq + 3] = torch.stack([bx, by, bz], dim=-1)
                qp[:, bq + 3 : bq + 7] = yaw_to_quat_wxyz(tyaw)

            closed_slide = torch.full((k,), DEX1_SLIDE_CLOSED_M, device=self.device)
            qp[:, self.lf1_q] = closed_slide
            qp[:, self.lf2_q] = closed_slide
            qp[:, self.rf1_q] = closed_slide
            qp[:, self.rf2_q] = closed_slide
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

        # Gentle standing SONIC pelvis sway perturbation.
        sway = torch.zeros_like(self.pelvis_nom)
        if self.cfg.pelvis_sway_xy_m > 0.0:
            t_phase = self.step_count.float().unsqueeze(-1) * 0.35
            sway[:, 0:1] = self.cfg.pelvis_sway_xy_m * torch.sin(t_phase)
            sway[:, 1:2] = self.cfg.pelvis_sway_xy_m * torch.cos(t_phase * 0.7)
            sway[:, 2:3] = self.cfg.pelvis_sway_z_m * torch.sin(t_phase * 1.1)
            sway[:, 3:4] = self.cfg.pelvis_sway_yaw_rad * torch.cos(t_phase * 0.5)
        pelvis_cmd = self.pelvis_nom + sway

        # Execute 5 interpolated 50 Hz ticks with exact NablaEngine gradients!
        n_ticks = self.cfg.ticks_per_decision
        for ti in range(1, n_ticks + 1):
            alpha = float(ti) / float(n_ticks)
            u_t = start_upper + alpha * (target_upper - start_upper)
            o_t = start_open + alpha * (target_open - start_open)
            ctrl_t = self._build_ctrl(pelvis_cmd, u_t, o_t)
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
            )
            self.qpos, self.qvel, self.warm = out[0], out[1], out[2]
            self.xpos, self.xquat = out[4], out[5]

        self.cmd_upper_dds = target_upper
        self.cmd_openings = target_open
        self.prev_q_upper_dds = prev_q_upper
        self.prev_tote_pelvis = prev_tote_pel
        self.step_count = self.step_count + 1

        reward, info = self._compute_reward(act)
        done = self.step_count >= self.cfg.max_steps
        obs = self.compute_obs()
        return obs, reward, done, info

    def _compute_reward(self, act: torch.Tensor) -> tuple[torch.Tensor, dict[str, torch.Tensor]]:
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
            # 1. Multi-scale bilateral reach funnel to WestGrip (left) & EastGrip (right) rim handles.
            r_reach = (
                1.0 * (torch.exp(-4.0 * d_l) + torch.exp(-4.0 * d_r))
                + 1.5 * (torch.exp(-18.0 * d_l) + torch.exp(-18.0 * d_r))
            )

            # 2. Jaw orientation alignment (only rewarded near the tote so arms never pose in empty air).
            lx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(lw_quat, self.unit_x))
            rx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(rw_quat, self.unit_x))
            des_lx = torch.tensor([0.78, -0.25, -0.57], device=self.device)
            des_rx = torch.tensor([0.78, 0.25, -0.57], device=self.device)
            close_gate_l = torch.exp(-5.0 * d_l)
            close_gate_r = torch.exp(-5.0 * d_r)
            r_orient = 0.4 * (
                close_gate_l * torch.clamp((lx_pel * des_lx).sum(dim=-1), 0.0, 1.0)
                + close_gate_r * torch.clamp((rx_pel * des_rx).sum(dim=-1), 0.0, 1.0)
            )

            # 3. Jaw pinch timing: reward closing ONLY when within 4 cm of the rim (no free reward far away!).
            near_l = torch.sigmoid((0.042 - d_l) * 80.0)
            near_r = torch.sigmoid((0.042 - d_r) * 80.0)
            o_l, o_r = self.cmd_openings[:, 0], self.cmd_openings[:, 1]
            r_pinch = (
                1.5 * (near_l * (1.0 - o_l) + near_r * (1.0 - o_r))
                - 0.25 * ((1.0 - near_l) * (1.0 - o_l) + (1.0 - near_r) * (1.0 - o_r))
            )

            # 4. Stability-gated lift clearance & tuck into canonical carry band!
            clearance = torch.clamp(tote_pos[:, 2] - DESK_SOURCE_Z, 0.0, 0.22)
            r_lift = 16.0 * (clearance / 0.14) * stability

            grip_mid = 0.5 * (lg_pel + rg_pel)
            carry_mid_target = torch.tensor([0.34, 0.0, 0.24], device=self.device)
            tuck_err = torch.norm(grip_mid - carry_mid_target, dim=-1)
            lifted_gate = torch.sigmoid((clearance - 0.04) * 45.0)
            r_tuck = 8.0 * lifted_gate * torch.exp(-7.0 * tuck_err) * stability

            # Exact physical success check matching benchmarks.py:grade_grasp_tote!
            tote_lifted = (clearance >= 0.08) & (tote_upright >= math.cos(math.radians(18.0)))
            both_close = (d_l <= 0.045) & (d_r <= 0.045) & (o_l <= 0.35) & (o_r <= 0.35)
            tucked = (
                (grip_mid[:, 0] >= 0.24)
                & (grip_mid[:, 0] <= 0.44)
                & (grip_mid[:, 2] >= 0.14)
                & (grip_mid[:, 2] <= 0.34)
            )
            passed = tote_lifted & both_close & tucked & bottles_ok
            r_success = 6.0 * passed.float()

            # Multiply task progress by stability so knocking bottles never pays off!
            reward = (r_reach + r_orient + r_pinch) * (0.25 + 0.75 * stability) + r_lift + r_tuck + r_success - posture_pen - smooth_pen

            info = {
                "passed": passed.float(),
                "clearance_m": clearance,
                "d_rim_m": 0.5 * (d_l + d_r),
                "tote_upright": tote_upright,
                "bottles_ok": bottles_ok.float(),
                "tucked": tucked.float(),
            }
        else:
            # set_down_tote: move tote over goal_world, lower to DESK_DEST_Z, release & withdraw!
            err_xy = torch.norm(tote_pos[:, :2] - self.goal_world[:, :2], dim=-1)
            err_z = torch.abs(tote_pos[:, 2] - DESK_DEST_Z)
            seated = torch.sigmoid((0.018 - err_z) * 120.0) * torch.sigmoid((0.06 - err_xy) * 40.0)

            r_place = (4.0 * torch.exp(-8.0 * err_xy) + 4.0 * torch.exp(-15.0 * err_z)) * stability
            o_l, o_r = self.cmd_openings[:, 0], self.cmd_openings[:, 1]
            hand_clear = torch.clamp(0.5 * (lg_world[:, 2] + rg_world[:, 2]) - (DESK_DEST_Z + 0.14), 0.0, 0.16)
            r_release = seated * (2.5 * (o_l + o_r) + 12.0 * (hand_clear / 0.10)) * stability

            passed = (
                (err_xy <= 0.10)
                & (err_z <= 0.015)
                & (tote_upright >= math.cos(math.radians(12.0)))
                & (o_l >= 0.75)
                & (o_r >= 0.75)
                & (hand_clear >= 0.06)
                & bottles_ok
            )
            reward = r_place + r_release + 6.0 * passed.float() - posture_pen - smooth_pen
            info = {
                "passed": passed.float(),
                "err_xy_m": err_xy,
                "err_z_m": err_z,
                "tote_upright": tote_upright,
                "bottles_ok": bottles_ok.float(),
                "hand_clear_m": hand_clear,
            }

        return reward, info
