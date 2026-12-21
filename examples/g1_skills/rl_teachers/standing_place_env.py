"""Vectorized GPU NablaEngine environment for standing multi-bottle ``Place`` RL teacher.

Trains a single bimanual privileged standing ``Place`` teacher across:
- Both hands (``hand=0`` left, ``hand=1`` right),
- All 3 bottle families (``Amber``, round-foot ``Chestnut``, ``Wine``),
- All 6 tote slots (``slot_idx in 0..5``),
- Full clutter spectrum ``occ0..occ5`` (weighted heavily toward crowded ``occ4`` & ``occ5``),
- Wide Desk-10 pose/mass/friction randomization + SONIC pelvis sway,
using exact NablaEngine per-bottle floor support forces and zero-robot-contact verification
matching ``benchmarks.py:grade_place`` bit-for-bit.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path

import mujoco
from nablaengine import torch_ffi
import numpy as np
import torch

from examples.g1_skills.rl_teachers.standing_tote_env import (
    ACTION_HALF_RANGE_DDS,
    DEFAULT_UPPER_DDS,
    DESK_SOURCE_Z,
    DEX1_SLIDE_CLOSED_M,
    DEX1_SLIDE_OPEN_M,
    GRIP_PIVOT_M,
    MARK_XY_SOURCE,
    READY_UPPER_DDS,
    TOTE_NOMINAL_SOURCE_XY,
    TOTE_SLOTS_LOCAL_NP,
    finger_slide_to_opening,
    opening_to_finger_slide,
    quat_inv_rotate_vec,
    quat_rotate_vec,
    yaw_to_quat_wxyz,
)

# Verified median Pick-completion elevated holding postures (waist[3], left[7], right[7]).
LEFT_HOLD_UPPER_DDS = np.array(
    [
        0.0,
        0.0,
        -0.12,
        -0.63,
        0.81,
        -0.34,
        1.13,
        -0.79,
        -0.08,
        -0.69,  # left arm elevated holding bottle above loose zone
        0.20,
        -0.20,
        0.00,
        0.60,
        0.00,
        0.00,
        0.00,  # right arm resting ready
    ],
    dtype=np.float32,
)
RIGHT_HOLD_UPPER_DDS = np.array(
    [
        0.0,
        0.0,
        -0.12,
        0.20,
        0.20,
        0.00,
        0.60,
        0.00,
        0.00,
        0.00,  # left arm resting ready
        -0.63,
        -0.81,
        0.34,
        1.13,
        0.79,
        -0.08,
        0.69,  # right arm elevated holding bottle (exact mirror of left)
    ],
    dtype=np.float32,
)

# Bottle indices in g1_standing_full_v2.xml:
#   0: Chestnut01, 1: Chestnut02, 2: Amber01, 3: Amber02, 4: Wine01, 5: Wine02
# Family index (matching visuomotor_codec._BOTTLE_FAMILIES = ("amber", "chestnut", "wine")):
_BOTTLE_FAMILY_BY_IDX = (1, 1, 0, 0, 2, 2)
# Active held bottle candidates: 1 per family (Chestnut02=1, Amber02=3, Wine02=5)
_HELD_CANDIDATES = (1, 3, 5)
# Vertical grip center offset above bottle base (m) when grasped around body.
_BOTTLE_GRIP_Z_OFFSET_M = 0.086


@dataclass
class StandingPlaceEnvConfig:
    xml_path: Path
    task: str = "place"
    num_envs: int = 2048
    max_steps: int = 45  # 4.5 s at 10 Hz
    wide: bool = True
    device: str = "cuda:0"
    solver_iterations: int = 10
    substeps_per_50hz: int = 10
    ticks_per_decision: int = 5
    max_joint_step_rad: float = 0.22
    max_pitch_step_rad: float = 0.09
    max_opening_step: float = 0.25
    grad_decay: float = 0.92
    friction_range: tuple[float, float] = (0.72, 1.32)
    pelvis_sway_xy_m: float = 0.006
    pelvis_sway_z_m: float = 0.005
    pelvis_sway_yaw_rad: float = 0.012
    strict_bottles: bool = True


class NablaStandingPlaceEnv:
    """Batched GPU NablaEngine environment for wide crowded multi-bottle ``Place``."""

    OBS_DIM: int = 110
    ACT_DIM: int = 17  # waist_pitch(1) + left_arm(7) + right_arm(7) + openings(2)

    def __init__(self, cfg: StandingPlaceEnvConfig) -> None:
        self.cfg = cfg
        self.device = torch.device(cfg.device)
        self.n = int(cfg.num_envs)
        self.model = mujoco.MjModel.from_xml_path(str(cfg.xml_path))
        meta_path = cfg.xml_path.with_suffix(".meta.json")
        self.meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}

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

        self._resolve_indices()
        self.default_upper_dds = torch.tensor(DEFAULT_UPPER_DDS, device=self.device)
        self.ready_upper_dds = torch.tensor(READY_UPPER_DDS, device=self.device)
        self.left_hold_upper_dds = torch.tensor(LEFT_HOLD_UPPER_DDS, device=self.device)
        self.right_hold_upper_dds = torch.tensor(RIGHT_HOLD_UPPER_DDS, device=self.device)
        self.action_half_range = torch.tensor(ACTION_HALF_RANGE_DDS, device=self.device)
        self.q_min = torch.tensor(self._upper_ranges[:, 0], dtype=torch.float32, device=self.device)
        self.q_max = torch.tensor(self._upper_ranges[:, 1], dtype=torch.float32, device=self.device)

        self.grip_pivot_vec = torch.tensor([GRIP_PIVOT_M, 0.0, 0.0], dtype=torch.float32, device=self.device)
        self.unit_x = torch.tensor([1.0, 0.0, 0.0], dtype=torch.float32, device=self.device)
        self.unit_y = torch.tensor([0.0, 1.0, 0.0], dtype=torch.float32, device=self.device)
        self.unit_z = torch.tensor([0.0, 0.0, 1.0], dtype=torch.float32, device=self.device)
        self.tote_slots_local = torch.tensor(TOTE_SLOTS_LOCAL_NP, dtype=torch.float32, device=self.device)
        self.bottle_family_lut = torch.tensor(_BOTTLE_FAMILY_BY_IDX, dtype=torch.long, device=self.device)
        self.held_candidates = torch.tensor(_HELD_CANDIDATES, dtype=torch.long, device=self.device)
        self.bottle_bids_t = torch.tensor(self.bottle_bids, dtype=torch.long, device=self.device)

        # Simulation buffers
        self.qpos = torch.zeros((self.n, self.model.nq), dtype=torch.float32, device=self.device)
        self.qvel = torch.zeros((self.n, self.model.nv), dtype=torch.float32, device=self.device)
        self.warm = torch.zeros((self.n, self.model.nv), dtype=torch.float32, device=self.device)
        self.friction = torch.ones((self.n,), dtype=torch.float32, device=self.device)
        self.com_zero = torch.zeros((self.n, 3), dtype=torch.float32, device=self.device)

        self.pelvis_nom = torch.zeros((self.n, 4), dtype=torch.float32, device=self.device)
        self.pelvis_drift_x = torch.zeros((self.n,), dtype=torch.float32, device=self.device)
        self.tote_init_xy = torch.zeros((self.n, 2), dtype=torch.float32, device=self.device)
        self.cmd_upper_dds = self.default_upper_dds.unsqueeze(0).repeat(self.n, 1)
        self.cmd_openings = torch.ones((self.n, 2), dtype=torch.float32, device=self.device)
        self.prev_q_upper_dds = self.default_upper_dds.unsqueeze(0).repeat(self.n, 1)
        self.prev_held_pelvis = torch.zeros((self.n, 3), dtype=torch.float32, device=self.device)
        self.step_count = torch.zeros((self.n,), dtype=torch.long, device=self.device)
        self.xpos = torch.zeros((self.n, self.model.nbody, 3), dtype=torch.float32, device=self.device)
        self.xquat = torch.zeros((self.n, self.model.nbody, 4), dtype=torch.float32, device=self.device)

        # Episode task assignments per world
        self.active_hand = torch.zeros((self.n,), dtype=torch.long, device=self.device)  # 0=L, 1=R
        self.held_idx = torch.full((self.n,), 3, dtype=torch.long, device=self.device)  # 0..5
        self.target_slot_idx = torch.zeros((self.n,), dtype=torch.long, device=self.device)  # 0..5
        self.slot_occ_mask = torch.zeros((self.n, 6), dtype=torch.float32, device=self.device)
        self.neighbor_mask = torch.zeros((self.n, 6), dtype=torch.bool, device=self.device)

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
        ranges[2] = np.array([-0.35, 0.38], dtype=np.float64)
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
            self.bottle_qs.append(_j_qpos(f"{bname}_free"))
            self.bottle_bids.append(_b_idx(bname))

        self.pelvis_bid = _b_idx("pelvis_yaw")
        self.left_wrist_bid = _b_idx("main__left_wrist_yaw_link")
        self.right_wrist_bid = _b_idx("main__right_wrist_yaw_link")
        self.tote_bid = _b_idx("tote")
        self.pelvis_z_nom = float(self.meta.get("pelvis_z_nominal", 0.793))

        # Exact contact pair lookup tables: (6, npair) bottle-to-tote_Floor,
        # (2, 6, npair) left/right Dex1 finger pads to each bottle, and (npair,) robot-to-obj!
        tote_floor_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "tote_Floor")
        assert tote_floor_gid >= 0, "Missing geom tote_Floor"
        obj_bids = {self.tote_bid, *self.bottle_bids}
        robot_bids = {b for b in range(1, m.nbody) if b not in obj_bids}
        bid_to_bidx = {bid: idx for idx, bid in enumerate(self.bottle_bids)}
        lf_bids = {
            _b_idx("main__left_hand__finger_1"),
            _b_idx("main__left_hand__finger_2"),
            self.left_wrist_bid,
        }
        rf_bids = {
            _b_idx("main__right_hand__finger_1"),
            _b_idx("main__right_hand__finger_2"),
            self.right_wrist_bid,
        }

        npair = max(1, int(m.npair))
        m_bfloor = np.zeros((6, npair), dtype=np.float32)
        m_hand_bot = np.zeros((2, 6, npair), dtype=np.float32)
        m_rob = np.zeros(npair, dtype=np.float32)
        for p in range(m.npair):
            g1, g2 = int(m.pair_geom1[p]), int(m.pair_geom2[p])
            b1, b2 = int(m.geom_bodyid[g1]), int(m.geom_bodyid[g2])
            if g1 == tote_floor_gid and b2 in bid_to_bidx:
                m_bfloor[bid_to_bidx[b2], p] = 1.0
            elif g2 == tote_floor_gid and b1 in bid_to_bidx:
                m_bfloor[bid_to_bidx[b1], p] = 1.0
            if b1 in lf_bids and b2 in bid_to_bidx:
                m_hand_bot[0, bid_to_bidx[b2], p] = 1.0
            elif b2 in lf_bids and b1 in bid_to_bidx:
                m_hand_bot[0, bid_to_bidx[b1], p] = 1.0
            if b1 in rf_bids and b2 in bid_to_bidx:
                m_hand_bot[1, bid_to_bidx[b2], p] = 1.0
            elif b2 in rf_bids and b1 in bid_to_bidx:
                m_hand_bot[1, bid_to_bidx[b1], p] = 1.0
            if (b1 in robot_bids and b2 in obj_bids) or (b2 in robot_bids and b1 in obj_bids):
                m_rob[p] = 1.0

        self.pair_bottle_floor = torch.tensor(m_bfloor, device=self.device)  # (6, npair)
        self.pair_hand_bottle = torch.tensor(m_hand_bot, device=self.device)  # (2, 6, npair)
        self.pair_robot_obj = torch.tensor(m_rob, device=self.device)  # (npair,)

    def _build_ctrl(
        self,
        pelvis_cmd: torch.Tensor,
        upper_dds: torch.Tensor,
        openings: torch.Tensor,
    ) -> torch.Tensor:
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

    @torch.no_grad()
    def reset(self, env_ids: torch.Tensor | None = None) -> torch.Tensor:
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

        lo_f, hi_f = self.cfg.friction_range
        self.friction[ids] = lo_f + (hi_f - lo_f) * torch.rand(k, device=self.device)

        # Sample task configuration per world: hand (L/R), bottle family (Chestnut/Amber/Wine), slot (0..5), occ (0..5).
        hand = torch.randint(0, 2, (k,), device=self.device)
        held_choice = torch.randint(0, 3, (k,), device=self.device)
        held_idx = self.held_candidates[held_choice]
        target_slot = torch.randint(0, 6, (k,), device=self.device)
        # Heavily weight crowded occ4 & occ5 (50% occ5, 20% occ4, 30% occ0..3)!
        u_occ = torch.rand(k, device=self.device)
        occ = torch.where(
            u_occ < 0.50,
            torch.full((k,), 5, dtype=torch.long, device=self.device),
            torch.where(
                u_occ < 0.70,
                torch.full((k,), 4, dtype=torch.long, device=self.device),
                torch.randint(0, 4, (k,), device=self.device),
            ),
        )
        self.active_hand[ids] = hand
        self.held_idx[ids] = held_idx
        self.target_slot_idx[ids] = target_slot

        # Robot standing in front of Desk 10 facing -x (yaw = pi).
        r_max = 0.049 if wide else 0.038
        yaw_max = 0.050 if wide else 0.045
        rad = torch.sqrt(torch.rand(k, device=self.device)) * r_max
        ang = torch.rand(k, device=self.device) * (2.0 * math.pi)
        px = MARK_XY_SOURCE[0] + rad * torch.cos(ang)
        py = MARK_XY_SOURCE[1] + rad * torch.sin(ang)
        pz = torch.full((k,), self.pelvis_z_nom, device=self.device) + (
            torch.rand(k, device=self.device) - 0.5
        ) * 0.010
        pyaw = math.pi + (torch.rand(k, device=self.device) * 2.0 - 1.0) * yaw_max
        qp[:, 0] = px
        qp[:, 1] = py
        qp[:, 2] = pz
        qp[:, 3] = pyaw

        # Initial Pick-completion posture (left or right hand holding bottle above desk).
        is_right = (hand == 1).unsqueeze(-1)
        upper_init = torch.where(
            is_right,
            self.right_hold_upper_dds.unsqueeze(0).expand(k, -1),
            self.left_hold_upper_dds.unsqueeze(0).expand(k, -1),
        ).clone()
        # Randomize Pick end-pose height/reach so policy generalizes across real Pick policy outputs!
        upper_init[:, 2] += (torch.rand(k, device=self.device) - 0.5) * 0.08
        upper_init[:, 3:] += (torch.rand((k, 14), device=self.device) - 0.5) * 0.14
        qp[:, self.dds_qpos_idx] = torch.clamp(upper_init, self.q_min, self.q_max)
        upper_init = qp[:, self.dds_qpos_idx].clone()

        # Close active jaw firmly around bottle, keep inactive jaw open.
        open_s = torch.full((k,), DEX1_SLIDE_OPEN_M, device=self.device)
        closed_s = torch.full((k,), DEX1_SLIDE_CLOSED_M, device=self.device)
        l_s = torch.where(hand == 0, closed_s, open_s)
        r_s = torch.where(hand == 1, closed_s, open_s)
        qp[:, self.lf1_q] = l_s
        qp[:, self.lf2_q] = l_s
        qp[:, self.rf1_q] = r_s
        qp[:, self.rf2_q] = r_s
        openings_init = torch.stack([(hand == 1).float(), (hand == 0).float()], dim=-1)

        # Tote resting on Desk 10 at yaw = +pi/2 + jitter.
        tx_jit = 0.032 if wide else 0.022
        ty_jit = 0.028 if wide else 0.020
        tyaw_jit = 0.08 if wide else 0.06
        tx = TOTE_NOMINAL_SOURCE_XY[0] + (torch.rand(k, device=self.device) * 2.0 - 1.0) * tx_jit
        ty = TOTE_NOMINAL_SOURCE_XY[1] + (torch.rand(k, device=self.device) * 2.0 - 1.0) * ty_jit
        tz = torch.full((k,), DESK_SOURCE_Z + 0.001, device=self.device)
        tyaw = (math.pi / 2.0) + (torch.rand(k, device=self.device) * 2.0 - 1.0) * tyaw_jit
        qp[:, self.tote_q : self.tote_q + 3] = torch.stack([tx, ty, tz], dim=-1)
        qp[:, self.tote_q + 3 : self.tote_q + 7] = yaw_to_quat_wxyz(tyaw)
        self.tote_init_xy[ids] = torch.stack([tx, ty], dim=-1)

        # Temporarily park all 6 bottles far out of collision to compute exact active grip FK.
        for bi, bq in enumerate(self.bottle_qs):
            qp[:, bq : bq + 3] = torch.stack(
                [
                    torch.full((k,), 3.5 + 0.30 * bi, device=self.device),
                    torch.full((k,), 3.5, device=self.device),
                    torch.full((k,), 0.25, device=self.device),
                ],
                dim=-1,
            )
            qp[:, bq + 3 : bq + 7] = yaw_to_quat_wxyz(torch.zeros(k, device=self.device))

        self.qpos[ids] = qp
        self.qvel[ids] = 0.0
        self.warm[ids] = 0.0
        self.pelvis_nom[ids] = qp[:, 0:4]
        # Desk 10 faces -x, so SONIC backward CoM shift during reach is +x.
        self.pelvis_drift_x[ids] = -0.015 + 0.045 * torch.rand(k, device=self.device)
        self.cmd_upper_dds[ids] = upper_init
        self.cmd_openings[ids] = openings_init
        ctrl_fk = self._build_ctrl(self.pelvis_nom, self.cmd_upper_dds, self.cmd_openings)
        out_fk = torch_ffi.step(
            self.qpos, self.qvel, self.warm, ctrl_fk, self.friction, self.com_zero,
            iterations=1, substeps=1, kinematics=True,
        )
        xp_fk, xq_fk = out_fk[4][ids], out_fk[5][ids]
        lg_w = xp_fk[:, self.left_wrist_bid] + quat_rotate_vec(xq_fk[:, self.left_wrist_bid], self.grip_pivot_vec)
        rg_w = xp_fk[:, self.right_wrist_bid] + quat_rotate_vec(xq_fk[:, self.right_wrist_bid], self.grip_pivot_vec)
        hold_grip_w = torch.where(is_right, rg_w, lg_w)

        # Assign neighbor bottles to non-target slots cleanly (vectorized via random permutation).
        # Build slot_occ_mask (k, 6) and neighbor_mask (k, 6).
        slot_occ = torch.zeros((k, 6), dtype=torch.float32, device=self.device)
        nb_mask = torch.zeros((k, 6), dtype=torch.bool, device=self.device)
        ct, st = torch.cos(tyaw), torch.sin(tyaw)

        # Random priority per slot; force target_slot to rank last so top `occ` slots are never target_slot.
        slot_scores = torch.rand((k, 6), device=self.device)
        row_ar = torch.arange(k, device=self.device)
        slot_scores[row_ar, target_slot] = 2.0  # guaranteed last in ascending argsort
        slot_order = torch.argsort(slot_scores, dim=-1)  # (k, 6), cols 0..4 are non-target slots

        # Map the 5 non-held bottles into cols 0..4 of slot_order!
        # bottle_scores: force held_idx to rank last (col 5).
        b_scores = torch.rand((k, 6), device=self.device)
        b_scores[row_ar, held_idx] = 2.0
        b_order = torch.argsort(b_scores, dim=-1)  # cols 0..4 are non-held bottles

        # Populate neighbor positions for ranks r = 0..4 when r < occ.
        for r in range(5):
            active_r = r < occ  # (k,) bool
            s_r = slot_order[:, r]  # (k,) slot index
            b_r = b_order[:, r]  # (k,) bottle index
            sxy = self.tote_slots_local[s_r]  # (k, 2)
            jx = (torch.rand(k, device=self.device) - 0.5) * 0.008
            jy = (torch.rand(k, device=self.device) - 0.5) * 0.008
            bx = tx + ct * (sxy[:, 0] + jx) - st * (sxy[:, 1] + jy)
            by = ty + st * (sxy[:, 0] + jx) + ct * (sxy[:, 1] + jy)
            bz = tz + 0.011
            byaw = tyaw + (torch.rand(k, device=self.device) - 0.5) * 0.30
            bq_quat = yaw_to_quat_wxyz(byaw)
            for bi, bq in enumerate(self.bottle_qs):
                mask_bi = active_r & (b_r == bi)
                if mask_bi.any():
                    qp[mask_bi, bq : bq + 3] = torch.stack([bx[mask_bi], by[mask_bi], bz[mask_bi]], dim=-1)
                    qp[mask_bi, bq + 3 : bq + 7] = bq_quat[mask_bi]
                    nb_mask[mask_bi, bi] = True
            slot_occ[active_r, s_r[active_r]] = 1.0

        # Place the active held bottle dead-center inside the closed holding Dex1 jaw!
        held_pos = hold_grip_w.clone()
        held_pos[:, 2] = held_pos[:, 2] - _BOTTLE_GRIP_Z_OFFSET_M
        held_yaw = pyaw + (torch.rand(k, device=self.device) - 0.5) * 0.35
        held_quat = yaw_to_quat_wxyz(held_yaw)
        for bi, bq in enumerate(self.bottle_qs):
            mask_h = held_idx == bi
            if mask_h.any():
                qp[mask_h, bq : bq + 3] = held_pos[mask_h]
                qp[mask_h, bq + 3 : bq + 7] = held_quat[mask_h]

        self.slot_occ_mask[ids] = slot_occ
        self.neighbor_mask[ids] = nb_mask
        self.qpos[ids] = qp
        self.qvel[ids] = qv
        self.warm[ids] = 0.0
        self.prev_q_upper_dds[ids] = upper_init
        self.step_count[ids] = 0

        ctrl_hold = self._build_ctrl(self.pelvis_nom, self.cmd_upper_dds, self.cmd_openings)
        if k == self.n:
            for _ in range(3):
                out = torch_ffi.step(
                    self.qpos, self.qvel, self.warm, ctrl_hold, self.friction, self.com_zero,
                    iterations=self.cfg.solver_iterations, substeps=self.cfg.substeps_per_50hz, kinematics=True,
                )
                self.qpos, self.qvel, self.warm = out[0], out[1], out[2]
                self.xpos, self.xquat = out[4], out[5]
        else:
            out = torch_ffi.step(
                self.qpos, self.qvel, self.warm, ctrl_hold, self.friction, self.com_zero,
                iterations=1, substeps=1, kinematics=True,
            )
            self.xpos[ids] = out[4][ids]
            self.xquat[ids] = out[5][ids]

        # Initialize finite-diff held bottle velocity tracker.
        pel_pos = self.xpos[:, self.pelvis_bid]
        pel_quat = self.xquat[:, self.pelvis_bid]
        held_bids_w = self.bottle_bids_t[self.held_idx]
        held_w = self.xpos[torch.arange(self.n, device=self.device), held_bids_w]
        self.prev_held_pelvis[ids] = quat_inv_rotate_vec(pel_quat[ids], held_w[ids] - pel_pos[ids])
        return self.compute_obs()

    def compute_obs(self) -> torch.Tensor:
        """Compute 110D pelvis-frame privileged observation (100% parity with G1SkillHarness)."""
        ar = torch.arange(self.n, device=self.device)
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
        lw_pos, lw_quat = self.xpos[:, self.left_wrist_bid], self.xquat[:, self.left_wrist_bid]
        rw_pos, rw_quat = self.xpos[:, self.right_wrist_bid], self.xquat[:, self.right_wrist_bid]
        lg_world = lw_pos + quat_rotate_vec(lw_quat, self.grip_pivot_vec)
        rg_world = rw_pos + quat_rotate_vec(rw_quat, self.grip_pivot_vec)
        lg_pel = quat_inv_rotate_vec(pel_quat, lg_world - pel_pos)
        rg_pel = quat_inv_rotate_vec(pel_quat, rg_world - pel_pos)
        lx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(lw_quat, self.unit_x))
        lz_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(lw_quat, self.unit_z))
        rx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(rw_quat, self.unit_x))
        rz_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(rw_quat, self.unit_z))

        hand_oh = torch.nn.functional.one_hot(self.active_hand, num_classes=2).float()
        fam_idx = self.bottle_family_lut[self.held_idx]
        fam_oh = torch.nn.functional.one_hot(fam_idx, num_classes=3).float()

        held_bids_w = self.bottle_bids_t[self.held_idx]
        held_pos_w = self.xpos[ar, held_bids_w]
        held_quat_w = self.xquat[ar, held_bids_w]
        held_pos_pel = quat_inv_rotate_vec(pel_quat, held_pos_w - pel_pos)
        held_z_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(held_quat_w, self.unit_z))
        held_vel_pel = (held_pos_pel - self.prev_held_pelvis) / 0.1

        tote_pos_w = self.xpos[:, self.tote_bid]
        tote_quat_w = self.xquat[:, self.tote_bid]
        tote_pos_pel = quat_inv_rotate_vec(pel_quat, tote_pos_w - pel_pos)
        tx_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(tote_quat_w, self.unit_x))
        tz_pel = quat_inv_rotate_vec(pel_quat, quat_rotate_vec(tote_quat_w, self.unit_z))

        sxy = self.tote_slots_local[self.target_slot_idx]  # (N, 2)
        slot_local_3 = torch.cat([sxy, torch.full((self.n, 1), 0.009, device=self.device)], dim=-1)
        slot_pos_w = tote_pos_w + quat_rotate_vec(tote_quat_w, slot_local_3)
        slot_pos_pel = quat_inv_rotate_vec(pel_quat, slot_pos_w - pel_pos)

        active_grip_pel = torch.where((self.active_hand == 1).unsqueeze(-1), rg_pel, lg_pel)
        rel_bottle_to_slot = slot_pos_pel - held_pos_pel
        rel_grip_to_slot = slot_pos_pel - active_grip_pel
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
                hand_oh,  # 2
                fam_oh,  # 3
                held_pos_pel,  # 3
                held_z_pel,  # 3
                held_vel_pel,  # 3
                slot_pos_pel,  # 3
                rel_bottle_to_slot,  # 3
                rel_grip_to_slot,  # 3
                tote_pos_pel,  # 3
                tx_pel,  # 3
                tz_pel,  # 3
                self.slot_occ_mask,  # 6
                progress,  # 1
            ],
            dim=-1,
        )

    def step(
        self, action: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, dict[str, torch.Tensor]]:
        act = torch.clamp(action, -1.0, 1.0)
        ar = torch.arange(self.n, device=self.device)
        prev_q_upper = self.qpos[:, self.dds_qpos_idx].detach()
        pel_pos_prev = self.xpos[:, self.pelvis_bid].detach()
        pel_quat_prev = self.xquat[:, self.pelvis_bid].detach()
        held_bids_w = self.bottle_bids_t[self.held_idx]
        prev_held_pel = quat_inv_rotate_vec(
            pel_quat_prev, self.xpos[ar, held_bids_w].detach() - pel_pos_prev
        )

        start_upper = self.cmd_upper_dds
        start_open = self.cmd_openings
        zeros_wr = torch.zeros((self.n, 2), dtype=torch.float32, device=self.device)
        act_full_17 = torch.cat([zeros_wr, act[:, 0:1], act[:, 1:15]], dim=-1)
        # Center action space around per-hand elevated hold posture so act=0 holds bottle
        # level and upright instead of twisting the wrist toward READY_UPPER_DDS!
        is_right = (self.active_hand == 1).unsqueeze(-1)
        center_upper = torch.where(
            is_right,
            self.right_hold_upper_dds.unsqueeze(0),
            self.left_hold_upper_dds.unsqueeze(0),
        )
        desired_upper = torch.clamp(
            center_upper + self.action_half_range * act_full_17,
            self.q_min,
            self.q_max,
        )
        max_step_vec = torch.full((17,), self.cfg.max_joint_step_rad, dtype=torch.float32, device=self.device)
        max_step_vec[0:2] = 0.0
        max_step_vec[2] = self.cfg.max_pitch_step_rad
        delta_upper = torch.clamp(desired_upper - start_upper, -max_step_vec, max_step_vec)
        target_upper = torch.clamp(start_upper + delta_upper, self.q_min, self.q_max)

        # Closed-biased opening map for Place: act <= 0 keeps jaw firmly closed (0.0),
        # eliminating half-open tick-0 bottle slip while act in (0, 1] smoothly opens to release!
        raw_open = torch.clamp(act[:, 15:17], 0.0, 1.0)
        dopen = torch.clamp(raw_open - start_open, -self.cfg.max_opening_step, self.cfg.max_opening_step)
        target_open = torch.clamp(start_open + dopen, 0.0, 1.0)

        sway = torch.zeros_like(self.pelvis_nom)
        if self.cfg.pelvis_sway_xy_m > 0.0:
            t_phase = self.step_count.float().unsqueeze(-1) * 0.35
            sway[:, 0:1] = self.cfg.pelvis_sway_xy_m * torch.sin(t_phase)
            sway[:, 1:2] = self.cfg.pelvis_sway_xy_m * torch.cos(t_phase * 0.7)
            sway[:, 2:3] = self.cfg.pelvis_sway_z_m * torch.sin(t_phase * 1.1)
            sway[:, 3:4] = self.cfg.pelvis_sway_yaw_rad * torch.cos(t_phase * 0.5)
        drift_ramp = torch.clamp(self.step_count.float() / 15.0, 0.0, 1.0)
        sway[:, 0] = sway[:, 0] + self.pelvis_drift_x * drift_ramp
        pelvis_cmd = self.pelvis_nom + sway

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
        self.prev_held_pelvis = prev_held_pel
        self.step_count = self.step_count + 1

        assert con_table is not None
        reward, info = self._compute_reward(con_table)
        done = self.step_count >= self.cfg.max_steps
        obs = self.compute_obs()
        return obs, reward, done, info

    def _compute_reward(
        self, con_table: torch.Tensor
    ) -> tuple[torch.Tensor, dict[str, torch.Tensor]]:
        ar = torch.arange(self.n, device=self.device)
        tab = torch_ffi.contact_table(con_table)
        pidx = tab["pair"].long().clamp(0, self.pair_robot_obj.shape[0] - 1)
        fn = torch.where(
            tab["valid"],
            torch.clamp(tab["force_normal"], min=0.0),
            torch.zeros_like(tab["force_normal"]),
        )
        f_robot_obj = (fn * self.pair_robot_obj[pidx]).sum(dim=-1)
        # Per-world normal force between the ACTIVE held bottle and tote_Floor, and active hand pads!
        held_floor_mask = self.pair_bottle_floor[self.held_idx]  # (N, npair)
        f_held_floor = (fn * held_floor_mask.gather(1, pidx)).sum(dim=-1)
        held_grip_mask = self.pair_hand_bottle[self.active_hand, self.held_idx]  # (N, npair)
        f_held_grip = (fn * held_grip_mask.gather(1, pidx)).sum(dim=-1)

        lw_pos, lw_quat = self.xpos[:, self.left_wrist_bid], self.xquat[:, self.left_wrist_bid]
        rw_pos, rw_quat = self.xpos[:, self.right_wrist_bid], self.xquat[:, self.right_wrist_bid]
        lg_world = lw_pos + quat_rotate_vec(lw_quat, self.grip_pivot_vec)
        rg_world = rw_pos + quat_rotate_vec(rw_quat, self.grip_pivot_vec)
        is_right = (self.active_hand == 1).unsqueeze(-1)
        active_grip_w = torch.where(is_right, rg_world, lg_world)
        o_active = torch.where(self.active_hand == 1, self.cmd_openings[:, 1], self.cmd_openings[:, 0])

        tote_pos_w = self.xpos[:, self.tote_bid]
        tote_quat_w = self.xquat[:, self.tote_bid]
        tote_z = tote_pos_w[:, 2]
        tote_upright = quat_rotate_vec(tote_quat_w, self.unit_z)[:, 2]
        tote_drift = torch.norm(tote_pos_w[:, :2] - self.tote_init_xy, dim=-1)
        tote_undisturbed = torch.exp(-12.0 * tote_drift) * torch.clamp(tote_upright, 0.0, 1.0).pow(6)

        # Target slot world coordinates (at tote floor z + 0.009 m).
        sxy = self.tote_slots_local[self.target_slot_idx]
        slot_local_3 = torch.cat([sxy, torch.full((self.n, 1), 0.009, device=self.device)], dim=-1)
        slot_pos_w = tote_pos_w + quat_rotate_vec(tote_quat_w, slot_local_3)

        held_bids_w = self.bottle_bids_t[self.held_idx]
        held_pos_w = self.xpos[ar, held_bids_w]
        held_quat_w = self.xquat[ar, held_bids_w]
        held_upright = torch.clamp(quat_rotate_vec(held_quat_w, self.unit_z)[:, 2], 0.0, 1.0)
        d_xy = torch.norm(held_pos_w[:, :2] - slot_pos_w[:, :2], dim=-1)
        d_z_floor = torch.abs(held_pos_w[:, 2] - slot_pos_w[:, 2])

        # Worst-neighbor bottle stability (never bump or knock ANY already-packed neighbor!).
        nb_min_score = torch.ones((self.n,), dtype=torch.float32, device=self.device)
        neighbors_ok = torch.ones((self.n,), dtype=torch.bool, device=self.device)
        for bi, bid in enumerate(self.bottle_bids):
            is_nb = self.neighbor_mask[:, bi]
            bpos = self.xpos[:, bid]
            bquat = self.xquat[:, bid]
            bz = torch.clamp(quat_rotate_vec(bquat, self.unit_z)[:, 2], 0.0, 1.0)
            brel = quat_inv_rotate_vec(tote_quat_w, bpos - tote_pos_w)
            out_x = torch.relu(torch.abs(brel[:, 0]) - 0.132)
            out_y = torch.relu(torch.abs(brel[:, 1]) - 0.080)
            out_z = torch.relu(torch.abs(brel[:, 2] - 0.009) - 0.025)
            score = bz.pow(5) * torch.exp(-20.0 * (out_x + out_y + out_z))
            ok = (
                (bz >= math.cos(math.radians(25.0)))
                & (torch.abs(brel[:, 0]) <= 0.135)
                & (torch.abs(brel[:, 1]) <= 0.083)
                & (torch.abs(brel[:, 2] - 0.009) <= 0.028)
            )
            nb_min_score = torch.where(is_nb, torch.minimum(nb_min_score, score), nb_min_score)
            neighbors_ok = torch.where(is_nb, neighbors_ok & ok, neighbors_ok)

        stability = nb_min_score * tote_undisturbed

        # 1. Broad-basin XY approach + over-then-down vertical insertion funnel!
        # Broad exp(-2.8 * d_xy) gives strong non-flat gradient all the way from 30 cm -> 0 cm,
        # and soft upright factor during transit avoids punishing small dynamic tilt while swinging!
        aligned = torch.sigmoid((0.036 - d_xy) * 85.0)
        hover_z = tote_z + 0.145
        seat_z = slot_pos_w[:, 2]
        des_z = hover_z * (1.0 - aligned) + seat_z * aligned
        err_z_funnel = torch.abs(held_pos_w[:, 2] - des_z)
        upright_soft = 0.35 + 0.65 * held_upright.pow(2)
        r_funnel = (
            6.0 * torch.exp(-2.8 * d_xy)
            + 5.0 * torch.exp(-10.0 * d_xy)
            + 5.0 * torch.exp(-32.0 * d_xy)
            + 3.5 * torch.exp(-16.0 * err_z_funnel)
        ) * upright_soft * stability

        # Strong airborne grip-hold & anti-drop guard: NEVER drop or open jaw until physically seated!
        bottle_grip_pt = held_pos_w.clone()
        bottle_grip_pt[:, 2] = bottle_grip_pt[:, 2] + _BOTTLE_GRIP_Z_OFFSET_M
        d_bottle_grip = torch.norm(bottle_grip_pt - active_grip_w, dim=-1)
        still_held = (d_bottle_grip <= 0.065) & (f_held_grip >= 0.2)
        drop_pen = 6.0 * torch.clamp((d_bottle_grip - 0.065) / 0.075, 0.0, 1.0)
        seated_now = (f_held_floor > 0.1) & (d_z_floor <= 0.024) & (d_xy <= 0.036)
        r_hold = (~seated_now).float() * (
            2.5 * (1.0 - o_active) * still_held.float() * held_upright.pow(2) * stability
            - 6.0 * torch.relu(o_active - 0.12)
            - drop_pen
        )

        # 2. Exact physical seating on tote floor!
        seat_score = (
            torch.clamp(f_held_floor / 2.0, 0.0, 1.0)
            * torch.exp(-28.0 * d_xy)
            * torch.exp(-38.0 * d_z_floor)
            * held_upright.pow(6)
        )
        r_seat = 10.0 * seat_score * stability

        # 3. Release & vertical withdrawal strictly gated on physical seating!
        zero_contact = f_robot_obj <= 0.05
        hand_clear = torch.clamp(active_grip_w[:, 2] - (tote_z + 0.17), 0.0, 0.18)
        r_release = (
            seat_score
            * (
                3.5 * o_active
                + 7.0 * zero_contact.float()
                + 14.0 * (hand_clear / 0.10)
            )
            * stability
        )

        # EXACT physical pass matching benchmarks.py:grade_place!
        held_rel_tote = quat_inv_rotate_vec(tote_quat_w, held_pos_w - tote_pos_w)
        inside_tote = (torch.abs(held_rel_tote[:, 0]) <= 0.135) & (torch.abs(held_rel_tote[:, 1]) <= 0.083)
        supported = (f_held_floor > 0.1) & (d_z_floor <= 0.025)
        target_upright = held_upright >= math.cos(math.radians(22.0))
        passed = (
            inside_tote
            & supported
            & target_upright
            & (d_xy <= 0.038)
            & neighbors_ok
            & zero_contact
            & (o_active >= 0.70)
            & (hand_clear >= 0.04)
        )
        r_success = 16.0 * passed.float()

        # Gentle smoothness & inactive-arm posture regularizer.
        q_upper = self.qpos[:, self.dds_qpos_idx]
        dq_upper = (q_upper - self.prev_q_upper_dds) / 0.1
        smooth_pen = 0.003 * torch.clamp(dq_upper.pow(2).sum(dim=-1), 0.0, 40.0)

        reward = r_funnel + r_hold + r_seat + r_release + r_success - smooth_pen
        info = {
            "passed": passed.float(),
            "supported": supported.float(),
            "zero_contact": zero_contact.float(),
            "slot_err_m": d_xy,
            "hand_clear_m": hand_clear,
            "tote_upright": held_upright,  # logs target bottle uprightness
            "bottles_ok": (target_upright & neighbors_ok).float(),
        }
        return reward, info
