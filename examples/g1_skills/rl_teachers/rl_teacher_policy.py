"""Zero-shot Sim2 SONIC wrapper for Stage C NablaEngine RL teacher checkpoints.

Loads a lightweight MLP actor trained in ``NablaStandingToteEnv``, computes the exact
99D pelvis-frame privileged observation from ``G1SkillHarness``'s ``PrivilegedSnapshot``
and ``SkillProprioception``, updates the rate-limited upper-body joint targets, and
maps them via exact ``KeypointKinematics`` Forward Kinematics into a standard 10 Hz
``SkillAction`` for ``SkillChunkExecutor`` over frozen SONIC v1.1 + Dex1.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation
import torch
import torch.nn as nn

from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.skill_control import (
    SkillAction,
    SkillGoal,
    SkillPolicy,
    SkillProprioception,
    SkillSensorPacket,
)
from examples.g1_skills.harness import PrivilegedSnapshot

WEST_GRIP_LOCAL = np.array([-0.142, 0.0, 0.104], dtype=np.float64)
EAST_GRIP_LOCAL = np.array([0.142, 0.0, 0.104], dtype=np.float64)
TOTE_SLOTS_LOCAL = np.array(
    [
        [-0.084, 0.0387],
        [0.0, 0.0387],
        [0.084, 0.0387],
        [-0.084, -0.0387],
        [0.0, -0.0387],
        [0.084, -0.0387],
    ],
    dtype=np.float64,
)
READY_UPPER_DDS = np.array(
    [
        0.0, 0.0, 0.05,
        -0.55, 0.25, 0.12, 0.65, 0.0, 0.0, 0.0,
        -0.55, -0.25, -0.12, 0.65, 0.0, 0.0, 0.0,
    ],
    dtype=np.float64,
)
LEFT_HOLD_UPPER_DDS = np.array(
    [
        0.0, 0.0, -0.12,
        -0.63, 0.81, -0.34, 1.13, -0.79, -0.08, -0.69,
        0.20, -0.20, 0.00, 0.60, 0.00, 0.00, 0.00,
    ],
    dtype=np.float64,
)
RIGHT_HOLD_UPPER_DDS = np.array(
    [
        0.0, 0.0, -0.12,
        0.20, 0.20, 0.00, 0.60, 0.00, 0.00, 0.00,
        -0.63, -0.81, 0.34, 1.13, 0.79, -0.08, 0.69,
    ],
    dtype=np.float64,
)
ACTION_HALF_RANGE_DDS = np.array(
    [
        0.0, 0.0, 0.40,
        1.35, 0.75, 1.10, 1.20, 1.85, 1.55, 1.55,
        1.35, 0.75, 1.10, 1.20, 1.85, 1.55, 1.55,
    ],
    dtype=np.float64,
)


class _InferenceObsNorm(nn.Module):
    def __init__(self, dim: int, eps: float = 1e-5, clip: float = 10.0) -> None:
        super().__init__()
        self.register_buffer("mean", torch.zeros(dim, dtype=torch.float32))
        self.register_buffer("var", torch.ones(dim, dtype=torch.float32))
        self.register_buffer("count", torch.tensor(1.0, dtype=torch.float32))
        self.eps = eps
        self.clip = clip

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return torch.clamp((x - self.mean) / torch.sqrt(self.var + self.eps), -self.clip, self.clip)


class _InferenceActor(nn.Module):
    def __init__(self, obs_dim: int, act_dim: int, hidden: tuple[int, ...] = (256, 256, 128)) -> None:
        super().__init__()
        layers: list[nn.Module] = []
        in_d = obs_dim
        for h in hidden:
            layers.append(nn.Linear(in_d, h))
            layers.append(nn.LayerNorm(h))
            layers.append(nn.ELU())
            in_d = h
        self.trunk = nn.Sequential(*layers)
        self.head = nn.Linear(in_d, act_dim)

    def forward(self, obs_norm: torch.Tensor) -> torch.Tensor:
        return torch.tanh(self.head(self.trunk(obs_norm)))


class NablaRLTeacherPolicy(SkillPolicy):
    """Deploy a Stage C NablaEngine RL teacher inside ``G1SkillHarness`` (frozen SONIC + Dex1)."""

    def __init__(self, checkpoint_path: Path, *, device: str = "cpu") -> None:
        payload = torch.load(checkpoint_path, map_location=device, weights_only=False)
        self.device = torch.device(device)
        self.env_cfg: dict[str, Any] = dict(payload["env_config"])
        self.task: str = str(self.env_cfg.get("task", "grasp_tote"))
        self.max_steps: int = int(self.env_cfg.get("max_steps", 45))
        self.max_joint_step = float(self.env_cfg.get("max_joint_step_rad", 0.22))
        self.max_pitch_step = float(self.env_cfg.get("max_pitch_step_rad", 0.09))
        self.max_opening_step = float(self.env_cfg.get("max_opening_step", 0.40))
        self.ready_upper_dds = np.asarray(
            self.env_cfg.get("ready_upper_dds", READY_UPPER_DDS), dtype=np.float64
        )
        self.left_hold_upper_dds = np.asarray(
            self.env_cfg.get("left_hold_upper_dds", LEFT_HOLD_UPPER_DDS), dtype=np.float64
        )
        self.right_hold_upper_dds = np.asarray(
            self.env_cfg.get("right_hold_upper_dds", RIGHT_HOLD_UPPER_DDS), dtype=np.float64
        )
        self.action_half_range_dds = np.asarray(
            self.env_cfg.get("action_half_range_dds", ACTION_HALF_RANGE_DDS), dtype=np.float64
        )
        self.waist_pitch_min = float(self.env_cfg.get("waist_pitch_min", -0.35))
        self.waist_pitch_max = float(self.env_cfg.get("waist_pitch_max", 0.38))

        obs_dim = int(payload["obs_dim"])
        act_dim = int(payload["act_dim"])
        self.obs_norm = _InferenceObsNorm(obs_dim).to(self.device)
        self.obs_norm.load_state_dict(payload["obs_norm_state_dict"])
        self.obs_norm.eval()
        self.actor = _InferenceActor(obs_dim, act_dim).to(self.device)
        self.actor.load_state_dict(payload["actor_state_dict"])
        self.actor.eval()

        self._kin = KeypointKinematics()
        self._cmd_upper = np.zeros(17, dtype=np.float64)
        self._cmd_openings = np.array([1.0, 1.0], dtype=np.float64)
        self._prev_q_upper = np.zeros(17, dtype=np.float64)
        self._prev_tote_pelvis = np.zeros(3, dtype=np.float64)
        self._prev_held_pelvis = np.zeros(3, dtype=np.float64)
        self._step_idx = 0
        self._goal: SkillGoal | None = None
        self._goal_xy_world: np.ndarray | None = None
        self._dest_height_m: float = 0.777
        self._has_prev_tote = False
        self._has_prev_held = False

    @property
    def phase(self) -> str:
        return f"nabla_rl_{self.task}"

    def will_infer(self) -> bool:
        return False  # Privileged teacher never needs camera renders!

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self._cmd_upper = np.asarray(proprio.encoder_q[12:29], dtype=np.float64).copy()
        self._cmd_upper[0] = 0.0
        self._cmd_upper[1] = 0.0
        self._cmd_openings = np.array(
            [float(np.clip(proprio.openings[0], 0.0, 1.0)), float(np.clip(proprio.openings[1], 0.0, 1.0))],
            dtype=np.float64,
        )
        self._prev_q_upper = np.asarray(proprio.encoder_q[12:29], dtype=np.float64).copy()
        self._prev_tote_pelvis = np.zeros(3, dtype=np.float64)
        self._prev_held_pelvis = np.zeros(3, dtype=np.float64)
        self._has_prev_tote = False
        self._has_prev_held = False
        self._step_idx = 0
        self._goal = goal
        gxy = goal.metadata.get("goal_xy_m")
        self._goal_xy_world = None if gxy is None else np.asarray(gxy, dtype=np.float64)
        self._dest_height_m = float(goal.metadata.get("dest_height_m", 0.777))

    @torch.no_grad()
    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        assert isinstance(privileged, PrivilegedSnapshot), "NablaRLTeacherPolicy requires PrivilegedSnapshot"

        q_upper = np.asarray(proprio.encoder_q[12:29], dtype=np.float64)
        dq_upper = (q_upper - self._prev_q_upper) / 0.1
        prev_cmd_17 = np.concatenate([self._cmd_upper[2:3], self._cmd_upper[3:17], self._cmd_openings])
        openings = np.array([proprio.openings[0], proprio.openings[1]], dtype=np.float64)

        lg_pel = np.asarray(proprio.grips[0], dtype=np.float64)
        rg_pel = np.asarray(proprio.grips[1], dtype=np.float64)
        rot_l = Rotation.from_quat(proprio.wrist_quat[0], scalar_first=True).as_matrix()
        rot_r = Rotation.from_quat(proprio.wrist_quat[1], scalar_first=True).as_matrix()
        lx_pel, lz_pel = rot_l[:, 0], rot_l[:, 2]
        rx_pel, rz_pel = rot_r[:, 0], rot_r[:, 2]

        tote_pel = np.asarray(privileged.tote.pos_pelvis, dtype=np.float64)
        rot_tote_pel = Rotation.from_quat(privileged.tote.quat_wxyz_pelvis, scalar_first=True).as_matrix()
        tx_pel, tz_pel = rot_tote_pel[:, 0], rot_tote_pel[:, 2]
        progress = np.array([min(1.0, float(self._step_idx) / float(max(1, self.max_steps)))], dtype=np.float64)

        if self.task == "place":
            assert self._goal is not None
            hand = int(self._goal.hand) if self._goal.hand is not None else 0
            hand_oh = np.array([1.0, 0.0] if hand == 0 else [0.0, 1.0], dtype=np.float64)
            tid = str(self._goal.target_id or "")
            tlow = tid.lower()
            fam_oh = np.zeros(3, dtype=np.float64)
            if "amber" in tlow:
                fam_oh[0] = 1.0
            elif "chestnut" in tlow:
                fam_oh[1] = 1.0
            elif "wine" in tlow:
                fam_oh[2] = 1.0

            held_snap = privileged.bottles[tid]
            held_pos_pel = np.asarray(held_snap.pos_pelvis, dtype=np.float64)
            held_rot_pel = Rotation.from_quat(held_snap.quat_wxyz_pelvis, scalar_first=True).as_matrix()
            held_z_pel = held_rot_pel[:, 2]
            if not self._has_prev_held:
                held_vel_pel = np.zeros(3, dtype=np.float64)
                self._has_prev_held = True
            else:
                held_vel_pel = (held_pos_pel - self._prev_held_pelvis) / 0.1
            self._prev_held_pelvis = held_pos_pel.copy()

            meta = self._goal.metadata or {}
            slot_xy = meta.get("slot_local_xy")
            if slot_xy is None:
                sidx = int(meta.get("slot_idx", 0))
                slot_xy = TOTE_SLOTS_LOCAL[max(0, min(5, sidx))]
            slot_local_3 = np.array([float(slot_xy[0]), float(slot_xy[1]), 0.009], dtype=np.float64)
            slot_pos_pel = tote_pel + rot_tote_pel @ slot_local_3
            active_grip_pel = rg_pel if hand == 1 else lg_pel
            rel_bottle_to_slot = slot_pos_pel - held_pos_pel
            rel_grip_to_slot = slot_pos_pel - active_grip_pel

            # Compute 6D slot occupancy mask strictly from other bottles resting in the tote.
            slot_occ = np.zeros(6, dtype=np.float64)
            tote_rot_w = Rotation.from_quat(privileged.tote.quat_wxyz_world, scalar_first=True)
            for bname, bsnap in privileged.bottles.items():
                if bname == tid:
                    continue
                brel = tote_rot_w.inv().apply(bsnap.pos_world - privileged.tote.pos_world)
                if abs(float(brel[0])) <= 0.14 and abs(float(brel[1])) <= 0.09 and abs(float(brel[2]) - 0.009) <= 0.05:
                    dists = np.linalg.norm(TOTE_SLOTS_LOCAL - brel[:2][None, :], axis=-1)
                    nearest = int(np.argmin(dists))
                    if dists[nearest] <= 0.055:
                        slot_occ[nearest] = 1.0

            obs_np = np.concatenate(
                [
                    q_upper,
                    dq_upper,
                    prev_cmd_17,
                    openings,
                    lg_pel,
                    rg_pel,
                    lx_pel,
                    lz_pel,
                    rx_pel,
                    rz_pel,
                    hand_oh,
                    fam_oh,
                    held_pos_pel,
                    held_z_pel,
                    held_vel_pel,
                    slot_pos_pel,
                    rel_bottle_to_slot,
                    rel_grip_to_slot,
                    tote_pel,
                    tx_pel,
                    tz_pel,
                    slot_occ,
                    progress,
                ]
            ).astype(np.float32)
        else:
            west_pel = tote_pel + rot_tote_pel @ WEST_GRIP_LOCAL
            east_pel = tote_pel + rot_tote_pel @ EAST_GRIP_LOCAL
            rel_l = west_pel - lg_pel
            rel_r = east_pel - rg_pel

            if self.task == "grasp_tote":
                goal_pel = np.array([0.34, 0.0, 0.235], dtype=np.float64)
            else:
                gxy = self._goal_xy_world if self._goal_xy_world is not None else np.array([1.253, 0.520])
                goal_world = np.array([gxy[0], gxy[1], self._dest_height_m], dtype=np.float64)
                rot_pel = Rotation.from_quat(privileged.pelvis_quat_wxyz, scalar_first=True)
                goal_pel = rot_pel.inv().apply(goal_world - privileged.pelvis_pos_world)

            if not self._has_prev_tote:
                tote_vel_pel = np.zeros(3, dtype=np.float64)
                self._has_prev_tote = True
            else:
                tote_vel_pel = (tote_pel - self._prev_tote_pelvis) / 0.1

            obs_np = np.concatenate(
                [
                    q_upper,
                    dq_upper,
                    prev_cmd_17,
                    openings,
                    lg_pel,
                    rg_pel,
                    lx_pel,
                    lz_pel,
                    rx_pel,
                    rz_pel,
                    tote_pel,
                    tx_pel,
                    tz_pel,
                    west_pel,
                    east_pel,
                    rel_l,
                    rel_r,
                    goal_pel,
                    tote_vel_pel,
                    progress,
                ]
            ).astype(np.float32)

        obs_t = torch.from_numpy(obs_np).to(self.device).unsqueeze(0)
        act = self.actor(self.obs_norm(obs_t)).squeeze(0).cpu().numpy()

        # Apply identical rate-limited target update (absolute_ready, absolute_hold, or delta).
        act_mode = str(self.env_cfg.get("action_mode", "absolute_ready"))
        if act_mode in ("absolute_ready", "absolute_hold"):
            act_full = np.concatenate([[0.0, 0.0], act[0:1], act[1:15]]).astype(np.float64)
            if act_mode == "absolute_hold":
                hand = int(self._goal.hand) if (self._goal is not None and self._goal.hand is not None) else 0
                center = self.right_hold_upper_dds if hand == 1 else self.left_hold_upper_dds
            else:
                center = self.ready_upper_dds
            desired = center + self.action_half_range_dds * act_full
            desired[2] = float(np.clip(desired[2], self.waist_pitch_min, self.waist_pitch_max))
            max_step = np.full(17, self.max_joint_step, dtype=np.float64)
            max_step[0:2] = 0.0
            max_step[2] = self.max_pitch_step
            self._cmd_upper = self._cmd_upper + np.clip(desired - self._cmd_upper, -max_step, max_step)
            # Soft anti-windup guard so _cmd_upper never diverges far ahead of measured SONIC joints.
            self._cmd_upper[2] = float(np.clip(self._cmd_upper[2], q_upper[2] - 0.22, q_upper[2] + 0.22))
            self._cmd_upper[3:17] = np.clip(self._cmd_upper[3:17], q_upper[3:17] - 0.35, q_upper[3:17] + 0.35)
            self._cmd_upper[0:2] = 0.0
        else:
            self._cmd_upper[0] = 0.0
            self._cmd_upper[1] = 0.0
            self._cmd_upper[2] = float(
                np.clip(self._cmd_upper[2] + act[0] * self.max_pitch_step, self.waist_pitch_min, self.waist_pitch_max)
            )
            self._cmd_upper[3:17] = self._cmd_upper[3:17] + act[1:15] * self.max_joint_step
        if act_mode == "absolute_hold":
            raw_open = np.clip(act[15:17], 0.0, 1.0)
        else:
            raw_open = 0.5 * (act[15:17] + 1.0)
        dopen = np.clip(raw_open - self._cmd_openings, -self.max_opening_step, self.max_opening_step)
        self._cmd_openings = np.clip(self._cmd_openings + dopen, 0.0, 1.0)

        # Map 17D upper-body joint target -> exact pelvis-frame wrist poses via KeypointKinematics FK!
        q29 = np.asarray(proprio.encoder_q, dtype=np.float64).copy()
        q29[12:29] = self._cmd_upper
        local_fk = self._kin.local(q29)
        wrists = np.asarray(local_fk.positions[4:6], dtype=np.float64).copy()
        wrist_quat = np.asarray(local_fk.orientations[4:6], dtype=np.float64).copy()

        self._prev_q_upper = q_upper.copy()
        self._prev_tote_pelvis = tote_pel.copy()
        self._step_idx += 1

        done = self._step_idx >= self.max_steps
        return SkillAction(
            wrists=wrists,
            wrist_quat=wrist_quat,
            openings=(float(self._cmd_openings[0]), float(self._cmd_openings[1])),
            pitch=float(self._cmd_upper[2]),
            yaw=0.0,
            drive=np.zeros(3, dtype=np.float64),
            done=done,
        )
