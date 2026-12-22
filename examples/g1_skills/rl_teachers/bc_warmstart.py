"""Fast CPU privileged-teacher collector + supervised BC warmstart for Stage C PPO.

Collects ~200 clean single-pass passing ``(obs_99d, act_17d)`` trajectories from
``PrivilegedGraspToteTeacher`` (or ``PrivilegedSetDownToteTeacher``) inside
``G1SkillHarness`` with ``render_cameras=False`` across parallel CPU workers (~1 min),
then fits ``RunningObsNorm`` + ``ActorMLP`` via supervised BC (~15 s on GPU) to produce
a checkpoint directly loadable by ``train_ppo.py --resume-from``.

This initializes Stage C PPO already clamping, lifting, and tucking on iteration 0 so
GPU RL optimizes ``50% -> 95%+`` instead of fighting cold-start local minima.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import math
import multiprocessing
from pathlib import Path
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation
import torch
import torch.nn as nn

from dimos.robot.unitree.g1.motion_reference import MotionWristRetargeter
from examples.g1_skills.benchmarks import (
    generate_grasp_tote_split,
    generate_set_down_tote_split,
    grade_grasp_tote,
    grade_set_down_tote,
)
from examples.g1_skills.carry_teacher import CarryTeacherConfig
from examples.g1_skills.harness import G1SkillHarness, load_reference_config
from examples.g1_skills.rl_teachers.rl_teacher_policy import (
    ACTION_HALF_RANGE_DDS,
    EAST_GRIP_LOCAL,
    READY_UPPER_DDS,
    WEST_GRIP_LOCAL,
)
from examples.g1_skills.tote_skills import (
    PrivilegedGraspToteTeacher,
    PrivilegedSetDownToteTeacher,
)


class _BCObsNorm(nn.Module):
    """Pure-PyTorch normalizer matching ``train_shac.RunningObsNorm`` state_dict bit-for-bit."""

    def __init__(self, dim: int, eps: float = 1e-5, clip: float = 10.0) -> None:
        super().__init__()
        self.register_buffer("mean", torch.zeros(dim, dtype=torch.float32))
        self.register_buffer("var", torch.ones(dim, dtype=torch.float32))
        self.register_buffer("count", torch.tensor(1e-4, dtype=torch.float32))
        self.eps = eps
        self.clip = clip

    @torch.no_grad()
    def fit(self, x: torch.Tensor) -> None:
        flat = x.detach().reshape(-1, x.shape[-1])
        self.mean.copy_(flat.mean(dim=0))
        self.var.copy_(torch.clamp(flat.var(dim=0, unbiased=False), min=1e-4))
        self.count.fill_(float(flat.shape[0]))

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return torch.clamp((x - self.mean) / torch.sqrt(self.var + self.eps), -self.clip, self.clip)


class _BCActorMLP(nn.Module):
    """Pure-PyTorch MLP matching ``train_shac.ActorMLP`` state_dict bit-for-bit."""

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


def _extract_episode_obs_act(
    task: str,
    decisions: tuple[Any, ...],
    *,
    ik: MotionWristRetargeter,
    default_q_29: np.ndarray,
    goal_xy_world: np.ndarray | None,
    dest_height_m: float,
    max_steps: int,
    lookahead: int = 0,
) -> tuple[np.ndarray, np.ndarray]:
    """Convert a passing G1SkillHarness DecisionRecord trace into exact (obs_99d, act_17d).

    Uses ``MotionWristRetargeter`` (the exact Pinocchio IK solver inside ``SonicDex1Task``)
    to invert ``d.action.wrists, d.action.wrist_quat, d.action.pitch`` into the exact
    commanded upper-body joint targets ``q_cmd_17`` — preserving SONIC's gravity/posture
    preload and Pinocchio IK's exact nullspace manifold with 0.0 mm FK round-trip error.
    """
    _ = lookahead
    obs_list: list[np.ndarray] = []
    act_list: list[np.ndarray] = []

    q0_29 = np.asarray(decisions[0].proprio.encoder_q, dtype=np.float64).copy()
    ik.reset(np.clip(q0_29, ik.lower, ik.upper))

    q_uppers = [np.asarray(d.proprio.encoder_q[12:29], dtype=np.float64) for d in decisions]
    prev_q_upper = q_uppers[0].copy()
    cmd_upper = q_uppers[0].copy()
    cmd_upper[0:2] = 0.0
    cmd_openings = np.array(
        [
            float(np.clip(decisions[0].proprio.openings[0], 0.0, 1.0)),
            float(np.clip(decisions[0].proprio.openings[1], 0.0, 1.0)),
        ],
        dtype=np.float64,
    )
    prev_tote_pel = np.zeros(3, dtype=np.float64)
    has_prev_tote = False

    half_range = np.asarray(ACTION_HALF_RANGE_DDS, dtype=np.float64)
    ready = np.asarray(READY_UPPER_DDS, dtype=np.float64)
    max_step = np.full(17, 0.22, dtype=np.float64)
    max_step[0:2] = 0.0
    max_step[2] = 0.14

    for t, d in enumerate(decisions):
        proprio = d.proprio
        priv = d.privileged
        assert priv is not None, "PrivilegedSnapshot is required for BC warmstart extraction"

        q_upper = q_uppers[t]
        dq_upper = (q_upper - prev_q_upper) / 0.1
        prev_cmd_17 = np.concatenate([cmd_upper[2:3], cmd_upper[3:17], cmd_openings])
        openings = np.array([proprio.openings[0], proprio.openings[1]], dtype=np.float64)

        lg_pel = np.asarray(proprio.grips[0], dtype=np.float64)
        rg_pel = np.asarray(proprio.grips[1], dtype=np.float64)
        rot_l = Rotation.from_quat(proprio.wrist_quat[0], scalar_first=True).as_matrix()
        rot_r = Rotation.from_quat(proprio.wrist_quat[1], scalar_first=True).as_matrix()
        lx_pel, lz_pel = rot_l[:, 0], rot_l[:, 2]
        rx_pel, rz_pel = rot_r[:, 0], rot_r[:, 2]

        tote_pel = np.asarray(priv.tote.pos_pelvis, dtype=np.float64)
        rot_tote_pel = Rotation.from_quat(priv.tote.quat_wxyz_pelvis, scalar_first=True).as_matrix()
        tx_pel, tz_pel = rot_tote_pel[:, 0], rot_tote_pel[:, 2]
        west_pel = tote_pel + rot_tote_pel @ WEST_GRIP_LOCAL
        east_pel = tote_pel + rot_tote_pel @ EAST_GRIP_LOCAL
        rel_l = west_pel - lg_pel
        rel_r = east_pel - rg_pel

        if task == "grasp_tote":
            goal_pel = np.array([0.34, 0.0, 0.235], dtype=np.float64)
        else:
            gxy = goal_xy_world if goal_xy_world is not None else np.array([1.253, 0.520])
            goal_world = np.array([gxy[0], gxy[1], dest_height_m], dtype=np.float64)
            rot_pel = Rotation.from_quat(priv.pelvis_quat_wxyz, scalar_first=True)
            goal_pel = rot_pel.inv().apply(goal_world - priv.pelvis_pos_world)

        if not has_prev_tote:
            tote_vel_pel = np.zeros(3, dtype=np.float64)
            has_prev_tote = True
        else:
            tote_vel_pel = (tote_pel - prev_tote_pel) / 0.1

        progress = np.array([min(1.0, float(t) / float(max(1, max_steps)))], dtype=np.float64)

        obs_99 = np.concatenate(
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

        # Invert exact teacher Cartesian SkillAction via 5x 50 Hz MotionWristRetargeter steps
        # (matching SonicDex1Task's exact 50 Hz IK velocity budget of 5 * 0.04 = 0.20 rad/tick!).
        posture = default_q_29.copy()
        posture[14] = float(np.clip(d.action.pitch, ik.lower[14], ik.upper[14]))
        wrists_arr = np.asarray(d.action.wrists, dtype=np.float64)
        wquat_arr = np.asarray(d.action.wrist_quat, dtype=np.float64)
        cont = float(d.action.continuity_m_per_rad)
        for _ in range(5):
            solved = ik.solve(
                posture,
                wrists_arr,
                wquat_arr,
                dt=0.02,
                max_velocity=2.0,
                continuity_m_per_rad=cont,
            )
        # Keep solved[14] (waist_pitch up to +0.52 rad!) — MotionWristRetargeter bends the waist
        # up to +0.52 rad to reach Desk 10 rims; overwriting with d.action.pitch=0.20 shifts FK by ~12 cm!
        q_tgt = np.asarray(solved[12:29], dtype=np.float64)
        q_tgt[2] = float(np.clip(q_tgt[2], -0.45, 0.52))
        act_pitch = np.clip((q_tgt[2] - ready[2]) / 0.52, -0.96, 0.96)
        act_arms = np.clip((q_tgt[3:17] - ready[3:17]) / half_range[3:17], -0.96, 0.96)
        o_cmd = np.clip(np.asarray(d.action.openings, dtype=np.float64), 0.0, 1.0)
        act_open = np.clip(2.0 * o_cmd - 1.0, -0.96, 0.96)
        act_17 = np.concatenate([[act_pitch], act_arms, act_open]).astype(np.float32)

        obs_list.append(obs_99)
        act_list.append(act_17)

        # Advance virtual command tracker exactly as NablaStandingToteEnv.step() / NablaRLTeacherPolicy do.
        act_full = np.concatenate([[0.0, 0.0], act_17[0:1], act_17[1:15]]).astype(np.float64)
        hr = half_range.copy()
        hr[2] = 0.52
        desired = ready + hr * act_full
        desired[2] = float(np.clip(desired[2], -0.45, 0.52))
        cmd_upper = cmd_upper + np.clip(desired - cmd_upper, -max_step, max_step)
        cmd_upper[0:2] = 0.0
        raw_open = 0.5 * (act_17[15:17].astype(np.float64) + 1.0)
        cmd_openings = np.clip(
            cmd_openings + np.clip(raw_open - cmd_openings, -0.40, 0.40), 0.0, 1.0
        )
        prev_q_upper = q_upper.copy()
        prev_tote_pel = tote_pel.copy()

    return np.stack(obs_list, axis=0), np.stack(act_list, axis=0)


def _collect_worker(
    task: str,
    reset_json: str,
    start_idx: int,
    count: int,
    indices: list[int],
    max_steps: int,
    lookahead: int,
    wide: bool,
) -> dict[str, Any]:
    base_cfg = load_reference_config(Path(reset_json))
    if task == "grasp_tote":
        cases = generate_grasp_tote_split(
            base_cfg,
            "train",
            count=count,
            start_idx=start_idx,
            randomize_physics=True,
            randomize_delays=True,
            randomize_camera_noise=False,
            wide=wide,
        )
    else:
        cases = generate_set_down_tote_split(
            base_cfg,
            "train",
            count=count,
            start_idx=start_idx,
            randomize_physics=True,
            randomize_delays=True,
            randomize_camera_noise=False,
            wide=wide,
        )

    obs_chunks: list[np.ndarray] = []
    act_chunks: list[np.ndarray] = []
    ep_lens: list[int] = []
    attempted = 0
    passed_n = 0

    ik = MotionWristRetargeter()
    # Exact SONIC default_q matching SonicDex1Task (waist zeros, default arm posture).
    default_q_29 = np.zeros(29, dtype=np.float64)
    default_q_29[12:29] = np.array(
        [0.0, 0.0, 0.0, 0.2, 0.2, 0.0, 0.6, 0.0, 0.0, 0.0, 0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0],
        dtype=np.float64,
    )

    with G1SkillHarness(base_cfg, render_cameras=False) as harness:
        for i in indices:
            case = cases[i]
            attempted += 1
            if task == "grasp_tote":
                policy = PrivilegedGraspToteTeacher(CarryTeacherConfig(max_rim_retries=0))
                res = harness.run_episode(
                    case.config,
                    case.goal,
                    policy,
                    max_seconds=12.0,
                    post_done_hold_ticks=10,
                    load_loose_into_tote_slot=case.sixth_slot_local_xy,
                    record_decisions=True,
                    record_privileged=True,
                    deferred_render=False,
                )
                grade = grade_grasp_tote(res, case_id=case.case_id)
                ok = grade.passed and int(getattr(policy, "_rim_retries", 0)) == 0
                gxy = None
                dest_h = 0.777
            else:
                policy = PrivilegedSetDownToteTeacher(CarryTeacherConfig())
                res = harness.run_episode(
                    case.config,
                    case.goal,
                    policy,
                    max_seconds=8.0,
                    post_done_hold_ticks=10,
                    stage_set_down=case.staging,
                    record_decisions=True,
                    record_privileged=True,
                    deferred_render=False,
                )
                grade = grade_set_down_tote(res, case_id=case.case_id, goal_xy_m=case.goal_xy_m)
                ok = grade.passed
                gxy = np.asarray(case.goal_xy_m, dtype=np.float64)
                dest_h = float(case.goal.metadata.get("dest_height_m", 0.777))

            if ok and len(res.decisions) >= 15:
                # Keep the full trajectory up to max_steps (use max_steps>=115 for grasp_tote).
                decs = res.decisions[:max_steps]
                obs_ep, act_ep = _extract_episode_obs_act(
                    task,
                    decs,
                    ik=ik,
                    default_q_29=default_q_29,
                    goal_xy_world=gxy,
                    dest_height_m=dest_h,
                    max_steps=max_steps,
                    lookahead=lookahead,
                )
                obs_chunks.append(obs_ep)
                act_chunks.append(act_ep)
                ep_lens.append(int(obs_ep.shape[0]))
                passed_n += 1

    return {
        "attempted": attempted,
        "passed": passed_n,
        "ep_lens": ep_lens,
        "obs": np.concatenate(obs_chunks, axis=0) if obs_chunks else np.zeros((0, 99), dtype=np.float32),
        "act": np.concatenate(act_chunks, axis=0) if act_chunks else np.zeros((0, 17), dtype=np.float32),
    }


def collect_dataset(
    *,
    task: str,
    reset_json: Path,
    out_npz: Path,
    count: int,
    start_idx: int,
    workers: int,
    max_steps: int,
    lookahead: int,
    wide: bool,
) -> Path:
    t0 = time.perf_counter()
    buckets = [list(range(w, count, workers)) for w in range(workers)]
    buckets = [b for b in buckets if b]
    ctx = multiprocessing.get_context("spawn")
    all_obs: list[np.ndarray] = []
    all_act: list[np.ndarray] = []
    all_lens: list[int] = []
    attempted = 0
    passed = 0

    with ProcessPoolExecutor(max_workers=len(buckets), mp_context=ctx) as ex:
        futs = [
            ex.submit(
                _collect_worker,
                task,
                str(reset_json),
                start_idx,
                count,
                b,
                max_steps,
                lookahead,
                wide,
            )
            for b in buckets
        ]
        for f in futs:
            r = f.result()
            attempted += r["attempted"]
            passed += r["passed"]
            all_lens.extend(r["ep_lens"])
            if r["obs"].shape[0] > 0:
                all_obs.append(r["obs"])
                all_act.append(r["act"])

    obs = np.concatenate(all_obs, axis=0)
    act = np.concatenate(all_act, axis=0)
    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out_npz, obs=obs, act=act, ep_lens=np.asarray(all_lens, dtype=np.int32))
    dt = time.perf_counter() - t0
    print(
        f"Collected {passed}/{attempted} ({100.0 * passed / max(1, attempted):.1f}%) passing {task} episodes "
        f"({obs.shape[0]} ticks, med_len={int(np.median(all_lens)) if all_lens else 0}) in {dt:.1f}s -> {out_npz}",
        flush=True,
    )
    return out_npz


def train_bc(
    *,
    npz_path: Path,
    xml_path: Path,
    task: str,
    max_steps: int,
    output_dir: Path,
    epochs: int = 50,
    batch_size: int = 256,
    lr: float = 1e-3,
    device_str: str = "cuda:0",
    seed: int = 42,
) -> Path:
    torch.manual_seed(seed)
    device = torch.device(device_str)
    data = np.load(npz_path)
    obs_np = data["obs"].astype(np.float32)
    act_np = data["act"].astype(np.float32)
    n_samples = obs_np.shape[0]
    assert n_samples > 0, f"No samples in {npz_path}"

    obs_t = torch.from_numpy(obs_np).to(device)
    act_t = torch.from_numpy(act_np).to(device)

    obs_norm = _BCObsNorm(99).to(device)
    obs_norm.fit(obs_t)

    actor = _BCActorMLP(99, 17).to(device)
    opt = torch.optim.AdamW(actor.parameters(), lr=lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs, eta_min=lr * 0.05)

    # Extra weight on jaw openings (indices 15:17) so pinch/release timing is crisp!
    dim_w = torch.ones((1, 17), dtype=torch.float32, device=device)
    dim_w[:, 0] = 1.5
    dim_w[:, 15:17] = 3.0

    obs_n_all = obs_norm(obs_t).detach()
    t0 = time.perf_counter()
    for ep in range(1, epochs + 1):
        actor.train()
        perm = torch.randperm(n_samples, device=device)
        loss_sum = 0.0
        n_batches = 0
        for s in range(0, n_samples, batch_size):
            idx = perm[s : s + batch_size]
            # Gentle noise + partial prev_cmd_17 dropout prevents pure autoregressive copying
            # without shifting test-time distribution.
            x = obs_n_all[idx] + 0.04 * torch.randn_like(obs_n_all[idx])
            drop_mask = (torch.rand((x.shape[0], 1), device=device) < 0.25).float()
            x[:, 34:51] = x[:, 34:51] * (1.0 - drop_mask) + 0.15 * torch.randn_like(x[:, 34:51]) * drop_mask
            pred = actor(x)
            diff = pred - act_t[idx]
            loss = (diff.pow(2) * dim_w).mean()
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(actor.parameters(), 2.0)
            opt.step()
            loss_sum += float(loss.item())
            n_batches += 1
        sched.step()
        if ep in (1, 10, 25, epochs):
            with torch.no_grad():
                actor.eval()
                mae = float((actor(obs_n_all) - act_t).abs().mean().item())
            print(
                f"BC epoch {ep:3d}/{epochs} ({time.perf_counter() - t0:5.1f}s) "
                f"w_mse={loss_sum / max(1, n_batches):.5f} mae={mae:.4f}",
                flush=True,
            )

    output_dir.mkdir(parents=True, exist_ok=True)
    ckpt_path = output_dir / "best.pt"
    hr_cfg = ACTION_HALF_RANGE_DDS.copy()
    hr_cfg[2] = 0.52
    env_cfg = {
        "xml_path": str(xml_path),
        "task": task,
        "max_steps": int(max_steps),
        "wide": True,
        "max_joint_step_rad": 0.22,
        "max_pitch_step_rad": 0.14,
        "max_opening_step": 0.40,
        "action_mode": "absolute_ready",
        "ready_upper_dds": READY_UPPER_DDS.tolist(),
        "action_half_range_dds": hr_cfg.tolist(),
        "waist_pitch_min": -0.45,
        "waist_pitch_max": 0.52,
    }
    payload = {
        "actor_state_dict": actor.state_dict(),
        "obs_norm_state_dict": obs_norm.state_dict(),
        "obs_dim": 99,
        "act_dim": 17,
        "env_config": env_cfg,
        "iteration": 0,
        "metrics": {"bc_samples": int(n_samples), "bc_mae": mae},
    }
    torch.save(payload, ckpt_path)
    print(f"Saved BC warmstart checkpoint -> {ckpt_path}", flush=True)
    return ckpt_path


def main() -> None:
    p = argparse.ArgumentParser(description="Collect (obs_99d, act_17d) demos & train Stage C BC warmstart.")
    p.add_argument("--mode", choices=("collect", "train", "all"), default="all")
    p.add_argument("--task", choices=("grasp_tote", "set_down_tote"), default="grasp_tote")
    p.add_argument("--reset-json", type=Path, default=Path("/workspace/scene/reset.json"))
    p.add_argument("--xml", type=Path, default=Path("/workspace/stage_c/g1_standing_full_v2.xml"))
    p.add_argument("--npz", type=Path, required=True)
    p.add_argument("--output-dir", type=Path, required=True)
    p.add_argument("--count", type=int, default=360)
    p.add_argument("--start-idx", type=int, default=4000)
    p.add_argument("--workers", type=int, default=16)
    p.add_argument("--max-steps", type=int, default=115)
    p.add_argument("--lookahead", type=int, default=0)
    p.add_argument("--epochs", type=int, default=60)
    p.add_argument("--lr", type=float, default=1e-3)
    p.add_argument("--device", type=str, default="cuda:0")
    p.add_argument("--no-wide", action="store_true")
    args = p.parse_args()

    if args.mode in ("collect", "all"):
        collect_dataset(
            task=args.task,
            reset_json=args.reset_json,
            out_npz=args.npz,
            count=args.count,
            start_idx=args.start_idx,
            workers=args.workers,
            max_steps=args.max_steps,
            lookahead=args.lookahead,
            wide=not args.no_wide,
        )
    if args.mode in ("train", "all"):
        train_bc(
            npz_path=args.npz,
            xml_path=args.xml,
            task=args.task,
            max_steps=args.max_steps,
            output_dir=args.output_dir,
            epochs=args.epochs,
            lr=args.lr,
            device_str=args.device,
        )


if __name__ == "__main__":
    main()
