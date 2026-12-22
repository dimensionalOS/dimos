"""Massively parallel GPU PPO trainer on NablaEngine (2,048 worlds @ 650k phys-steps/s).

Runs pure forward physics rollouts (``torch.no_grad()``) in ``NablaStandingToteEnv``
so contact discontinuities never cause analytic-gradient explosions, while exploiting
NablaEngine's 13x-38x forward speedup over MuJoCo Warp (~7 s for 2,048 full 6-bottle
wide episodes = 4.6M physics steps per PPO iteration!).

Outputs the EXACT same checkpoint format (``actor_state_dict``, ``obs_norm_state_dict``,
``env_config``) consumed by ``NablaRLTeacherPolicy`` for zero-shot deployment in
``G1SkillHarness`` (frozen SONIC v1.1 + Dex1).
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import time

import torch
import torch.nn as nn

from examples.g1_skills.rl_teachers.standing_place_env import (
    LEFT_HOLD_UPPER_DDS,
    RIGHT_HOLD_UPPER_DDS,
    NablaStandingPlaceEnv,
    StandingPlaceEnvConfig,
)
from examples.g1_skills.rl_teachers.standing_tote_env import (
    ACTION_HALF_RANGE_DDS,
    READY_UPPER_DDS,
    NablaStandingToteEnv,
    StandingToteEnvConfig,
)
from examples.g1_skills.rl_teachers.train_shac import ActorMLP, RunningObsNorm


class GaussianActorCritic(nn.Module):
    """Gaussian PPO policy wrapping the exact ``ActorMLP`` used at deployment."""

    def __init__(self, obs_dim: int, act_dim: int, init_log_std: float = -0.7) -> None:
        super().__init__()
        self.actor = ActorMLP(obs_dim, act_dim)
        self.log_std = nn.Parameter(torch.full((act_dim,), float(init_log_std), dtype=torch.float32))
        self.critic = nn.Sequential(
            nn.Linear(obs_dim, 256),
            nn.LayerNorm(256),
            nn.ELU(),
            nn.Linear(256, 256),
            nn.LayerNorm(256),
            nn.ELU(),
            nn.Linear(256, 128),
            nn.LayerNorm(128),
            nn.ELU(),
            nn.Linear(128, 1),
        )

    def dist(self, obs_norm: torch.Tensor) -> torch.distributions.Normal:
        mean = self.actor(obs_norm)
        std = torch.exp(torch.clamp(self.log_std, -2.5, 0.3))
        return torch.distributions.Normal(mean, std)

    def value(self, obs_norm: torch.Tensor) -> torch.Tensor:
        return self.critic(obs_norm).squeeze(-1)


def _save_ppo_checkpoint(
    path: Path,
    *,
    ac: GaussianActorCritic,
    obs_norm: RunningObsNorm,
    cfg: StandingToteEnvConfig | StandingPlaceEnvConfig,
    obs_dim: int,
    act_dim: int,
    iteration: int,
    metrics: dict[str, float],
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    cfg_dict = asdict(cfg)
    cfg_dict["xml_path"] = str(cfg.xml_path)
    if cfg.task == "place":
        cfg_dict["action_mode"] = "absolute_hold"
        cfg_dict["left_hold_upper_dds"] = LEFT_HOLD_UPPER_DDS.tolist()
        cfg_dict["right_hold_upper_dds"] = RIGHT_HOLD_UPPER_DDS.tolist()
    else:
        cfg_dict["action_mode"] = "absolute_ready"
    cfg_dict["ready_upper_dds"] = READY_UPPER_DDS.tolist()
    cfg_dict["action_half_range_dds"] = ACTION_HALF_RANGE_DDS.tolist()
    cfg_dict["waist_pitch_min"] = -0.45
    cfg_dict["waist_pitch_max"] = 0.52
    payload = {
        "actor_state_dict": ac.actor.state_dict(),
        "obs_norm_state_dict": obs_norm.state_dict(),
        "obs_dim": int(obs_dim),
        "act_dim": int(act_dim),
        "env_config": cfg_dict,
        "iteration": int(iteration),
        "metrics": metrics,
    }
    torch.save(payload, path)


@torch.no_grad()
def evaluate_deterministic(
    env: NablaStandingToteEnv | NablaStandingPlaceEnv,
    ac: GaussianActorCritic,
    obs_norm: RunningObsNorm,
) -> dict[str, float]:
    ac.eval()
    obs = env.reset()
    ep_ret = torch.zeros((env.n,), dtype=torch.float32, device=env.device)
    last_info: dict[str, torch.Tensor] = {}
    for _ in range(env.cfg.max_steps):
        act = ac.actor(obs_norm(obs))
        obs, rew, _done, info = env.step(act)
        ep_ret += torch.where(torch.isfinite(rew), rew, torch.zeros_like(rew))
        last_info = info
    ac.train()
    metrics = {
        "pass_rate": float(last_info["passed"].mean().item()),
        "mean_return": float(ep_ret.mean().item()),
        "bottles_ok": float(last_info["bottles_ok"].mean().item()),
        "tote_upright": float(last_info["tote_upright"].mean().item()),
        "mean_std": float(torch.exp(torch.clamp(ac.log_std, -2.5, 0.3)).mean().item()),
    }
    if "clearance_m" in last_info:
        metrics["clamped"] = float(last_info["clamped"].mean().item())
        metrics["clearance_m"] = float(last_info["clearance_m"].mean().item())
        metrics["d_rim_m"] = float(last_info["d_rim_m"].mean().item())
        metrics["tucked"] = float(last_info["tucked"].mean().item())
    if "err_xy_m" in last_info:
        metrics["tote_on_dest"] = float(last_info["tote_on_dest"].mean().item())
        metrics["zero_contact"] = float(last_info["zero_contact"].mean().item())
        metrics["err_xy_m"] = float(last_info["err_xy_m"].mean().item())
        metrics["hand_clear_m"] = float(last_info["hand_clear_m"].mean().item())
    if "slot_err_m" in last_info:
        metrics["supported"] = float(last_info["supported"].mean().item())
        metrics["zero_contact"] = float(last_info["zero_contact"].mean().item())
        metrics["slot_err_m"] = float(last_info["slot_err_m"].mean().item())
        metrics["hand_clear_m"] = float(last_info["hand_clear_m"].mean().item())
    return metrics


def train_ppo(
    *,
    env_cfg: StandingToteEnvConfig | StandingPlaceEnvConfig,
    output_dir: Path,
    iterations: int = 120,
    lr: float = 3e-4,
    reward_scale: float = 0.05,
    gamma: float = 0.99,
    gae_lambda: float = 0.95,
    clip_eps: float = 0.2,
    entropy_coef: float = 0.005,
    value_coef: float = 0.5,
    ppo_epochs: int = 4,
    num_minibatches: int = 8,
    desired_kl: float = 0.015,
    eval_every: int = 5,
    seed: int = 42,
    resume_from: Path | None = None,
    init_log_std: float = -0.7,
    bc_anchor_coef: float = 0.0,
) -> dict[str, float]:
    torch.manual_seed(seed)
    device = torch.device(env_cfg.device)
    env: NablaStandingToteEnv | NablaStandingPlaceEnv = (
        NablaStandingPlaceEnv(env_cfg)
        if isinstance(env_cfg, StandingPlaceEnvConfig)
        else NablaStandingToteEnv(env_cfg)
    )
    obs_norm = RunningObsNorm(env.OBS_DIM).to(device)
    ac = GaussianActorCritic(env.OBS_DIM, env.ACT_DIM, init_log_std=init_log_std).to(device)
    bc_ref_actor: ActorMLP | None = None
    bc_ref_obs_norm: RunningObsNorm | None = None
    if resume_from is not None:
        ckpt = torch.load(resume_from, map_location=device, weights_only=False)
        ac.actor.load_state_dict(ckpt["actor_state_dict"])
        obs_norm.load_state_dict(ckpt["obs_norm_state_dict"])
        print(f"Resumed actor & obs_norm from {resume_from} (iter={ckpt.get('iteration')})", flush=True)
        if bc_anchor_coef > 0.0:
            bc_ref_actor = ActorMLP(env.OBS_DIM, env.ACT_DIM).to(device)
            bc_ref_actor.load_state_dict(ckpt["actor_state_dict"])
            bc_ref_actor.eval()
            for p in bc_ref_actor.parameters():
                p.requires_grad_(False)
            bc_ref_obs_norm = RunningObsNorm(env.OBS_DIM).to(device)
            bc_ref_obs_norm.load_state_dict(ckpt["obs_norm_state_dict"])
            bc_ref_obs_norm.eval()
            print(f"Enabled frozen BC manifold anchor (coef={bc_anchor_coef})", flush=True)
    actor_params = [*ac.actor.parameters(), ac.log_std]
    critic_params = list(ac.critic.parameters())
    opt = torch.optim.AdamW(
        [
            {"params": actor_params, "lr": lr},
            {"params": critic_params, "lr": lr},
        ],
        weight_decay=1e-4,
    )

    output_dir.mkdir(parents=True, exist_ok=True)
    metrics_path = output_dir / "metrics.jsonl"

    T = env_cfg.max_steps
    N = env.n
    obs_buf = torch.zeros((T, N, env.OBS_DIM), dtype=torch.float32, device=device)
    act_buf = torch.zeros((T, N, env.ACT_DIM), dtype=torch.float32, device=device)
    logp_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    rew_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    val_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    done_buf = torch.zeros((T, N), dtype=torch.float32, device=device)

    best_pass = -1.0
    best_ret = -1e9
    cur_lr = lr
    t0 = time.perf_counter()

    for it in range(1, iterations + 1):
        # 1. Full parallel episode rollout across all N=2048 wide worlds (pure forward, no autograd!).
        with torch.no_grad():
            obs = env.reset()
            if it == 1:
                obs_norm.update(obs)
            for t in range(T):
                obs_n = obs_norm(obs)
                dist = ac.dist(obs_n)
                raw_act = dist.sample()
                act = torch.clamp(raw_act, -1.0, 1.0)
                logp = dist.log_prob(raw_act).sum(dim=-1)
                val = ac.value(obs_n)

                next_obs, rew, done, _info = env.step(act)
                finite = torch.isfinite(rew) & torch.isfinite(next_obs).all(dim=-1)
                # Preserve full reward headroom through r_success (up to 150/step) and scale
                # so critic returns stay O(1-10) and never saturate or swamp actor gradients.
                safe_rew = (
                    torch.where(finite, torch.clamp(rew, -20.0, 150.0), torch.zeros_like(rew))
                    * float(reward_scale)
                )

                obs_buf[t] = obs
                act_buf[t] = raw_act
                logp_buf[t] = logp
                rew_buf[t] = safe_rew
                val_buf[t] = val
                done_buf[t] = (done | (~finite)).float()
                obs = torch.where(finite.unsqueeze(-1), next_obs, obs)

            # Keep BC/resumed obs_norm frozen so iter-1 exploration never scrambles a pretrained actor!
            if resume_from is None:
                obs_norm.update(obs_buf.reshape(-1, env.OBS_DIM))

            # GAE(lambda)
            adv = torch.zeros_like(rew_buf)
            last_gae = torch.zeros((N,), dtype=torch.float32, device=device)
            next_val = torch.zeros((N,), dtype=torch.float32, device=device)
            for t in reversed(range(T)):
                non_term = 1.0 - done_buf[t]
                delta = rew_buf[t] + gamma * next_val * non_term - val_buf[t]
                last_gae = delta + gamma * gae_lambda * non_term * last_gae
                adv[t] = last_gae
                next_val = val_buf[t]
            ret = adv + val_buf

        # 2. PPO minibatch updates with adaptive KL LR scheduling (IsaacLab / RSL-RL recipe!).
        b_raw_obs = obs_buf.reshape(-1, env.OBS_DIM).detach()
        b_obs = obs_norm(b_raw_obs).detach()
        b_bc_act = (
            bc_ref_actor(bc_ref_obs_norm(b_raw_obs)).detach()
            if (bc_ref_actor is not None and bc_ref_obs_norm is not None)
            else None
        )
        b_act = act_buf.reshape(-1, env.ACT_DIM).detach()
        b_logp = logp_buf.reshape(-1).detach()
        b_adv = adv.reshape(-1).detach()
        b_ret = ret.reshape(-1).detach()
        b_adv = (b_adv - b_adv.mean()) / (b_adv.std() + 1e-8)

        total_n = b_obs.shape[0]
        mb_size = total_n // num_minibatches
        mean_kl = 0.0
        mean_vloss = 0.0
        for _ in range(ppo_epochs):
            perm = torch.randperm(total_n, device=device)
            for start in range(0, total_n, mb_size):
                idx = perm[start : start + mb_size]
                dist = ac.dist(b_obs[idx])
                new_logp = dist.log_prob(b_act[idx]).sum(dim=-1)
                ent = dist.entropy().sum(dim=-1).mean()
                ratio = torch.exp(torch.clamp(new_logp - b_logp[idx], -10.0, 10.0))
                surr1 = ratio * b_adv[idx]
                surr2 = torch.clamp(ratio, 1.0 - clip_eps, 1.0 + clip_eps) * b_adv[idx]
                pi_loss = -torch.minimum(surr1, surr2).mean()
                v_pred = ac.value(b_obs[idx])
                v_loss = 0.5 * (v_pred - b_ret[idx]).pow(2).mean()
                bc_loss = (
                    (dist.mean - b_bc_act[idx]).pow(2).mean()
                    if b_bc_act is not None
                    else torch.zeros((), device=device)
                )
                loss = pi_loss + value_coef * v_loss - entropy_coef * ent + bc_anchor_coef * bc_loss

                opt.zero_grad(set_to_none=True)
                loss.backward()
                # Clip actor and critic gradients separately so critic v_loss never crushes actor updates.
                torch.nn.utils.clip_grad_norm_(actor_params, max_norm=1.0)
                torch.nn.utils.clip_grad_norm_(critic_params, max_norm=1.0)
                opt.step()

                with torch.no_grad():
                    kl = (b_logp[idx] - new_logp).mean().abs().item()
                    mean_kl = 0.9 * mean_kl + 0.1 * kl
                    mean_vloss = 0.9 * mean_vloss + 0.1 * float(v_loss.item())

        # Adaptive LR via KL target (RSL-RL standard for fast, stable locomotion/manipulation PPO).
        if mean_kl > desired_kl * 2.0:
            cur_lr = max(1e-5, cur_lr / 1.5)
        elif mean_kl < desired_kl / 2.0 and mean_kl > 0.0:
            cur_lr = min(3e-3, cur_lr * 1.5)
        for pg in opt.param_groups:
            pg["lr"] = cur_lr

        if it % eval_every == 0 or it == 1 or it == iterations:
            ev = evaluate_deterministic(env, ac, obs_norm)
            row = {
                "iter": it,
                "elapsed_s": round(time.perf_counter() - t0, 1),
                "lr": round(cur_lr, 6),
                "kl": round(mean_kl, 5),
                "vloss": round(mean_vloss, 3),
                **{k: round(v, 4) for k, v in ev.items()},
            }
            with metrics_path.open("a") as fh:
                fh.write(json.dumps(row) + "\n")
            print(json.dumps(row), flush=True)

            _save_ppo_checkpoint(
                output_dir / "last.pt",
                ac=ac,
                obs_norm=obs_norm,
                cfg=env_cfg,
                obs_dim=env.OBS_DIM,
                act_dim=env.ACT_DIM,
                iteration=it,
                metrics=ev,
            )
            if ev["pass_rate"] > best_pass or (
                abs(ev["pass_rate"] - best_pass) < 1e-4 and ev["mean_return"] > best_ret
            ):
                best_pass = ev["pass_rate"]
                best_ret = ev["mean_return"]
                _save_ppo_checkpoint(
                    output_dir / "best.pt",
                    ac=ac,
                    obs_norm=obs_norm,
                    cfg=env_cfg,
                    obs_dim=env.OBS_DIM,
                    act_dim=env.ACT_DIM,
                    iteration=it,
                    metrics=ev,
                )

    return {"best_pass_rate": best_pass, "best_return": best_ret}


def main() -> None:
    parser = argparse.ArgumentParser(description="Train Stage C standing RL teachers with 2048-world PPO on NablaEngine.")
    parser.add_argument("--xml", type=Path, required=True)
    parser.add_argument("--task", choices=("grasp_tote", "set_down_tote", "place"), default="grasp_tote")
    parser.add_argument("--num-envs", type=int, default=2048)
    parser.add_argument("--max-steps", type=int, default=45)
    parser.add_argument("--iterations", type=int, default=120)
    parser.add_argument("--lr", type=float, default=5e-4)
    parser.add_argument("--reward-scale", type=float, default=0.05)
    parser.add_argument("--eval-every", type=int, default=5)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--device", type=str, default="cuda:0")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--resume-from", type=Path, default=None)
    parser.add_argument("--strict-bottles", action="store_true")
    parser.add_argument("--max-joint-step", type=float, default=0.22)
    parser.add_argument("--init-log-std", type=float, default=-0.7)
    parser.add_argument("--bc-anchor-coef", type=float, default=0.0)
    args = parser.parse_args()

    cfg: StandingToteEnvConfig | StandingPlaceEnvConfig
    if args.task == "place":
        cfg = StandingPlaceEnvConfig(
            xml_path=args.xml,
            task="place",
            num_envs=args.num_envs,
            max_steps=args.max_steps,
            device=args.device,
            strict_bottles=True,
        )
    else:
        cfg = StandingToteEnvConfig(
            xml_path=args.xml,
            task=args.task,
            num_envs=args.num_envs,
            max_steps=args.max_steps,
            max_joint_step_rad=args.max_joint_step,
            device=args.device,
            strict_bottles=args.strict_bottles,
        )
    summary = train_ppo(
        env_cfg=cfg,
        output_dir=args.output_dir,
        iterations=args.iterations,
        lr=args.lr,
        reward_scale=args.reward_scale,
        eval_every=args.eval_every,
        seed=args.seed,
        resume_from=args.resume_from,
        init_log_std=args.init_log_std,
        bc_anchor_coef=args.bc_anchor_coef,
    )
    print(f"DONE PPO {args.task}: {summary}", flush=True)


if __name__ == "__main__":
    main()
