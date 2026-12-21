"""Stage C Short-Horizon Actor-Critic (SHAC / NablaPO-style) trainer on NablaEngine.

Trains standing privileged manipulation teachers (``grasp_tote``, ``set_down_tote``)
via exact analytic contact gradients through ``nablaengine.torch_ffi.step`` with
bootstrapped twin target critics, running observation normalization, and strict
gradient clipping + NaN guards.

Usage (inside ``/workspace/nabla_venv``):
    CUDA_VISIBLE_DEVICES=1 /workspace/nabla_venv/bin/python -m examples.g1_skills.rl_teachers.train_shac \
        --xml /workspace/stage_c/g1_standing_full.xml \
        --task grasp_tote \
        --num-envs 512 \
        --horizon 6 \
        --iterations 400 \
        --output-dir /workspace/runs/stage_c_grasp_tote_shac
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import time

import torch
import torch.nn as nn

from examples.g1_skills.rl_teachers.standing_tote_env import (
    NablaStandingToteEnv,
    StandingToteEnvConfig,
)


class RunningObsNorm(nn.Module):
    """Online mean/std normalizer saved directly inside the policy checkpoint."""

    def __init__(self, dim: int, eps: float = 1e-5, clip: float = 10.0) -> None:
        super().__init__()
        self.register_buffer("mean", torch.zeros(dim, dtype=torch.float32))
        self.register_buffer("var", torch.ones(dim, dtype=torch.float32))
        self.register_buffer("count", torch.tensor(1e-4, dtype=torch.float32))
        self.eps = eps
        self.clip = clip

    @torch.no_grad()
    def update(self, x: torch.Tensor) -> None:
        x_flat = x.detach().reshape(-1, x.shape[-1])
        finite_mask = torch.isfinite(x_flat).all(dim=-1)
        if not bool(finite_mask.any()):
            return
        x_clean = x_flat[finite_mask]
        batch_count = float(x_clean.shape[0])
        batch_mean = x_clean.mean(dim=0)
        batch_var = x_clean.var(dim=0, unbiased=False)
        delta = batch_mean - self.mean
        tot_count = self.count + batch_count
        new_mean = self.mean + delta * (batch_count / tot_count)
        m_a = self.var * self.count
        m_b = batch_var * batch_count
        m2 = m_a + m_b + delta.pow(2) * self.count * batch_count / tot_count
        self.mean.copy_(new_mean)
        self.var.copy_(torch.clamp(m2 / tot_count, min=1e-4))
        self.count.copy_(tot_count)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        out = (x - self.mean) / torch.sqrt(self.var + self.eps)
        return torch.clamp(out, -self.clip, self.clip)


class ActorMLP(nn.Module):
    """Smooth LayerNorm+ELU MLP actor outputting rate-limited deltas in [-1, 1]^17."""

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
        nn.init.uniform_(self.head.weight, -1e-3, 1e-3)
        nn.init.zeros_(self.head.bias)

    def forward(self, obs_norm: torch.Tensor) -> torch.Tensor:
        return torch.tanh(self.head(self.trunk(obs_norm)))


class TwinCriticMLP(nn.Module):
    """Twin value critics for low-bias SHAC terminal bootstrapping."""

    def __init__(self, obs_dim: int, hidden: tuple[int, ...] = (256, 256, 128)) -> None:
        super().__init__()
        self.v1 = self._make_net(obs_dim, hidden)
        self.v2 = self._make_net(obs_dim, hidden)

    @staticmethod
    def _make_net(obs_dim: int, hidden: tuple[int, ...]) -> nn.Sequential:
        layers: list[nn.Module] = []
        in_d = obs_dim
        for h in hidden:
            layers.append(nn.Linear(in_d, h))
            layers.append(nn.LayerNorm(h))
            layers.append(nn.ELU())
            in_d = h
        layers.append(nn.Linear(in_d, 1))
        return nn.Sequential(*layers)

    def forward(self, obs_norm: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        return self.v1(obs_norm).squeeze(-1), self.v2(obs_norm).squeeze(-1)

    def min_value(self, obs_norm: torch.Tensor) -> torch.Tensor:
        v1, v2 = self.forward(obs_norm)
        return torch.minimum(v1, v2)


def _save_checkpoint(
    path: Path,
    *,
    actor: ActorMLP,
    obs_norm: RunningObsNorm,
    cfg: StandingToteEnvConfig,
    iteration: int,
    metrics: dict[str, float],
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    cfg_dict = asdict(cfg)
    cfg_dict["xml_path"] = str(cfg.xml_path)
    payload = {
        "actor_state_dict": actor.state_dict(),
        "obs_norm_state_dict": obs_norm.state_dict(),
        "obs_dim": NablaStandingToteEnv.OBS_DIM,
        "act_dim": NablaStandingToteEnv.ACT_DIM,
        "env_config": cfg_dict,
        "iteration": int(iteration),
        "metrics": metrics,
    }
    torch.save(payload, path)


def train_shac(
    *,
    env_cfg: StandingToteEnvConfig,
    output_dir: Path,
    horizon: int = 6,
    iterations: int = 400,
    gamma: float = 0.99,
    lam: float = 0.95,
    actor_lr: float = 1e-3,
    critic_lr: float = 1e-3,
    critic_updates: int = 8,
    critic_minibatch: int = 512,
    target_tau: float = 0.05,
    action_noise_std: float = 0.05,
    eval_every: int = 25,
    seed: int = 42,
) -> dict[str, float]:
    torch.manual_seed(seed)
    device = torch.device(env_cfg.device)
    env = NablaStandingToteEnv(env_cfg)

    obs_norm = RunningObsNorm(env.OBS_DIM).to(device)
    actor = ActorMLP(env.OBS_DIM, env.ACT_DIM).to(device)
    critic = TwinCriticMLP(env.OBS_DIM).to(device)
    target_critic = TwinCriticMLP(env.OBS_DIM).to(device)
    target_critic.load_state_dict(critic.state_dict())
    for p in target_critic.parameters():
        p.requires_grad_(False)

    actor_opt = torch.optim.AdamW(actor.parameters(), lr=actor_lr, weight_decay=1e-4)
    critic_opt = torch.optim.AdamW(critic.parameters(), lr=critic_lr, weight_decay=1e-4)

    output_dir.mkdir(parents=True, exist_ok=True)
    metrics_path = output_dir / "metrics.jsonl"

    obs = env.reset()
    obs_norm.update(obs)

    best_pass_rate = -1.0
    best_return = -1e9
    t0 = time.perf_counter()

    # Stagger initial episode progress across envs so resets are evenly distributed across SHAC chunks!
    with torch.no_grad():
        stagger = torch.randint(0, env_cfg.max_steps, (env.n,), device=device)
        env.step_count.copy_(stagger)

    for it in range(1, iterations + 1):
        # Cosine LR decay for smooth late-stage precision.
        lr_mult = 0.1 + 0.9 * 0.5 * (1.0 + math.cos(math.pi * float(it - 1) / float(max(1, iterations))))
        for pg in actor_opt.param_groups:
            pg["lr"] = actor_lr * lr_mult
        for pg in critic_opt.param_groups:
            pg["lr"] = critic_lr * lr_mult

        noise_scale = action_noise_std * max(0.15, 1.0 - float(it) / float(iterations))

        env.detach_state()
        obs = env.compute_obs().detach()

        obs_buf: list[torch.Tensor] = []
        rew_buf: list[torch.Tensor] = []
        done_buf: list[torch.Tensor] = []
        next_obs_buf: list[torch.Tensor] = []

        actor_opt.zero_grad(set_to_none=True)
        discounted_return = torch.zeros((env.n,), dtype=torch.float32, device=device)
        alive = torch.ones((env.n,), dtype=torch.float32, device=device)
        gamma_pow = 1.0

        for _h in range(horizon):
            obs_n = obs_norm(obs)
            act = actor(obs_n)
            if noise_scale > 0.0:
                act = torch.clamp(act + torch.randn_like(act) * noise_scale, -1.0, 1.0)

            next_obs, rew, done, _info = env.step(act)

            # Guard against rare numerical spikes in single worlds.
            finite_step = torch.isfinite(rew) & torch.isfinite(next_obs).all(dim=-1)
            safe_rew = torch.where(finite_step, torch.clamp(rew, -50.0, 50.0), torch.zeros_like(rew))

            discounted_return = discounted_return + gamma_pow * alive * safe_rew
            obs_buf.append(obs.detach())
            rew_buf.append(safe_rew.detach())
            done_buf.append((done | (~finite_step)).float().detach())
            next_obs_buf.append(torch.where(finite_step.unsqueeze(-1), next_obs.detach(), obs.detach()))

            # For worlds that hit terminal inside this chunk, stop accumulating post-reset reward into
            # this differentiable trajectory; we'll reset them cleanly right after the chunk.
            alive = alive * (~(done | (~finite_step))).float()
            gamma_pow *= gamma
            obs = next_obs

        # Bootstrap terminal value for still-alive worlds using target critic!
        with torch.no_grad():
            obs_norm.update(torch.cat(obs_buf, dim=0))
        term_obs_n = obs_norm(obs)
        # Keep gradient flowing through term_obs_n -> obs -> physics -> actor!
        v_term = target_critic.min_value(term_obs_n)
        v_term = torch.where(torch.isfinite(v_term), v_term, torch.zeros_like(v_term))
        total_obj = discounted_return + gamma_pow * alive * v_term
        actor_loss = -total_obj.mean()

        actor_loss.backward()
        grad_norm = float(torch.nn.utils.clip_grad_norm_(actor.parameters(), max_norm=1.0).item())
        if math.isfinite(grad_norm):
            actor_opt.step()
        else:
            actor_opt.zero_grad(set_to_none=True)

        # Reset any worlds that reached max_steps or became non-finite!
        with torch.no_grad():
            bad_state = (~torch.isfinite(env.qpos).all(dim=-1)) | (~torch.isfinite(env.qvel).all(dim=-1))
            need_reset = (env.step_count >= env_cfg.max_steps) | bad_state
            if bool(need_reset.any()):
                reset_ids = torch.nonzero(need_reset, as_tuple=False).squeeze(-1)
                env.reset(reset_ids)

        # Compute TD(lambda) value targets over the H-step chunk and fit twin critics!
        with torch.no_grad():
            obs_t = torch.stack(obs_buf, dim=0)  # (H, N, obs_dim)
            rew_t = torch.stack(rew_buf, dim=0)  # (H, N)
            done_t = torch.stack(done_buf, dim=0)  # (H, N)
            next_t = torch.stack(next_obs_buf, dim=0)  # (H, N, obs_dim)

            next_v = target_critic.min_value(obs_norm(next_t))  # (H, N)
            ret_t = torch.zeros_like(rew_t)
            running_g = next_v[-1] * (1.0 - done_t[-1])
            for h_idx in reversed(range(horizon)):
                nd = 1.0 - done_t[h_idx]
                td_target = rew_t[h_idx] + gamma * nd * next_v[h_idx]
                running_g = rew_t[h_idx] + gamma * nd * (lam * running_g + (1.0 - lam) * next_v[h_idx])
                ret_t[h_idx] = torch.where(done_t[h_idx] > 0.5, td_target, running_g)

            flat_obs = obs_norm(obs_t.reshape(-1, env.OBS_DIM))
            flat_ret = torch.clamp(ret_t.reshape(-1), -500.0, 500.0)
            valid = torch.isfinite(flat_obs).all(dim=-1) & torch.isfinite(flat_ret)
            flat_obs = flat_obs[valid]
            flat_ret = flat_ret[valid]

        critic_loss_val = 0.0
        n_samples = int(flat_obs.shape[0])
        if n_samples >= 32:
            mb = min(critic_minibatch, n_samples)
            for _ in range(critic_updates):
                perm = torch.randint(0, n_samples, (mb,), device=device)
                v1, v2 = critic(flat_obs[perm])
                y = flat_ret[perm]
                c_loss = 0.5 * ((v1 - y).pow(2).mean() + (v2 - y).pow(2).mean())
                critic_opt.zero_grad(set_to_none=True)
                c_loss.backward()
                torch.nn.utils.clip_grad_norm_(critic.parameters(), max_norm=2.0)
                critic_opt.step()
                critic_loss_val = float(c_loss.item())

            with torch.no_grad():
                for p, tp in zip(critic.parameters(), target_critic.parameters(), strict=True):
                    tp.data.lerp_(p.data, target_tau)

        if it % eval_every == 0 or it == 1 or it == iterations:
            # Deterministic full-episode evaluation across ALL env_cfg.num_envs wide worlds!
            eval_metrics = evaluate_deterministic(env, actor, obs_norm)
            row = {
                "iter": it,
                "elapsed_s": round(time.perf_counter() - t0, 1),
                "actor_loss": round(float(actor_loss.item()), 4),
                "critic_loss": round(critic_loss_val, 4),
                "grad_norm": round(grad_norm, 3) if math.isfinite(grad_norm) else -1.0,
                **{k: round(v, 4) for k, v in eval_metrics.items()},
            }
            with metrics_path.open("a") as fh:
                fh.write(json.dumps(row) + "\n")
            print(json.dumps(row), flush=True)

            _save_checkpoint(
                output_dir / "last.pt",
                actor=actor,
                obs_norm=obs_norm,
                cfg=env_cfg,
                iteration=it,
                metrics=eval_metrics,
            )
            if (
                eval_metrics["pass_rate"] > best_pass_rate
                or (
                    abs(eval_metrics["pass_rate"] - best_pass_rate) < 1e-4
                    and eval_metrics["mean_return"] > best_return
                )
            ):
                best_pass_rate = eval_metrics["pass_rate"]
                best_return = eval_metrics["mean_return"]
                _save_checkpoint(
                    output_dir / "best.pt",
                    actor=actor,
                    obs_norm=obs_norm,
                    cfg=env_cfg,
                    iteration=it,
                    metrics=eval_metrics,
                )

            # Re-stagger after full deterministic eval so training stays diverse!
            obs = env.reset()
            with torch.no_grad():
                env.step_count.copy_(torch.randint(0, env_cfg.max_steps, (env.n,), device=device))

    return {"best_pass_rate": best_pass_rate, "best_return": best_return}


@torch.no_grad()
def evaluate_deterministic(
    env: NablaStandingToteEnv,
    actor: ActorMLP,
    obs_norm: RunningObsNorm,
) -> dict[str, float]:
    """Run a full max_steps deterministic episode across all parallel GPU worlds."""
    actor.eval()
    obs = env.reset()
    ep_ret = torch.zeros((env.n,), dtype=torch.float32, device=env.device)
    last_info: dict[str, torch.Tensor] = {}
    for _ in range(env.cfg.max_steps):
        act = actor(obs_norm(obs))
        obs, rew, _done, info = env.step(act)
        ep_ret += torch.where(torch.isfinite(rew), rew, torch.zeros_like(rew))
        last_info = info
    actor.train()
    metrics = {
        "pass_rate": float(last_info["passed"].mean().item()),
        "mean_return": float(ep_ret.mean().item()),
        "bottles_ok": float(last_info["bottles_ok"].mean().item()),
        "tote_upright": float(last_info["tote_upright"].mean().item()),
    }
    if "clearance_m" in last_info:
        metrics["clearance_m"] = float(last_info["clearance_m"].mean().item())
        metrics["d_rim_m"] = float(last_info["d_rim_m"].mean().item())
        metrics["tucked"] = float(last_info["tucked"].mean().item())
    if "err_xy_m" in last_info:
        metrics["err_xy_m"] = float(last_info["err_xy_m"].mean().item())
        metrics["hand_clear_m"] = float(last_info["hand_clear_m"].mean().item())
    return metrics


def main() -> None:
    parser = argparse.ArgumentParser(description="Train Stage C standing RL teachers on NablaEngine.")
    parser.add_argument("--xml", type=Path, required=True)
    parser.add_argument("--task", choices=("grasp_tote", "set_down_tote"), default="grasp_tote")
    parser.add_argument("--num-envs", type=int, default=512)
    parser.add_argument("--max-steps", type=int, default=45)
    parser.add_argument("--horizon", type=int, default=6)
    parser.add_argument("--iterations", type=int, default=400)
    parser.add_argument("--actor-lr", type=float, default=1e-3)
    parser.add_argument("--critic-lr", type=float, default=1e-3)
    parser.add_argument("--noise-std", type=float, default=0.05)
    parser.add_argument("--eval-every", type=int, default=20)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--device", type=str, default="cuda:0")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    cfg = StandingToteEnvConfig(
        xml_path=args.xml,
        task=args.task,
        num_envs=args.num_envs,
        max_steps=args.max_steps,
        device=args.device,
    )
    summary = train_shac(
        env_cfg=cfg,
        output_dir=args.output_dir,
        horizon=args.horizon,
        iterations=args.iterations,
        actor_lr=args.actor_lr,
        critic_lr=args.critic_lr,
        action_noise_std=args.noise_std,
        eval_every=args.eval_every,
        seed=args.seed,
    )
    print(f"DONE {args.task}: {summary}", flush=True)


if __name__ == "__main__":
    main()
