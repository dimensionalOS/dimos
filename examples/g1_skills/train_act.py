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

"""GPU-ready (CUDA BF16 + EMA + cosine LR) trainer for multi-camera G1 ACT skills.

Supports multi-directory dataset mixing (initial teacher demos + SGS-DAgger rounds),
strict episode-level train/val splitting, differential pretrained backbone learning rate,
and offline CPU smoke testing. Explicitly avoids Apple MPS training.
"""

from __future__ import annotations

import argparse
from contextlib import nullcontext
import copy
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import time
from typing import Any

import numpy as np
import torch
from torch.utils.data import DataLoader, WeightedRandomSampler

from examples.g1_skills.act_policy import (
    DINOV2_IMAGE_SIZE,
    ACTConfig,
    BackboneType,
    MultiCameraACT,
    PolicyHeadType,
)
from examples.g1_skills.demo_dataset import (
    EpisodeMeta,
    NormalizerDeviceTensors,
    SkillChunkDataset,
    compute_normalizer,
    discover_episodes,
    prepare_batch_on_device,
)
from examples.g1_skills.visuomotor_codec import DEFAULT_IMAGE_SIZE, NormalizerStats


def _resolve_device(requested: str) -> torch.device:
    if requested == "auto":
        return torch.device("cuda" if torch.cuda.is_available() else "cpu")
    if requested.startswith("mps"):
        raise ValueError("Apple MPS training is disabled due to silent tensor-slicing issues; use cuda or cpu")
    if requested.startswith("cuda") and not torch.cuda.is_available():
        raise RuntimeError("CUDA requested but torch.cuda.is_available() is False")
    return torch.device(requested)


def _episode_val_score(episode_id: str, seed: int) -> float:
    """Stable deterministic [0, 1) hash score keyed strictly by ``(seed, episode_id)``.

    Guarantees that appending new data directories (e.g. DAgger rounds) never flips an
    existing training episode into the validation split and stratifies every source cleanly.
    """
    digest = hashlib.blake2b(f"{seed}:{episode_id}".encode(), digest_size=8).digest()
    return int.from_bytes(digest, "little") / float(1 << 64)


def _split_episodes(
    episodes: list[EpisodeMeta], val_fraction: float, seed: int
) -> tuple[list[EpisodeMeta], list[EpisodeMeta]]:
    if len(episodes) <= 1 or val_fraction <= 0.0:
        return list(episodes), list(episodes)
    scored = [(_episode_val_score(ep.episode_id, seed), ep) for ep in episodes]
    train_eps = [ep for score, ep in scored if score >= val_fraction]
    val_eps = [ep for score, ep in scored if score < val_fraction]
    # Ensure non-empty train and val splits for tiny unit-test corpora.
    if not val_eps:
        ordered = sorted(scored, key=lambda item: item[0])
        val_eps = [ordered[0][1]]
        train_eps = [ep for _, ep in ordered[1:]]
    elif not train_eps:
        ordered = sorted(scored, key=lambda item: item[0])
        train_eps = [ordered[-1][1]]
        val_eps = [ep for _, ep in ordered[:-1]]
    return train_eps, val_eps


def _unwrap_model(model: torch.nn.Module) -> MultiCameraACT:
    orig = getattr(model, "_orig_mod", model)
    assert isinstance(orig, MultiCameraACT)
    return orig


@torch.no_grad()
def _update_ema(
    ema_model: MultiCameraACT,
    model: torch.nn.Module,
    decay: float,
    ema_float_params: list[torch.Tensor] | None = None,
    model_float_params: list[torch.Tensor] | None = None,
) -> None:
    src = _unwrap_model(model)
    if ema_float_params is not None and model_float_params is not None and ema_float_params:
        torch._foreach_lerp_(ema_float_params, model_float_params, 1.0 - decay)
    else:
        for ema_p, p in zip(ema_model.parameters(), src.parameters(), strict=True):
            ema_p.data.mul_(decay).add_(p.data, alpha=1.0 - decay)
    for ema_b, b in zip(ema_model.buffers(), src.buffers(), strict=True):
        ema_b.copy_(b)


@torch.inference_mode()
def _evaluate_loader(
    model: MultiCameraACT,
    loader: DataLoader[dict[str, torch.Tensor]],
    device: torch.device,
    *,
    normalizer_dev: NormalizerDeviceTensors,
    use_bf16: bool,
    max_batches: int | None = None,
    use_spatial_goal: bool = False,
) -> dict[str, float]:
    model.eval()
    totals = {k: torch.zeros((), device=device, dtype=torch.float64) for k in ("loss", "l1_loss", "done_loss", "kl_loss")}
    count = 0
    amp_ctx = (
        torch.amp.autocast("cuda", dtype=torch.bfloat16)
        if use_bf16 and device.type == "cuda"
        else nullcontext()
    )
    is_fm = model.config.policy_head == "flow_matching"
    val_gen = torch.Generator(device=device).manual_seed(12345) if is_fm else None
    for batch in loader:
        batch_dev = prepare_batch_on_device(
            batch,
            normalizer_dev,
            device,
            augment=False,
            proprio_noise_std=0.0,
            use_spatial_goal=use_spatial_goal,
        )
        with amp_ctx:
            losses = model.compute_loss(batch_dev, eval_ode=is_fm, generator=val_gen)
        for key in totals:
            totals[key] = totals[key] + losses[key].detach().to(torch.float64)
        count += 1
        if max_batches is not None and count >= max_batches:
            break
    model.train()
    denom = max(1, count)
    return {k: float(v.item()) / denom for k, v in totals.items()}


def _save_checkpoint(
    path: Path,
    *,
    model: torch.nn.Module,
    ema_model: MultiCameraACT,
    normalizer: NormalizerStats,
    step: int,
    val_metrics: dict[str, float],
) -> None:
    raw_model = _unwrap_model(model)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    torch.save(
        {
            "step": step,
            "config": raw_model.config.to_dict(),
            "normalizer": normalizer.to_dict(),
            "model_state": {k: v.detach().cpu() for k, v in raw_model.state_dict().items()},
            "ema_state": {k: v.detach().cpu() for k, v in ema_model.state_dict().items()},
            "val_metrics": val_metrics,
        },
        tmp,
    )
    tmp.replace(path)


def train_act(
    data_dirs: list[Path],
    output_dir: Path,
    *,
    skill: str = "pick",
    backbone: BackboneType = "resnet18",
    policy_head: PolicyHeadType = "act_cvae",
    pretrained: bool = False,
    use_spatial_goal: bool = False,
    flow_steps: int = 10,
    chunk_size: int = 16,
    proprio_history_steps: int = 1,
    proprio_history_stride: int = 2,
    head_stride: int = 16,
    d_model: int = 256,
    nhead: int = 8,
    num_encoder_layers: int = 4,
    num_decoder_layers: int = 6,
    dim_feedforward: int = 1024,
    latent_dim: int = 32,
    kl_weight: float = 1.0,
    batch_size: int = 64,
    steps: int = 20_000,
    lr: float = 1e-4,
    backbone_lr_scale: float = 0.1,
    weight_decay: float = 1e-4,
    warmup_steps: int = 500,
    ema_decay: float = 0.995,
    val_fraction: float = 0.08,
    eval_every: int = 500,
    dagger_weight: float = 2.0,
    phase_boost: float = 1.0,
    proprio_noise_std: float = 0.002,
    num_workers: int = 4,
    preload_ram: bool = False,
    device_str: str = "auto",
    use_bf16: bool = True,
    compile_model: bool = False,
    resume_from: Path | None = None,
    seed: int = 42,
) -> dict[str, Any]:
    """Train a multi-camera 10 Hz ACT / Flow-Matching skill policy and return summary metrics."""
    torch.manual_seed(seed)
    np.random.seed(seed)
    device = _resolve_device(device_str)
    if device.type == "cuda":
        torch.backends.cuda.matmul.allow_tf32 = True
        torch.backends.cudnn.allow_tf32 = True
        torch.backends.cudnn.benchmark = True

    episodes = discover_episodes(data_dirs, skill=skill, dagger_weight=dagger_weight)
    if not episodes:
        raise ValueError(f"No episodes found for skill={skill!r} in {[str(p) for p in data_dirs]}")

    train_eps, val_eps = _split_episodes(episodes, val_fraction=val_fraction, seed=seed)
    emit_yaw = skill in ("place", "carry", "grasp_tote", "set_down_tote")

    if resume_from is not None:
        ckpt = torch.load(resume_from, map_location="cpu", weights_only=False)
        cfg = ACTConfig.from_dict(ckpt["config"])
        normalizer = NormalizerStats.from_dict(ckpt["normalizer"])
        # Skip ImageNet/HF weight download on resume while preserving cfg.pretrained in metadata.
        model = MultiCameraACT(replace(cfg, pretrained=False)).to(device)
        model.config = cfg
        model.load_state_dict(ckpt["model_state"])
        ema_model = copy.deepcopy(model)
        if ckpt.get("ema_state") is not None:
            ema_model.load_state_dict(ckpt["ema_state"])
    else:
        normalizer = compute_normalizer(train_eps)
        img_size = DINOV2_IMAGE_SIZE if backbone == "dinov2_vits14" else DEFAULT_IMAGE_SIZE
        cfg = ACTConfig(
            skill=skill,
            backbone=backbone,
            policy_head=policy_head,
            pretrained=pretrained,
            image_size=img_size,
            chunk_size=chunk_size,
            d_model=d_model,
            nhead=nhead,
            num_encoder_layers=num_encoder_layers,
            num_decoder_layers=num_decoder_layers,
            dim_feedforward=dim_feedforward,
            latent_dim=latent_dim,
            kl_weight=kl_weight,
            emit_yaw=emit_yaw,
            proprio_history_steps=proprio_history_steps,
            proprio_history_stride=proprio_history_stride,
            head_stride=head_stride,
            use_spatial_goal=use_spatial_goal,
            flow_steps=flow_steps,
        )
        model = MultiCameraACT(cfg).to(device)
        ema_model = copy.deepcopy(model)

    use_gpu_aug = device.type == "cuda"
    normalizer_dev = NormalizerDeviceTensors.from_stats(normalizer, device)

    train_ds = SkillChunkDataset(
        train_eps,
        normalizer,
        chunk_size=cfg.chunk_size,
        proprio_history_steps=cfg.proprio_history_steps,
        proprio_history_stride=cfg.proprio_history_stride,
        augment=not use_gpu_aug,
        preload_ram=preload_ram,
        proprio_noise_std=proprio_noise_std,
        phase_boost=phase_boost,
        raw_tensors=use_gpu_aug,
        use_spatial_goal=cfg.use_spatial_goal,
    )
    val_ds = SkillChunkDataset(
        val_eps,
        normalizer,
        chunk_size=cfg.chunk_size,
        proprio_history_steps=cfg.proprio_history_steps,
        proprio_history_stride=cfg.proprio_history_stride,
        augment=False,
        preload_ram=preload_ram,
        raw_tensors=use_gpu_aug,
        use_spatial_goal=cfg.use_spatial_goal,
    )

    eff_batch = min(batch_size, len(train_ds))
    val_batch_size = max(batch_size, 256) if device.type == "cuda" else batch_size
    use_weighted = any(abs(w - 1.0) > 1e-6 for w in train_ds.sample_weights)
    sampler = (
        WeightedRandomSampler(
            weights=torch.as_tensor(train_ds.sample_weights, dtype=torch.double),
            num_samples=len(train_ds),
            replacement=True,
        )
        if use_weighted
        else None
    )
    pin = device.type == "cuda"
    train_loader = DataLoader(
        train_ds,
        batch_size=eff_batch,
        shuffle=sampler is None,
        sampler=sampler,
        num_workers=num_workers,
        pin_memory=pin,
        drop_last=len(train_ds) >= eff_batch,
        persistent_workers=num_workers > 0,
    )
    val_loader = DataLoader(
        val_ds,
        batch_size=min(val_batch_size, len(val_ds)),
        shuffle=False,
        num_workers=min(2, num_workers),
        pin_memory=pin,
        drop_last=False,
    )

    # Apply reduced LR to visual backbones on BOTH fresh pretrained runs AND resumed fine-tunes.
    use_backbone_scale = (pretrained or cfg.pretrained or resume_from is not None) and (
        backbone_lr_scale != 1.0
    )
    backbone_params = []
    other_params = []
    for name, p in model.named_parameters():
        if not p.requires_grad:
            continue
        if use_backbone_scale and (
            "head_backbone" in name or "wrist_backbone" in name or "dinov2" in name
        ):
            backbone_params.append(p)
        else:
            other_params.append(p)
    param_groups = [{"params": other_params, "lr": lr}]
    if backbone_params:
        param_groups.append({"params": backbone_params, "lr": lr * backbone_lr_scale})
    optimizer = torch.optim.AdamW(
        param_groups, weight_decay=weight_decay, fused=(device.type == "cuda")
    )

    ema_float_params = [p.data for p in ema_model.parameters() if p.is_floating_point()]
    model_float_params = [p.data for p in model.parameters() if p.is_floating_point()]

    if compile_model and device.type == "cuda":
        # Compile forward() once (avoid recompiling on varying Python float kl_scale).
        model.forward = torch.compile(model.forward)  # type: ignore[method-assign]

    def _lr_mult(step_i: int) -> float:
        if warmup_steps > 0 and step_i < warmup_steps:
            return float(step_i + 1) / float(warmup_steps)
        progress = float(step_i - warmup_steps) / float(max(1, steps - warmup_steps))
        return 0.05 + 0.95 * 0.5 * (1.0 + math.cos(math.pi * min(1.0, progress)))

    scheduler = torch.optim.lr_scheduler.LambdaLR(optimizer, _lr_mult)
    output_dir.mkdir(parents=True, exist_ok=True)
    metrics_file = output_dir / "metrics.jsonl"

    best_val_l1 = float("inf")
    last_val: dict[str, float] = {}
    t_start = time.perf_counter()
    train_iter = iter(train_loader)
    model.train()

    amp_enabled = use_bf16 and device.type == "cuda"
    loss_keys = ("loss", "l1_loss", "done_loss", "kl_loss")
    running = {k: torch.zeros((), device=device, dtype=torch.float64) for k in loss_keys}
    running_n = 0

    for step_i in range(1, steps + 1):
        try:
            batch = next(train_iter)
        except StopIteration:
            train_iter = iter(train_loader)
            batch = next(train_iter)

        batch_dev = prepare_batch_on_device(
            batch,
            normalizer_dev,
            device,
            augment=use_gpu_aug,
            proprio_noise_std=proprio_noise_std if use_gpu_aug else 0.0,
            use_spatial_goal=cfg.use_spatial_goal,
        )
        optimizer.zero_grad(set_to_none=True)
        amp_ctx = (
            torch.amp.autocast("cuda", dtype=torch.bfloat16) if amp_enabled else nullcontext()
        )
        kl_scale = (
            min(1.0, float(step_i) / float(warmup_steps)) if warmup_steps > 0 else 1.0
        )
        with amp_ctx:
            losses = model.compute_loss(batch_dev, kl_scale=kl_scale)
            loss = losses["loss"]

        loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), max_norm=1.0)
        optimizer.step()
        scheduler.step()
        _update_ema(
            ema_model,
            model,
            ema_decay,
            ema_float_params=ema_float_params,
            model_float_params=model_float_params,
        )

        for key in loss_keys:
            running[key] = running[key] + losses[key].detach().to(torch.float64)
        running_n += 1

        if step_i % eval_every == 0 or step_i == steps:
            # Evaluate 100% of validation episodes across all data directories (no truncation!).
            val_metrics = _evaluate_loader(
                ema_model,
                val_loader,
                device,
                normalizer_dev=normalizer_dev,
                use_bf16=amp_enabled,
                max_batches=None,
                use_spatial_goal=cfg.use_spatial_goal,
            )
            last_val = val_metrics
            denom = max(1, running_n)
            train_avg = {k: round(float(running[k].item()) / denom, 5) for k in loss_keys}
            running = {k: torch.zeros((), device=device, dtype=torch.float64) for k in loss_keys}
            running_n = 0
            row = {
                "step": step_i,
                "elapsed_s": round(time.perf_counter() - t_start, 2),
                "lr": round(float(optimizer.param_groups[0]["lr"]), 7),
                "train": train_avg,
                "val": {k: round(v, 5) for k, v in val_metrics.items()},
            }
            with metrics_file.open("a") as fh:
                fh.write(json.dumps(row) + "\n")
            print(json.dumps(row), flush=True)

            _save_checkpoint(
                output_dir / "last.pt",
                model=model,
                ema_model=ema_model,
                normalizer=normalizer,
                step=step_i,
                val_metrics=val_metrics,
            )
            if val_metrics["l1_loss"] < best_val_l1:
                best_val_l1 = val_metrics["l1_loss"]
                _save_checkpoint(
                    output_dir / "best.pt",
                    model=model,
                    ema_model=ema_model,
                    normalizer=normalizer,
                    step=step_i,
                    val_metrics=val_metrics,
                )

    val_sources: dict[str, int] = {}
    for ep in val_eps:
        parent_tag = ep.path.parent.parent.name if ep.path.parent.name == "episodes" else ep.path.parent.name
        val_sources[parent_tag] = val_sources.get(parent_tag, 0) + 1

    summary = {
        "skill": skill,
        "device": str(device),
        "backbone": cfg.backbone,
        "policy_head": cfg.policy_head,
        "use_spatial_goal": cfg.use_spatial_goal,
        "flow_steps": cfg.flow_steps,
        "pretrained": cfg.pretrained,
        "backbone_lr_scaled": use_backbone_scale,
        "gpu_augment": use_gpu_aug,
        "compiled": bool(compile_model and device.type == "cuda"),
        "chunk_size": cfg.chunk_size,
        "d_model": cfg.d_model,
        "train_episodes": len(train_eps),
        "val_episodes": len(val_eps),
        "val_samples": len(val_ds),
        "val_sources": val_sources,
        "train_samples": len(train_ds),
        "steps": steps,
        "best_val_l1": round(best_val_l1, 5),
        "last_val": {k: round(v, 5) for k, v in last_val.items()},
        "best_checkpoint": str(output_dir / "best.pt"),
        "last_checkpoint": str(output_dir / "last.pt"),
        "wall_s": round(time.perf_counter() - t_start, 2),
    }
    (output_dir / "train_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Train multi-camera 10 Hz ACT policy for G1 skills")
    parser.add_argument(
        "--skill",
        choices=("pick", "place", "carry", "grasp_tote", "set_down_tote"),
        required=True,
    )
    parser.add_argument("--data-dir", type=Path, action="append", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--backbone", choices=("resnet18", "conv_tiny", "dinov2_vits14"), default="resnet18"
    )
    parser.add_argument(
        "--policy-head", choices=("act_cvae", "flow_matching"), default="act_cvae"
    )
    parser.add_argument("--pretrained", action="store_true")
    parser.add_argument("--use-spatial-goal", action="store_true")
    parser.add_argument("--flow-steps", type=int, default=10)
    parser.add_argument("--chunk-size", type=int, default=16)
    parser.add_argument("--proprio-history-steps", type=int, default=1)
    parser.add_argument("--proprio-history-stride", type=int, default=2)
    parser.add_argument("--head-stride", type=int, choices=(8, 16), default=16)
    parser.add_argument("--d-model", type=int, default=256)
    parser.add_argument("--nhead", type=int, default=8)
    parser.add_argument("--encoder-layers", type=int, default=4)
    parser.add_argument("--decoder-layers", type=int, default=6)
    parser.add_argument("--ffn-dim", type=int, default=1024)
    parser.add_argument("--latent-dim", type=int, default=32)
    parser.add_argument("--kl-weight", type=float, default=1.0)
    parser.add_argument("--batch-size", type=int, default=64)
    parser.add_argument("--steps", type=int, default=20_000)
    parser.add_argument("--lr", type=float, default=1e-4)
    parser.add_argument("--backbone-lr-scale", type=float, default=0.1)
    parser.add_argument("--weight-decay", type=float, default=1e-4)
    parser.add_argument("--warmup-steps", type=int, default=500)
    parser.add_argument("--ema-decay", type=float, default=0.995)
    parser.add_argument("--val-fraction", type=float, default=0.08)
    parser.add_argument("--eval-every", type=int, default=500)
    parser.add_argument("--dagger-weight", type=float, default=2.0)
    parser.add_argument("--phase-boost", type=float, default=1.0)
    parser.add_argument("--proprio-noise-std", type=float, default=0.003)
    parser.add_argument("--num-workers", type=int, default=4)
    parser.add_argument("--preload-ram", action="store_true")
    parser.add_argument("--device", default="auto")
    parser.add_argument("--no-bf16", action="store_true")
    parser.add_argument("--compile", action="store_true")
    parser.add_argument("--resume-from", type=Path, default=None)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    summary = train_act(
        args.data_dir,
        args.output_dir,
        skill=args.skill,
        backbone=args.backbone,
        policy_head=args.policy_head,
        pretrained=args.pretrained,
        use_spatial_goal=args.use_spatial_goal,
        flow_steps=args.flow_steps,
        chunk_size=args.chunk_size,
        proprio_history_steps=args.proprio_history_steps,
        proprio_history_stride=args.proprio_history_stride,
        head_stride=args.head_stride,
        d_model=args.d_model,
        nhead=args.nhead,
        num_encoder_layers=args.encoder_layers,
        num_decoder_layers=args.decoder_layers,
        dim_feedforward=args.ffn_dim,
        latent_dim=args.latent_dim,
        kl_weight=args.kl_weight,
        batch_size=args.batch_size,
        steps=args.steps,
        lr=args.lr,
        backbone_lr_scale=args.backbone_lr_scale,
        weight_decay=args.weight_decay,
        warmup_steps=args.warmup_steps,
        ema_decay=args.ema_decay,
        val_fraction=args.val_fraction,
        eval_every=args.eval_every,
        dagger_weight=args.dagger_weight,
        phase_boost=args.phase_boost,
        proprio_noise_std=args.proprio_noise_std,
        num_workers=args.num_workers,
        preload_ram=args.preload_ram,
        device_str=args.device,
        use_bf16=not args.no_bf16,
        compile_model=args.compile,
        resume_from=args.resume_from,
        seed=args.seed,
    )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
