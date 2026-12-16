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

"""PyTorch diffusion policy, DrQ augmentation, and inference-priority gate for Live Imitation.

Implements the ResNet-34 (GroupNorm) + 3-block MLP DDIM diffusion architecture from
Stanford IRIS Lab's *Live Imitation: Robot Learning in Minutes*, plus DrQ random-shift
augmentation, hands-free replay upweighting, tracking-lag alignment, and smoothest-candidate
selection.
"""

from __future__ import annotations

from collections.abc import Iterator
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import dataclass
import math
import os
from pathlib import Path
import threading
import time
from typing import Any, Literal, cast

import numpy as np
from numpy.typing import NDArray
import torch
from torch.amp.autocast_mode import autocast
from torch.amp.grad_scaler import GradScaler
import torch.nn as nn
from torch.nn import Module as _TorchModule
import torch.nn.functional as fn

from dimos.imitation.live.episode import ReplayBuffer, bc_rows, policy_rows
from dimos.imitation.live.safety import (
    SmoothingKind,
    pick_candidate,
    smooth_chunks,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

DIFFUSION_STEPS = 10
X0_CLIP = 8.0
JITTER_STRENGTH = (0.2, 0.2, 0.2, 0.02)
PrecisionMode = Literal["auto", "bf16", "fp16", "fp32"]


def vp_betas(steps: int = DIFFUSION_STEPS) -> NDArray[np.float32]:
    """Variance-preserving continuous-time beta schedule."""
    step_idx = np.arange(1, steps + 1, dtype=np.float64)
    return (
        1.0 - np.exp(-0.1 / steps - 0.5 * (10.0 - 0.1) * (2.0 * step_idx - 1.0) / (steps**2))
    ).astype(np.float32)


BETAS = vp_betas()
ALPHA_HATS = np.cumprod(1.0 - BETAS).astype(np.float32)


@dataclass(frozen=True)
class ModelConfig:
    """Hyperparameters for :class:`LiveDiffusionAlgorithm`."""

    batch: int = 512
    micro: int = 64
    updates: int = 5
    candidates: int = 8
    replay_weight: int = 1
    min_rows: int = 1
    seed: int = 0
    precision: PrecisionMode = "auto"
    compile: bool = False
    device: str | None = None
    drq_pad: int = 0
    include_policy: bool = False
    human_weight: int = 4
    policy_mask_s: float = 1.5


class InferenceGate:
    """Pause training microbatches whenever an inference query is active or imminent."""

    def __init__(self, guard: float = 0.005, expire: float = 0.06) -> None:
        self.cv = threading.Condition()
        self.active = 0
        self.expected: float | None = None
        self.micro = 0.0
        self.gap = 1.0
        self.guard = guard
        self.expire = expire

    @contextmanager
    def inference(self) -> Iterator[None]:
        with self.cv:
            self.active += 1
            self.expected = None
        try:
            yield
        finally:
            with self.cv:
                self.active -= 1
                self.cv.notify_all()

    def expect(self, received: float, delay: int, execute: int, rate: float) -> None:
        with self.cv:
            self.gap = (execute - int(delay == 0)) / rate
            self.expected = received + self.gap

    def wait(self) -> None:
        with self.cv:
            while True:
                if self.active:
                    self.cv.wait()
                    continue
                now = time.monotonic()
                if self.expected is None or now >= self.expected + self.expire:
                    self.expected = None
                    return
                if now < self.expected - min(self.micro, 0.8 * self.gap) - self.guard:
                    return
                self.cv.wait(max(0.0, self.expected + self.expire - now))

    def timed(self, seconds: float) -> None:
        self.micro = max(seconds, 0.98 * self.micro)


def _xavier_linear(in_features: int, out_features: int) -> nn.Linear:
    layer = nn.Linear(in_features, out_features)
    nn.init.xavier_uniform_(layer.weight)
    nn.init.zeros_(layer.bias)
    return layer


class ResNetBlock(_TorchModule):
    """Pre-activation ResNet block with GroupNorm(4)."""

    def __init__(self, in_ch: int, ch: int, stride: int = 1) -> None:
        super().__init__()
        self.gn1 = nn.GroupNorm(4, in_ch)
        self.conv1 = nn.Conv2d(in_ch, ch, 3, stride=stride, padding=1, bias=False)
        self.gn2 = nn.GroupNorm(4, ch)
        self.conv2 = nn.Conv2d(ch, ch, 3, stride=1, padding=1, bias=False)
        self.skip: nn.Module | None = (
            nn.Conv2d(in_ch, ch, 1, stride=stride, bias=False)
            if (in_ch != ch or stride != 1)
            else None
        )

    def forward(self, features: torch.Tensor) -> torch.Tensor:
        out = self.conv1(fn.relu(self.gn1(features)))
        out = self.conv2(fn.relu(self.gn2(out)))
        residual = self.skip(features) if self.skip is not None else features
        return cast("torch.Tensor", residual + out)


class VisionEncoder(_TorchModule):
    """Pre-activation ResNet-34 over channel-stacked cameras -> 512-d tanh latent."""

    img_mean: torch.Tensor
    img_std: torch.Tensor

    def __init__(
        self,
        image_shape: tuple[int, int, int],
        stages: tuple[int, ...] = (3, 4, 6, 3),
        latent: int = 512,
    ) -> None:
        super().__init__()
        height, width, channels = image_shape
        self.n_cams = channels // 3
        mean = torch.tensor([0.485, 0.456, 0.406] * self.n_cams, dtype=torch.float32).view(
            1, channels, 1, 1
        )
        std = torch.tensor([0.229, 0.224, 0.225] * self.n_cams, dtype=torch.float32).view(
            1, channels, 1, 1
        )
        self.register_buffer("img_mean", mean)
        self.register_buffer("img_std", std)

        self.stem = nn.Conv2d(channels, 64, 7, stride=2, padding=3, bias=False)
        self.pool = nn.MaxPool2d(3, stride=2, padding=1)
        blocks: list[nn.Module] = []
        in_ch = 64
        for stage_idx, count in enumerate(stages):
            ch = 64 * (2**stage_idx)
            for block_idx in range(count):
                stride = 2 if (block_idx == 0 and stage_idx > 0) else 1
                blocks.append(ResNetBlock(in_ch, ch, stride))
                in_ch = ch
        self.blocks = nn.Sequential(*blocks)
        self.out_gn = nn.GroupNorm(4, in_ch)
        with torch.no_grad():
            dummy = torch.zeros(1, channels, height, width)
            feat = self.out_gn(self.blocks(self.pool(self.stem(dummy)))).flatten(1).shape[1]
        self.head = nn.Linear(feat, latent)
        self.head_ln = nn.LayerNorm(latent)

    def forward(self, x_nchw_01: torch.Tensor) -> torch.Tensor:
        feat = (x_nchw_01 - self.img_mean) / self.img_std
        feat = self.pool(self.stem(feat))
        feat = self.blocks(feat)
        feat = fn.relu(self.out_gn(feat)).flatten(1)
        return torch.tanh(self.head_ln(self.head(feat)))


class DenoiserBlock(_TorchModule):
    """Residual LayerNorm + SiLU MLP block."""

    def __init__(self, hidden: int) -> None:
        super().__init__()
        self.ln = nn.LayerNorm(hidden)
        self.fc1 = nn.Linear(hidden, hidden * 4)
        self.fc2 = nn.Linear(hidden * 4, hidden)

    def forward(self, hidden_state: torch.Tensor) -> torch.Tensor:
        return cast(
            "torch.Tensor", hidden_state + self.fc2(fn.silu(self.fc1(self.ln(hidden_state))))
        )


class Denoiser(_TorchModule):
    """Noise predictor ``eps(obs, noisy_chunk, step)`` with learnable Fourier time features."""

    def __init__(self, obs_dim: int, out_dim: int, hidden: int = 512, blocks: int = 3) -> None:
        super().__init__()
        self.fourier = nn.Parameter(torch.randn(64, 1) * 0.2)
        self.cond1 = _xavier_linear(128, 256)
        self.cond2 = _xavier_linear(256, 256)
        self.in_proj = _xavier_linear(out_dim + obs_dim + 256, hidden)
        self.blocks = nn.Sequential(*[DenoiserBlock(hidden) for _ in range(blocks)])
        self.out_proj = _xavier_linear(hidden, out_dim)

    def forward(
        self, obs: torch.Tensor, noisy_chunk: torch.Tensor, timestep: torch.Tensor
    ) -> torch.Tensor:
        freq = (2.0 * math.pi) * (timestep @ self.fourier.T)
        cond = self.cond2(
            fn.silu(self.cond1(torch.cat([torch.cos(freq), torch.sin(freq)], dim=-1)))
        )
        hidden_state = self.in_proj(torch.cat([noisy_chunk, obs, cond], dim=-1))
        hidden_state = self.blocks(hidden_state)
        return cast("torch.Tensor", self.out_proj(fn.silu(hidden_state)))


def random_shift_nchw(images: torch.Tensor, pad: int = 4) -> torch.Tensor:
    """DrQ augmentation: edge-pad ``(B, C, H, W)`` and crop at a random per-sample offset."""
    if pad <= 0:
        return images
    batch_size, _, height, width = images.shape
    padded = fn.pad(images, (pad, pad, pad, pad), mode="replicate")
    dev = padded.device
    oy = torch.randint(0, 2 * pad + 1, (batch_size, 1, 1), device=dev)
    ox = torch.randint(0, 2 * pad + 1, (batch_size, 1, 1), device=dev)
    iy = oy + torch.arange(height, device=dev).view(1, height, 1)
    ix = ox + torch.arange(width, device=dev).view(1, 1, width)
    b_idx = torch.arange(batch_size, device=dev).view(batch_size, 1, 1)
    return padded.permute(0, 2, 3, 1)[b_idx, iy, ix].permute(0, 3, 1, 2).contiguous()


class ColorJitter(_TorchModule):
    """Per-sample, per-camera brightness, contrast, saturation, and YIQ hue jitter."""

    gray: torch.Tensor
    yiq_t: torch.Tensor
    yiq_inv_t: torch.Tensor

    def __init__(self, strength: tuple[float, float, float, float] = JITTER_STRENGTH) -> None:
        super().__init__()
        self.strength = strength
        gray = torch.tensor([0.299, 0.587, 0.114], dtype=torch.float32)
        yiq = torch.tensor(
            [[0.299, 0.587, 0.114], [0.596, -0.274, -0.322], [0.211, -0.523, 0.312]],
            dtype=torch.float32,
        )
        self.register_buffer("gray", gray)
        self.register_buffer("yiq_t", yiq.T.contiguous())
        self.register_buffer("yiq_inv_t", torch.linalg.inv(yiq).T.contiguous())

    def forward(self, x_nhwc_01: torch.Tensor) -> torch.Tensor:
        b_s, c_s, s_s, h_s = self.strength
        batch_size, height, width, channels = x_nhwc_01.shape
        n_cams = channels // 3
        pixels = x_nhwc_01.view(batch_size, height, width, n_cams, 3)
        dev, dt = pixels.device, pixels.dtype

        def _uniform(amp: float) -> torch.Tensor:
            return torch.empty((batch_size, 1, 1, n_cams, 1), device=dev, dtype=dt).uniform_(
                1.0 - amp, 1.0 + amp
            )

        pixels = (pixels * _uniform(b_s)).clamp_(0.0, 1.0)
        mean = (pixels @ self.gray).mean(dim=(1, 2), keepdim=True).unsqueeze(-1)
        pixels = ((pixels - mean) * _uniform(c_s) + mean).clamp_(0.0, 1.0)
        luma = (pixels @ self.gray).unsqueeze(-1)
        pixels = ((pixels - luma) * _uniform(s_s) + luma).clamp_(0.0, 1.0)

        theta = torch.empty((batch_size, 1, 1, n_cams), device=dev, dtype=dt).uniform_(
            -2.0 * math.pi * h_s, 2.0 * math.pi * h_s
        )
        ct, st = torch.cos(theta), torch.sin(theta)
        yiq = pixels @ self.yiq_t
        yiq_rot = torch.stack(
            [yiq[..., 0], yiq[..., 1] * ct - yiq[..., 2] * st, yiq[..., 1] * st + yiq[..., 2] * ct],
            dim=-1,
        )
        pixels = (yiq_rot @ self.yiq_inv_t).clamp_(0.0, 1.0)
        return pixels.view(batch_size, height, width, channels)


def _snapshot_cpu(obj: Any) -> Any:
    """Recursively copy tensors in a state dict to CPU so disk writes never race with training."""
    if isinstance(obj, torch.Tensor):
        return obj.detach().to(device="cpu", copy=True)
    if isinstance(obj, dict):
        return {key: _snapshot_cpu(val) for key, val in obj.items()}
    if isinstance(obj, list):
        return [_snapshot_cpu(item) for item in obj]
    if isinstance(obj, tuple):
        return tuple(_snapshot_cpu(item) for item in obj)
    return obj


class LiveDiffusionAlgorithm:
    """Single-GPU (or CPU) online DDIM diffusion policy trainer and inference server."""

    def __init__(self, spec: dict[str, Any], norm: dict[str, Any], config: ModelConfig) -> None:
        self.spec = spec
        self.norm = norm
        self.config = config
        self.horizon = int(spec["chunk"])
        self.execute = int(spec["execute"])
        self.dim = int(spec["dim"])
        shape = spec["image_shape"]
        self.image_shape = (int(shape[0]), int(shape[1]), int(shape[2]))

        torch.manual_seed(config.seed)
        if config.device is not None:
            self.device = torch.device(config.device)
        elif torch.cuda.is_available():
            self.device = torch.device("cuda:0")
        else:
            self.device = torch.device("cpu")

        if self.device.type == "cuda":
            torch.backends.cudnn.benchmark = True
            torch.backends.cuda.matmul.allow_tf32 = True
            torch.backends.cudnn.allow_tf32 = True
            if config.precision == "auto":
                self.amp_dtype: torch.dtype | None = (
                    torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16
                )
            elif config.precision == "bf16":
                self.amp_dtype = torch.bfloat16
            elif config.precision == "fp16":
                self.amp_dtype = torch.float16
            else:
                self.amp_dtype = None
        else:
            self.amp_dtype = None

        self.encoder = VisionEncoder(self.image_shape).to(self.device)
        self.denoiser = Denoiser(512 + self.dim, self.horizon * self.dim).to(self.device)
        self.jitter = ColorJitter().to(self.device)

        if config.compile and self.device.type == "cuda":
            self.encoder_fn: Any = torch.compile(self.encoder)
            self.denoiser_fn: Any = torch.compile(self.denoiser)
        else:
            self.encoder_fn = self.encoder
            self.denoiser_fn = self.denoiser

        self.opt_enc = torch.optim.Adam(self.encoder.parameters(), lr=3e-4)
        self.opt_den = torch.optim.AdamW(self.denoiser.parameters(), lr=3e-4, weight_decay=1e-4)
        use_scaler = self.device.type == "cuda" and self.amp_dtype == torch.float16
        self.scaler = GradScaler("cuda", enabled=use_scaler)

        self.alpha_hats = torch.tensor(ALPHA_HATS, device=self.device, dtype=torch.float32)
        self.act_mean = torch.tensor(
            norm["action"]["mean"], device=self.device, dtype=torch.float32
        )
        self.act_std = torch.tensor(norm["action"]["std"], device=self.device, dtype=torch.float32)
        self.q_mean = torch.tensor(norm["qpos"]["mean"], device=self.device, dtype=torch.float32)
        self.q_std = torch.tensor(norm["qpos"]["std"], device=self.device, dtype=torch.float32)

        self.rows = ReplayBuffer(seed=config.seed + 3)
        self._episode_row_counts: list[int] = []
        self.lock = threading.Lock()
        self.gpu_lock = threading.Lock()
        self._save_lock = threading.Lock()
        self.gate = InferenceGate()
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.next_batch: Future[dict[str, NDArray[Any]] | None] | None = None
        self.updates = 0

        dev_name = torch.cuda.get_device_name(0) if self.device.type == "cuda" else "cpu"
        logger.info(
            "live diffusion ready",
            device=dev_name,
            amp=str(self.amp_dtype),
            batch=config.batch,
            micro=config.micro,
            dim=self.dim,
            image_shape=self.image_shape,
            replay_weight=config.replay_weight,
        )
        self._warmup()

    @contextmanager
    def _amp_ctx(self) -> Iterator[None]:
        if self.device.type == "cuda" and self.amp_dtype is not None:
            with autocast("cuda", dtype=self.amp_dtype):
                yield
        else:
            yield

    def _warmup(self) -> None:
        height, width, channels = self.image_shape
        zeros_qpos = np.zeros(self.dim, dtype=np.float32)
        self.infer(
            {"delay": 0, "smoothing": "poly2"},
            {
                "images": np.zeros((height, width, channels), dtype=np.uint8),
                "qpos": zeros_qpos,
                "anchor": zeros_qpos,
                "start": zeros_qpos,
                "velocity": zeros_qpos,
            },
        )
        micro = min(self.config.micro, 4) if self.device.type == "cpu" else self.config.micro
        dummy: dict[str, NDArray[Any]] = {
            "images": np.zeros((micro, height, width, channels), dtype=np.uint8),
            "qpos": np.zeros((micro, self.dim), dtype=np.float32),
            "actions": np.zeros((micro, self.horizon, self.dim), dtype=np.float32),
            "valid": np.ones((micro, self.horizon), dtype=np.float32),
        }
        with self.gpu_lock:
            self.opt_enc.zero_grad(set_to_none=True)
            self.opt_den.zero_grad(set_to_none=True)
            loss = self._micro_loss(dummy)
            loss.backward()  # type: ignore[no-untyped-call]
            self.opt_enc.zero_grad(set_to_none=True)
            self.opt_den.zero_grad(set_to_none=True)
            if self.device.type == "cuda":
                torch.cuda.synchronize()

    def _micro_loss(self, shard: dict[str, NDArray[Any]]) -> torch.Tensor:
        imgs = (
            torch.from_numpy(shard["images"]).to(self.device, non_blocking=True).float().div_(255.0)
        )
        qpos = torch.from_numpy(shard["qpos"]).to(self.device, non_blocking=True)
        actions = torch.from_numpy(shard["actions"]).to(self.device, non_blocking=True)
        valid = torch.from_numpy(shard["valid"]).to(self.device, non_blocking=True).unsqueeze(-1)
        batch_size = actions.shape[0]
        t_idx = torch.randint(0, DIFFUSION_STEPS, (batch_size,), device=self.device)
        noise = torch.randn_like(actions)
        ah = self.alpha_hats[t_idx].view(batch_size, 1, 1)
        noisy = torch.sqrt(ah) * actions + torch.sqrt(1.0 - ah) * noise

        imgs_nchw = random_shift_nchw(
            self.jitter(imgs).permute(0, 3, 1, 2), pad=self.config.drq_pad
        )
        with self._amp_ctx():
            latent = self.encoder_fn(imgs_nchw)
            obs = torch.cat([latent, qpos], dim=-1)
            pred = self.denoiser_fn(
                obs, noisy.reshape(batch_size, self.horizon * self.dim), t_idx.unsqueeze(-1).float()
            ).reshape(batch_size, self.horizon, self.dim)
        sq = (pred.float() - noise.float()) ** 2 * valid
        denom = (valid.sum(dim=(1, 2)) * self.dim).clamp_min(1.0)
        return cast("torch.Tensor", (sq.sum(dim=(1, 2)) / denom * (self.horizon * self.dim)).mean())

    def add_episode(self, ep: dict[str, Any]) -> int:
        """Add human/replay (and optional IWR/Sirius masked policy) rows from a successful episode."""
        if ep["attrs"].get("outcome") != "success":
            with self.lock:
                self._episode_row_counts.append(0)
            return 0

        has_human = bool(np.any(ep["human"]))
        if not has_human and not self.config.include_policy:
            with self.lock:
                self._episode_row_counts.append(0)
            return 0

        is_replay = int(ep["attrs"].get("replay_of", -1)) >= 0
        base_reps = max(1, int(self.config.replay_weight)) if is_replay else 1
        human_reps = (
            base_reps * max(1, int(self.config.human_weight))
            if self.config.include_policy
            else base_reps
        )

        h_rows = bc_rows(ep, self.norm, self.horizon) if has_human else None
        p_rows: dict[str, NDArray[Any]] | None = None
        if self.config.include_policy and "source" in ep:
            rate = float(self.spec.get("rate", 20.0))
            mask_ticks = round(max(0.0, float(self.config.policy_mask_s)) * rate)
            p_rows = policy_rows(ep, self.norm, self.horizon, pre_takeover_ticks=mask_ticks)

        added = 0
        with self.lock:
            if h_rows is not None and len(h_rows["qpos"]) > 0:
                for _ in range(human_reps):
                    self.rows.add(h_rows)
                added += len(h_rows["qpos"]) * human_reps
            if p_rows is not None and len(p_rows["qpos"]) > 0:
                self.rows.add(p_rows)
                added += len(p_rows["qpos"])
            self._episode_row_counts.append(added)
        return added

    def pop_last_episode(self) -> int:
        """Remove the rows contributed by the most recently added episode."""
        with self.lock:
            if not self._episode_row_counts:
                return 0
            removed = self._episode_row_counts.pop()
            self.rows.pop(removed)
            self.next_batch = None
            return removed

    @torch.inference_mode()
    def infer(
        self, header: dict[str, Any], arrays: dict[str, NDArray[Any]]
    ) -> tuple[NDArray[np.float32], dict[str, Any]]:
        """Sample ``K`` DDIM chunks, align tracking lag, smooth, and pick the smoothest valid one."""
        received = time.monotonic()
        k_samples = self.config.candidates
        with self.gate.inference():
            with self.gpu_lock:
                self.encoder.eval()
                self.denoiser.eval()
                img = torch.from_numpy(arrays["images"]).to(self.device).float().div_(255.0)
                img = img.unsqueeze(0).permute(0, 3, 1, 2).contiguous()
                qpos = torch.from_numpy(arrays["qpos"]).to(self.device).float()
                q_norm = ((qpos - self.q_mean) / self.q_std).unsqueeze(0)
                with self._amp_ctx():
                    latent = self.encoder_fn(img)
                    obs = torch.cat([latent, q_norm], dim=-1).repeat(k_samples, 1)
                    sample = torch.randn(
                        (k_samples, self.horizon, self.dim), device=self.device, dtype=torch.float32
                    )
                    for ti in range(DIFFUSION_STEPS - 1, -1, -1):
                        t_vec = torch.full(
                            (k_samples, 1), float(ti), device=self.device, dtype=torch.float32
                        )
                        eps = (
                            self.denoiser_fn(
                                obs, sample.reshape(k_samples, self.horizon * self.dim), t_vec
                            )
                            .float()
                            .reshape(k_samples, self.horizon, self.dim)
                        )
                        ah_t = self.alpha_hats[ti]
                        x0 = ((sample - torch.sqrt(1.0 - ah_t) * eps) / torch.sqrt(ah_t)).clamp(
                            -X0_CLIP, X0_CLIP
                        )
                        eps_adj = (sample - torch.sqrt(ah_t) * x0) / torch.sqrt(1.0 - ah_t)
                        if ti > 0:
                            prev = self.alpha_hats[ti - 1]
                            sigma = torch.sqrt((1.0 - prev) / (1.0 - ah_t)) * torch.sqrt(
                                1.0 - ah_t / prev
                            )
                            dir_coeff = torch.sqrt((1.0 - prev - sigma**2).clamp_min(0.0))
                            sample = (
                                torch.sqrt(prev) * x0
                                + dir_coeff * eps_adj
                                + sigma * torch.randn_like(sample)
                            )
                        else:
                            sample = x0
                raw_np = (
                    (sample * self.act_std + self.act_mean)
                    .detach()
                    .cpu()
                    .numpy()
                    .astype(np.float64)
                )
                self.encoder.train()
                self.denoiser.train()

        delay = int(header["delay"])
        rate = float(self.spec["rate"])
        self.gate.expect(received, delay, self.execute, rate)

        chunk = raw_np[:, delay : delay + self.execute, :]
        smoothing = cast("SmoothingKind", header.get("smoothing", "poly2"))
        smoothed = smooth_chunks(
            chunk,
            np.asarray(arrays["anchor"], dtype=np.float64),
            np.asarray(arrays["velocity"], dtype=np.float64),
            smoothing,
            rate,
        )
        actions, ratio = pick_candidate(
            smoothed,
            np.asarray(arrays["start"], dtype=np.float64),
            np.asarray(arrays["velocity"], dtype=np.float64),
            np.asarray(self.spec["bounds"], dtype=np.float64),
            np.asarray(self.spec["step"], dtype=np.float64),
            rate,
            np.asarray(self.spec["accel_limits"], dtype=np.float64),
        )
        return actions.astype(np.float32), {"accel_ratio": ratio, "updates": self.updates}

    def sample_batch(self) -> dict[str, NDArray[Any]] | None:
        with self.lock:
            if len(self.rows) < self.config.min_rows:
                return None
            return self.rows.sample(self.config.batch)

    def train_block(
        self,
        updates: int | None = None,
        *,
        stop_event: threading.Event | None = None,
    ) -> dict[str, float | int] | None:
        """Run ``updates`` optimizer steps, returning throughput and loss metrics."""
        if len(self.rows) < self.config.min_rows:
            return None
        n_updates = self.config.updates if updates is None else updates
        start = time.perf_counter()
        losses: list[float] = []
        for _ in range(n_updates):
            if stop_event is not None and stop_event.is_set():
                break
            batch = (self.next_batch or self.pool.submit(self.sample_batch)).result()
            if batch is None:
                self.next_batch = None
                return None
            if stop_event is not None and stop_event.is_set():
                self.next_batch = None
                break
            self.next_batch = self.pool.submit(self.sample_batch)
            step_loss = self.step(batch, stop_event=stop_event)
            if step_loss is None:
                break
            losses.append(step_loss)
        if not losses:
            return None
        elapsed = max(time.perf_counter() - start, 1e-6)
        return {
            "loss": float(np.mean(losses)),
            "updates": self.updates,
            "rows": len(self.rows),
            "samples_per_s": float(len(losses) * self.config.batch / elapsed),
        }

    def step(
        self,
        batch: dict[str, NDArray[Any]],
        *,
        stop_event: threading.Event | None = None,
    ) -> float | None:
        total_samples = len(next(iter(batch.values())))
        micro = min(self.config.micro, total_samples)
        with self.gpu_lock:
            self.opt_enc.zero_grad(set_to_none=True)
            self.opt_den.zero_grad(set_to_none=True)

        weighted_loss = 0.0
        for offset in range(0, total_samples, micro):
            if stop_event is not None and stop_event.is_set():
                return None
            self.gate.wait()
            if stop_event is not None and stop_event.is_set():
                return None
            shard_end = min(offset + micro, total_samples)
            shard = {key: arr[offset:shard_end] for key, arr in batch.items()}
            weight = float(shard_end - offset) / float(total_samples)
            t0 = time.perf_counter()
            with self.gpu_lock:
                self.encoder.train()
                self.denoiser.train()
                loss = self._micro_loss(shard)
                self.scaler.scale(loss * weight).backward()  # type: ignore[no-untyped-call]
                if self.device.type == "cuda":
                    torch.cuda.synchronize()
                weighted_loss += float(loss.detach().item()) * weight
            self.gate.timed(time.perf_counter() - t0)

        if stop_event is not None and stop_event.is_set():
            return None
        self.gate.wait()
        if stop_event is not None and stop_event.is_set():
            return None
        with self.gpu_lock:
            self.scaler.step(self.opt_enc)
            self.scaler.step(self.opt_den)
            self.scaler.update()
            if self.device.type == "cuda":
                torch.cuda.synchronize()
            self.updates += 1
        return weighted_loss

    def save_checkpoint(self, run_dir: Path) -> Path:
        """Atomically save encoder, denoiser, optimizers, and update counter to ``checkpoint.pt``."""
        with self._save_lock:
            with self.gpu_lock:
                if self.device.type == "cuda":
                    torch.cuda.synchronize()
                payload = _snapshot_cpu(
                    {
                        "encoder": self.encoder.state_dict(),
                        "denoiser": self.denoiser.state_dict(),
                        "opt_enc": self.opt_enc.state_dict(),
                        "opt_den": self.opt_den.state_dict(),
                        "updates": int(self.updates),
                    }
                )
            ckpt_path = run_dir / "checkpoint.pt"
            tmp = run_dir / "checkpoint.pt.tmp"
            torch.save(payload, tmp)
            os.replace(tmp, ckpt_path)
            return ckpt_path

    def load_checkpoint(self, checkpoint_path: Path, *, weights_only_init: bool = False) -> bool:
        """Load a full checkpoint (resume) or encoder+denoiser weights only (fine-tuning)."""
        if not checkpoint_path.exists():
            return False
        data = torch.load(checkpoint_path, map_location=self.device, weights_only=True)
        if not isinstance(data, dict):
            raise ValueError(f"invalid checkpoint payload in {checkpoint_path}")
        with self.gpu_lock:
            self.encoder.load_state_dict(data["encoder"])
            self.denoiser.load_state_dict(data["denoiser"])
            if not weights_only_init:
                if "opt_enc" in data:
                    self.opt_enc.load_state_dict(data["opt_enc"])
                if "opt_den" in data:
                    self.opt_den.load_state_dict(data["opt_den"])
                self.updates = int(data.get("updates", 0))
            else:
                self.updates = 0
        return True

    def close(self) -> None:
        self.pool.shutdown(wait=True)
