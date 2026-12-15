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

"""ResNet-34 + MLP DDIM diffusion policy model implementing ``OnlineModelSpec``."""

from __future__ import annotations

from collections.abc import Mapping
import math
from typing import Any, cast

import numpy as np
from numpy.typing import NDArray
import torch
import torch.nn as nn
from torch.nn import Module as _TorchModule
import torch.nn.functional as fn

DIFFUSION_STEPS = 10
X0_CLIP = 8.0
JITTER_STRENGTH = (0.2, 0.2, 0.2, 0.02)


def vp_betas(steps: int = DIFFUSION_STEPS) -> NDArray[np.float32]:
    """Variance-preserving continuous-time beta schedule."""
    step_idx = np.arange(1, steps + 1, dtype=np.float64)
    return (
        1.0 - np.exp(-0.1 / steps - 0.5 * (10.0 - 0.1) * (2.0 * step_idx - 1.0) / (steps**2))
    ).astype(np.float32)


BETAS = vp_betas()
ALPHA_HATS = np.cumprod(1.0 - BETAS).astype(np.float32)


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
    """Noise predictor ``eps(obs, noisy_chunk, timestep)`` with learnable Fourier time features."""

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


class LiveDiffusionModel(_TorchModule):
    """Stanford Live Imitation ResNet-34 + DDIM MLP model implementing ``OnlineModelSpec``."""

    alpha_hats: torch.Tensor

    def __init__(
        self,
        image_shape: tuple[int, int, int],
        dim: int,
        horizon: int,
        *,
        drq_pad: int = 0,
        compile_model: bool = False,
    ) -> None:
        super().__init__()
        self.image_shape = image_shape
        self.dim = dim
        self.horizon = horizon
        self.drq_pad = drq_pad
        self.compile_model = compile_model

        self.encoder = VisionEncoder(image_shape)
        self.denoiser = Denoiser(512 + dim, horizon * dim)
        self.jitter = ColorJitter()
        self.register_buffer("alpha_hats", torch.tensor(ALPHA_HATS, dtype=torch.float32))
        self.encoder_fn: Any = self.encoder
        self.denoiser_fn: Any = self.denoiser

    def prepare_device(self, device: torch.device) -> None:
        """Move buffers/modules to ``device`` and optionally apply ``torch.compile``."""
        self.to(device)
        if self.compile_model and device.type == "cuda":
            self.encoder_fn = torch.compile(self.encoder)
            self.denoiser_fn = torch.compile(self.denoiser)
        else:
            self.encoder_fn = self.encoder
            self.denoiser_fn = self.denoiser

    def make_optimizers(self) -> dict[str, torch.optim.Optimizer]:
        """Separate Adam (encoder) and AdamW (denoiser) matching Stanford Live Imitation."""
        return {
            "opt_enc": torch.optim.Adam(self.encoder.parameters(), lr=3e-4),
            "opt_den": torch.optim.AdamW(self.denoiser.parameters(), lr=3e-4, weight_decay=1e-4),
        }

    def clone_for_inference(self, device: torch.device) -> LiveDiffusionModel:
        """Build a dedicated inference replica on ``device`` synced from trainable weights."""
        replica = LiveDiffusionModel(
            self.image_shape,
            self.dim,
            self.horizon,
            drq_pad=0,
            compile_model=self.compile_model,
        )
        cpu_state = {
            group: {name: tensor.detach().to("cpu", copy=True) for name, tensor in sub.items()}
            for group, sub in self.trainable_state_dict().items()
        }
        replica.load_trainable_state_dict(cpu_state)
        replica.prepare_device(device)
        replica.eval()
        return replica

    def predict_chunks(
        self, images_nchw_01: torch.Tensor, qpos_norm: torch.Tensor, candidates: int
    ) -> torch.Tensor:
        """Sample ``(candidates, horizon, dim)`` normalized action chunks via 10-step DDIM."""
        dev = images_nchw_01.device
        latent = self.encoder_fn(images_nchw_01)
        obs = torch.cat([latent, qpos_norm], dim=-1).repeat(candidates, 1)
        sample = torch.randn((candidates, self.horizon, self.dim), device=dev, dtype=torch.float32)
        for ti in range(DIFFUSION_STEPS - 1, -1, -1):
            t_vec = torch.full((candidates, 1), float(ti), device=dev, dtype=torch.float32)
            eps = (
                self.denoiser_fn(obs, sample.reshape(candidates, self.horizon * self.dim), t_vec)
                .float()
                .reshape(candidates, self.horizon, self.dim)
            )
            ah_t = self.alpha_hats[ti]
            x0 = ((sample - torch.sqrt(1.0 - ah_t) * eps) / torch.sqrt(ah_t)).clamp(
                -X0_CLIP, X0_CLIP
            )
            eps_adj = (sample - torch.sqrt(ah_t) * x0) / torch.sqrt(1.0 - ah_t)
            if ti > 0:
                prev = self.alpha_hats[ti - 1]
                sigma = torch.sqrt((1.0 - prev) / (1.0 - ah_t)) * torch.sqrt(1.0 - ah_t / prev)
                dir_coeff = torch.sqrt((1.0 - prev - sigma**2).clamp_min(0.0))
                sample = (
                    torch.sqrt(prev) * x0 + dir_coeff * eps_adj + sigma * torch.randn_like(sample)
                )
            else:
                sample = x0
        return sample

    def loss(
        self,
        images_nhwc_01: torch.Tensor,
        qpos_norm: torch.Tensor,
        actions_norm: torch.Tensor,
        valid: torch.Tensor,
    ) -> torch.Tensor:
        """Compute masked DDIM noise-prediction MSE on one microbatch."""
        dev = actions_norm.device
        batch_size = actions_norm.shape[0]
        t_idx = torch.randint(0, DIFFUSION_STEPS, (batch_size,), device=dev)
        noise = torch.randn_like(actions_norm)
        ah = self.alpha_hats[t_idx].view(batch_size, 1, 1)
        noisy = torch.sqrt(ah) * actions_norm + torch.sqrt(1.0 - ah) * noise

        imgs_nchw = random_shift_nchw(
            self.jitter(images_nhwc_01).permute(0, 3, 1, 2), pad=self.drq_pad
        )
        latent = self.encoder_fn(imgs_nchw)
        obs = torch.cat([latent, qpos_norm], dim=-1)
        pred = self.denoiser_fn(
            obs, noisy.reshape(batch_size, self.horizon * self.dim), t_idx.unsqueeze(-1).float()
        ).reshape(batch_size, self.horizon, self.dim)
        sq = (pred.float() - noise.float()) ** 2 * valid
        denom = (valid.sum(dim=(1, 2)) * self.dim).clamp_min(1.0)
        return cast("torch.Tensor", (sq.sum(dim=(1, 2)) / denom * (self.horizon * self.dim)).mean())

    def trainable_state_dict(self) -> dict[str, Any]:
        """Return state dicts for trainable weights (compatible with v1 checkpoints)."""
        return {
            "encoder": self.encoder.state_dict(),
            "denoiser": self.denoiser.state_dict(),
        }

    def load_trainable_state_dict(self, state: Mapping[str, Any]) -> None:
        """Load encoder and denoiser weights from a checkpoint or training replica."""
        self.encoder.load_state_dict(state["encoder"])
        self.denoiser.load_state_dict(state["denoiser"])
