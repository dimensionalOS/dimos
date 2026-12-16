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

"""Zero-initialized tiny residual action head on top of any frozen base policy or planner."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
import copy
from typing import Any, cast

import torch
import torch.nn as nn
from torch.nn import Module as _TorchModule
import torch.nn.functional as fn

BasePolicyFn = Callable[[torch.Tensor, torch.Tensor], torch.Tensor]


def _clone_base_module_via_cpu(base_mod: nn.Module) -> nn.Module:
    """Deep-copy an ``nn.Module`` base on CPU so split-GPU startup keeps peak GPU VRAM at 1x."""
    orig_device: torch.device | None = None
    for tensor in (*base_mod.parameters(), *base_mod.buffers()):
        if tensor.device.type != "cpu":
            orig_device = tensor.device
            break
    if orig_device is None:
        base_copy = copy.deepcopy(base_mod)
        base_copy.eval()
        return base_copy
    base_mod.to("cpu")
    try:
        base_copy = copy.deepcopy(base_mod)
    finally:
        base_mod.to(orig_device)
        base_mod.eval()
    base_copy.eval()
    return base_copy


class _ResidualImageStem(_TorchModule):
    """Lightweight 4-layer conv stem mapping ``(B, C, H, W)`` images to a compact embedding."""

    def __init__(self, in_channels: int, embed_dim: int = 128) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Conv2d(in_channels, 32, kernel_size=5, stride=2, padding=2),
            nn.SiLU(),
            nn.Conv2d(32, 64, kernel_size=3, stride=2, padding=1),
            nn.SiLU(),
            nn.Conv2d(64, embed_dim, kernel_size=3, stride=2, padding=1),
            nn.SiLU(),
            nn.AdaptiveAvgPool2d(1),
            nn.Flatten(1),
        )

    def forward(self, images: torch.Tensor) -> torch.Tensor:
        return cast("torch.Tensor", self.net(images))


class FrozenBaseResidualModel(_TorchModule):
    """Frozen base policy (VLA / LeRobot / planner) + tiny zero-init online residual head.

    Output is ``a = a_base(obs) + residual_scale * delta_a(obs)`` where the final layer
    of ``delta_a`` starts at exact zero so the policy begins identical to the frozen base.
    Only the small residual head is included in ``trainable_state_dict()`` and optimizers,
    preventing catastrophic forgetting and keeping GPU-to-GPU weight syncs to a few MB.
    """

    _qpos_to_act_scale: torch.Tensor
    _qpos_to_act_shift: torch.Tensor

    def __init__(
        self,
        image_shape: tuple[int, int, int],
        dim: int,
        horizon: int,
        *,
        base_fn: BasePolicyFn | None = None,
        hidden: int = 256,
        embed_dim: int = 128,
        residual_scale: float = 1.0,
        lr: float = 3e-4,
        norm: Mapping[str, Any] | None = None,
    ) -> None:
        super().__init__()
        self.image_shape = image_shape
        self.dim = dim
        self.horizon = horizon
        self.hidden = hidden
        self.embed_dim = embed_dim
        self.residual_scale = residual_scale
        self.lr = lr
        self._base_fn = base_fn
        if isinstance(self._base_fn, nn.Module):
            self._base_fn.eval()
        self.register_buffer("_qpos_to_act_scale", torch.ones(dim, dtype=torch.float32))
        self.register_buffer("_qpos_to_act_shift", torch.zeros(dim, dtype=torch.float32))
        if norm is not None:
            self.set_norm(norm)

        _, _, channels = image_shape
        self.residual_stem = _ResidualImageStem(channels, embed_dim=embed_dim)
        self.residual_head = nn.Sequential(
            nn.Linear(embed_dim + dim, hidden),
            nn.LayerNorm(hidden),
            nn.SiLU(),
            nn.Linear(hidden, hidden),
            nn.LayerNorm(hidden),
            nn.SiLU(),
            nn.Linear(hidden, horizon * dim),
        )
        out_layer = cast("nn.Linear", self.residual_head[-1])
        nn.init.zeros_(out_layer.weight)
        nn.init.zeros_(out_layer.bias)

    def _set_qpos_to_act(
        self,
        scale: torch.Tensor | Sequence[float],
        shift: torch.Tensor | Sequence[float],
    ) -> None:
        scale_t = torch.as_tensor(
            scale,
            device=self._qpos_to_act_scale.device,
            dtype=self._qpos_to_act_scale.dtype,
        )
        shift_t = torch.as_tensor(
            shift,
            device=self._qpos_to_act_shift.device,
            dtype=self._qpos_to_act_shift.dtype,
        )
        if scale_t.shape != (self.dim,) or shift_t.shape != (self.dim,):
            raise ValueError(
                f"expected qpos_to_act buffers of shape ({self.dim},), "
                f"got {tuple(scale_t.shape)} and {tuple(shift_t.shape)}"
            )
        self._qpos_to_act_scale.copy_(scale_t)
        self._qpos_to_act_shift.copy_(shift_t)

    def set_norm(self, norm: Mapping[str, Any]) -> None:
        """Align the hold-``qpos`` fallback with dataset ``qpos`` and ``action`` stats."""
        qpos_stats = norm.get("qpos")
        action_stats = norm.get("action")
        if not isinstance(qpos_stats, Mapping) or not isinstance(action_stats, Mapping):
            return
        q_mean = torch.as_tensor(qpos_stats["mean"], dtype=torch.float64)
        q_std = torch.as_tensor(qpos_stats["std"], dtype=torch.float64)
        act_mean = torch.as_tensor(action_stats["mean"], dtype=torch.float64)
        act_std = torch.as_tensor(action_stats["std"], dtype=torch.float64)
        self._set_qpos_to_act(q_std / act_std, (q_mean - act_mean) / act_std)

    def _base_actions(self, images_nchw_01: torch.Tensor, qpos_norm: torch.Tensor) -> torch.Tensor:
        if self._base_fn is None:
            scale = self._qpos_to_act_scale.to(device=qpos_norm.device, dtype=qpos_norm.dtype)
            shift = self._qpos_to_act_shift.to(device=qpos_norm.device, dtype=qpos_norm.dtype)
            base_qpos = qpos_norm * scale + shift
            return base_qpos.unsqueeze(1).expand(-1, self.horizon, -1)
        with torch.no_grad():
            return self._base_fn(images_nchw_01, qpos_norm).detach()

    def _delta(self, images_nchw_01: torch.Tensor, qpos_norm: torch.Tensor) -> torch.Tensor:
        embed = self.residual_stem(images_nchw_01)
        raw = self.residual_head(torch.cat([embed, qpos_norm], dim=-1))
        return cast(
            "torch.Tensor",
            self.residual_scale * raw.reshape(-1, self.horizon, self.dim),
        )

    def prepare_device(self, device: torch.device) -> None:
        self.to(device)

    def train(self, mode: bool = True) -> FrozenBaseResidualModel:
        super().train(mode)
        if isinstance(self._base_fn, nn.Module):
            self._base_fn.eval()
        return self

    def make_optimizers(self) -> dict[str, torch.optim.Optimizer]:
        params = [*self.residual_stem.parameters(), *self.residual_head.parameters()]
        return {"opt_residual": torch.optim.AdamW(params, lr=self.lr, weight_decay=1e-4)}

    def clone_for_inference(self, device: torch.device) -> FrozenBaseResidualModel:
        base_fn: BasePolicyFn | None = (
            cast("BasePolicyFn", _clone_base_module_via_cpu(self._base_fn))
            if isinstance(self._base_fn, nn.Module)
            else self._base_fn
        )
        replica = FrozenBaseResidualModel(
            self.image_shape,
            self.dim,
            self.horizon,
            base_fn=base_fn,
            hidden=self.hidden,
            embed_dim=self.embed_dim,
            residual_scale=self.residual_scale,
            lr=self.lr,
        )
        cpu_state = {
            group: {
                name: val.detach().to("cpu", copy=True) if isinstance(val, torch.Tensor) else val
                for name, val in sub.items()
            }
            for group, sub in self.trainable_state_dict().items()
        }
        replica.load_trainable_state_dict(cpu_state)
        replica.prepare_device(device)
        replica.eval()
        return replica

    def predict_chunks(
        self, images_nchw_01: torch.Tensor, qpos_norm: torch.Tensor, candidates: int
    ) -> torch.Tensor:
        """Predict ``(candidates, horizon, dim)`` corrected chunks ``a_base + delta_a``."""
        base = self._base_actions(images_nchw_01, qpos_norm)
        pred = base + self._delta(images_nchw_01, qpos_norm)
        return pred.repeat(candidates, 1, 1)

    def loss(
        self,
        images_nhwc_01: torch.Tensor,
        qpos_norm: torch.Tensor,
        actions_norm: torch.Tensor,
        valid: torch.Tensor,
    ) -> torch.Tensor:
        """Masked Huber/MSE regression loss on the residual target ``actions - a_base``."""
        images_nchw = images_nhwc_01.permute(0, 3, 1, 2).contiguous()
        base = self._base_actions(images_nchw, qpos_norm)
        pred = base + self._delta(images_nchw, qpos_norm)
        sq = fn.mse_loss(pred.float(), actions_norm.float(), reduction="none") * valid
        denom = (valid.sum(dim=(1, 2)) * self.dim).clamp_min(1.0)
        return (sq.sum(dim=(1, 2)) / denom * (self.horizon * self.dim)).mean()

    def trainable_state_dict(self) -> dict[str, Any]:
        """Return ONLY the tiny residual weights (frozen base policy is excluded)."""
        return {
            "residual_stem": self.residual_stem.state_dict(),
            "residual_head": self.residual_head.state_dict(),
            "qpos_to_act": {
                "scale": self._qpos_to_act_scale.detach().cpu().tolist(),
                "shift": self._qpos_to_act_shift.detach().cpu().tolist(),
            },
        }

    def load_trainable_state_dict(self, state: Mapping[str, Any]) -> None:
        self.residual_stem.load_state_dict(state["residual_stem"])
        self.residual_head.load_state_dict(state["residual_head"])
        qpos_to_act = state.get("qpos_to_act")
        if isinstance(qpos_to_act, Mapping):
            scale = qpos_to_act.get("scale")
            shift = qpos_to_act.get("shift")
            if scale is not None and shift is not None:
                self._set_qpos_to_act(scale, shift)
