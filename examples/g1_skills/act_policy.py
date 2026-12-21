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

"""10 Hz multi-camera Action Chunking Transformer (ACT) visuomotor policy for G1 skills.

Consumes strictly deployable onboard observations:
  - Head RGB-D (RGB + normalized metric depth + valid-return mask)
  - Left & right Dex1 wrist RGB cameras (full color)
  - 44D proprioception (grips, wrist 6D orientation, openings, finger shafts/efforts,
    waist/arm joint angles, pelvis IMU gravity vector)
  - 14D semantic goal conditioning (verb, active hand, bottle family, tote slot)

Emits 10 Hz continuous ``SkillAction`` chunks directly into ``SkillChunkExecutor`` with
optional temporal ensembling and zero access to simulator privileged state.
"""

from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass, replace
import math
from pathlib import Path
from typing import Any, Literal

import numpy as np
import torch
from torch import Tensor, nn
from torch.nn import functional as nnf
from torchvision.models import ResNet18_Weights, resnet18

from dimos.robot.unitree.g1.skill_control import (
    SkillAction,
    SkillGoal,
    SkillProprioception,
    SkillSensorPacket,
)
from examples.g1_skills.visuomotor_codec import (
    CONTINUOUS_ACTION_DIM,
    DEFAULT_IMAGE_SIZE,
    GOAL_DIM,
    PROPRIO_DIM,
    NormalizerStats,
    depth_mm_to_channels,
    encode_observation,
    vec_to_action,
)

BackboneType = Literal["resnet18", "conv_tiny"]

# ImageNet statistics applied strictly to RGB channels (not depth/mask).
_IMAGENET_MEAN = (0.485, 0.456, 0.406)
_IMAGENET_STD = (0.229, 0.224, 0.225)


@dataclass(frozen=True)
class ACTConfig:
    """Architecture and chunking hyperparameters for multi-camera G1 ACT."""

    skill: str = "pick"
    backbone: BackboneType = "resnet18"
    pretrained: bool = False
    image_size: tuple[int, int] = DEFAULT_IMAGE_SIZE
    chunk_size: int = 16
    d_model: int = 256
    nhead: int = 8
    num_encoder_layers: int = 4
    num_decoder_layers: int = 6
    num_cvae_layers: int = 4
    dim_feedforward: int = 1024
    latent_dim: int = 32
    dropout: float = 0.1
    kl_weight: float = 1.0
    done_loss_weight: float = 0.25
    done_pos_weight: float = 3.0
    emit_yaw: bool = True
    proprio_history_steps: int = 1
    proprio_history_stride: int = 2
    head_stride: int = 16

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["image_size"] = list(self.image_size)
        return d

    @classmethod
    def from_dict(cls, payload: dict[str, Any]) -> ACTConfig:
        data = dict(payload)
        if "image_size" in data:
            data["image_size"] = (int(data["image_size"][0]), int(data["image_size"][1]))
        return cls(**data)


def _sinusoidal_pos_embed_1d(length: int, d_model: int, device: torch.device) -> Tensor:
    pos = torch.arange(length, device=device, dtype=torch.float32).unsqueeze(1)
    div = torch.exp(
        torch.arange(0, d_model, 2, device=device, dtype=torch.float32)
        * (-math.log(10000.0) / d_model)
    )
    pe = torch.zeros(length, d_model, device=device, dtype=torch.float32)
    pe[:, 0::2] = torch.sin(pos * div)
    pe[:, 1::2] = torch.cos(pos * div)
    return pe


def _sinusoidal_pos_embed_2d(height: int, width: int, d_model: int, device: torch.device) -> Tensor:
    if d_model % 4 != 0:
        raise ValueError(f"2D sinusoidal pos embed requires d_model % 4 == 0, got {d_model}")
    half = d_model // 2
    pe_y = _sinusoidal_pos_embed_1d(height, half, device)  # (H, D/2)
    pe_x = _sinusoidal_pos_embed_1d(width, half, device)  # (W, D/2)
    grid_y = pe_y[:, None, :].expand(height, width, half)
    grid_x = pe_x[None, :, :].expand(height, width, half)
    return torch.cat([grid_y, grid_x], dim=-1).reshape(height * width, d_model)


class _SpatialConvBackbone(nn.Module):
    """Lightweight GroupNorm+SiLU CNN encoder mapping (C, 120, 160) -> (out_dim, 8, 10)."""

    def __init__(self, in_channels: int, out_dim: int) -> None:
        super().__init__()
        c1 = max(32, out_dim // 4)
        c2 = max(64, out_dim // 2)
        self.net = nn.Sequential(
            nn.Conv2d(in_channels, c1, kernel_size=5, stride=2, padding=2, bias=False),
            nn.GroupNorm(8, c1),
            nn.SiLU(inplace=True),
            nn.Conv2d(c1, c2, kernel_size=3, stride=2, padding=1, bias=False),
            nn.GroupNorm(8, c2),
            nn.SiLU(inplace=True),
            nn.Conv2d(c2, out_dim, kernel_size=3, stride=2, padding=1, bias=False),
            nn.GroupNorm(16, out_dim),
            nn.SiLU(inplace=True),
            nn.Conv2d(out_dim, out_dim, kernel_size=3, stride=2, padding=1, bias=False),
            nn.GroupNorm(16, out_dim),
            nn.SiLU(inplace=True),
        )
        self.out_channels = out_dim

    def forward(self, x: Tensor) -> Tensor:
        return self.net(x)


class _ResNet18Stride16Backbone(nn.Module):
    """ResNet-18 truncated at stride-16 (layer3 -> 256 ch, or dilated layer4 -> 512 ch).

    Preserves 10x8 spatial resolution on 160x120 inputs so millimeter bottle, finger,
    and tote-slot geometry remains sharp for Transformer cross-attention.
    """

    def __init__(self, in_channels: int, *, pretrained: bool = False, stride: int = 16) -> None:
        super().__init__()
        if stride not in (8, 16):
            raise ValueError(f"ResNet-18 backbone stride must be 8 or 16, got {stride}")
        weights = ResNet18_Weights.IMAGENET1K_V1 if pretrained else None
        base = resnet18(weights=weights)
        if in_channels != 3:
            old_conv = base.conv1
            new_conv = nn.Conv2d(
                in_channels,
                old_conv.out_channels,
                kernel_size=old_conv.kernel_size,
                stride=old_conv.stride,
                padding=old_conv.padding,
                bias=False,
            )
            with torch.no_grad():
                new_conv.weight[:, :3].copy_(old_conv.weight)
                if in_channels > 3:
                    # Initialize extra depth/mask channels gently to preserve RGB pretraining.
                    nn.init.kaiming_normal_(
                        new_conv.weight[:, 3:], mode="fan_out", nonlinearity="relu"
                    )
                    new_conv.weight[:, 3:] *= 0.25
            base.conv1 = new_conv

        # Preserve stride-16 (or stride-8) spatial grids through layer4 without adding params.
        if stride == 8:
            base.layer3[0].conv1.stride = (1, 1)
            if base.layer3[0].downsample is not None:
                down_conv3 = base.layer3[0].downsample[0]
                if isinstance(down_conv3, nn.Conv2d):
                    down_conv3.stride = (1, 1)
        base.layer4[0].conv1.stride = (1, 1)
        if base.layer4[0].downsample is not None:
            down_conv = base.layer4[0].downsample[0]
            if isinstance(down_conv, nn.Conv2d):
                down_conv.stride = (1, 1)

        self.stem = nn.Sequential(base.conv1, base.bn1, base.relu, base.maxpool)
        self.layer1 = base.layer1
        self.layer2 = base.layer2
        self.layer3 = base.layer3
        self.layer4 = base.layer4
        self.out_channels = 512

    def forward(self, x: Tensor) -> Tensor:
        x = self.stem(x)
        x = self.layer1(x)
        x = self.layer2(x)
        x = self.layer3(x)
        return self.layer4(x)


def _make_backbone(
    backbone: BackboneType,
    in_channels: int,
    d_model: int,
    pretrained: bool,
    *,
    stride: int = 16,
) -> nn.Module:
    if backbone == "resnet18":
        return _ResNet18Stride16Backbone(in_channels, pretrained=pretrained, stride=stride)
    if backbone == "conv_tiny":
        return _SpatialConvBackbone(in_channels, d_model)
    raise ValueError(f"Unsupported backbone: {backbone}")


class MultiCameraACT(nn.Module):
    """CVAE Action Chunking Transformer operating on head RGB-D + bilateral wrist RGB."""

    def __init__(self, config: ACTConfig) -> None:
        super().__init__()
        self.config = config
        d = config.d_model

        self.register_buffer(
            "rgb_mean", torch.tensor(_IMAGENET_MEAN, dtype=torch.float32).view(1, 3, 1, 1)
        )
        self.register_buffer(
            "rgb_std", torch.tensor(_IMAGENET_STD, dtype=torch.float32).view(1, 3, 1, 1)
        )

        # Visual encoders: dedicated 5-ch head RGB-D encoder + shared 3-ch wrist RGB encoder.
        self.head_backbone = _make_backbone(
            config.backbone, 5, d, config.pretrained, stride=config.head_stride
        )
        self.wrist_backbone = _make_backbone(config.backbone, 3, d, config.pretrained, stride=16)
        self.head_proj = nn.Conv2d(int(self.head_backbone.out_channels), d, kernel_size=1)
        self.wrist_proj = nn.Conv2d(int(self.wrist_backbone.out_channels), d, kernel_size=1)

        # Learned per-camera type embeddings: 0=head, 1=left_wrist, 2=right_wrist.
        self.camera_embed = nn.Embedding(3, d)

        # Proprioception and goal token projections.
        self.proprio_proj = nn.Sequential(nn.Linear(PROPRIO_DIM, d), nn.LayerNorm(d), nn.GELU(), nn.Linear(d, d))
        self.goal_proj = nn.Sequential(nn.Linear(GOAL_DIM, d), nn.LayerNorm(d), nn.GELU(), nn.Linear(d, d))
        self.latent_out_proj = nn.Linear(config.latent_dim, d)
        self.token_type_embed = nn.Embedding(3, d)  # 0=latent, 1=proprio, 2=goal

        # Training-only CVAE encoder over [CLS, proprio, goal, action_chunk].
        self.cvae_cls_embed = nn.Parameter(torch.zeros(1, 1, d))
        nn.init.normal_(self.cvae_cls_embed, std=0.02)
        self.cvae_proprio_proj = nn.Linear(PROPRIO_DIM, d)
        self.cvae_goal_proj = nn.Linear(GOAL_DIM, d)
        self.cvae_action_proj = nn.Linear(CONTINUOUS_ACTION_DIM, d)
        cvae_layer = nn.TransformerEncoderLayer(
            d_model=d,
            nhead=config.nhead,
            dim_feedforward=config.dim_feedforward,
            dropout=config.dropout,
            activation="gelu",
            batch_first=True,
            norm_first=True,
        )
        self.cvae_encoder = nn.TransformerEncoder(
            cvae_layer, num_layers=config.num_cvae_layers, enable_nested_tensor=False
        )
        self.cvae_latent_proj = nn.Linear(d, 2 * config.latent_dim)
        nn.init.normal_(self.cvae_latent_proj.weight, std=0.01)
        nn.init.zeros_(self.cvae_latent_proj.bias)

        # Policy Transformer encoder + decoder.
        enc_layer = nn.TransformerEncoderLayer(
            d_model=d,
            nhead=config.nhead,
            dim_feedforward=config.dim_feedforward,
            dropout=config.dropout,
            activation="gelu",
            batch_first=True,
            norm_first=True,
        )
        self.encoder = nn.TransformerEncoder(
            enc_layer, num_layers=config.num_encoder_layers, enable_nested_tensor=False
        )
        dec_layer = nn.TransformerDecoderLayer(
            d_model=d,
            nhead=config.nhead,
            dim_feedforward=config.dim_feedforward,
            dropout=config.dropout,
            activation="gelu",
            batch_first=True,
            norm_first=True,
        )
        self.decoder = nn.TransformerDecoder(dec_layer, num_layers=config.num_decoder_layers)

        self.action_queries = nn.Parameter(torch.zeros(1, config.chunk_size, d))
        nn.init.normal_(self.action_queries, std=0.02)
        self.action_head = nn.Linear(d, CONTINUOUS_ACTION_DIM)
        self.done_head = nn.Linear(d, 1)

        # Emphasize grip XYZ (0..6) and jaw openings (18..20) slightly for millimeter grasp accuracy.
        weights = torch.ones(CONTINUOUS_ACTION_DIM, dtype=torch.float32)
        weights[0:6] = 1.5
        weights[18:20] = 1.5
        self.register_buffer("action_loss_weights", weights)

    def _normalize_rgb(self, rgb: Tensor) -> Tensor:
        return (rgb - self.rgb_mean) / self.rgb_std

    def _encode_camera_tokens(self, feat_map: Tensor, cam_id: int) -> Tensor:
        b, d, h, w = feat_map.shape
        tokens = feat_map.flatten(2).transpose(1, 2)  # (B, H*W, D)
        pos = _sinusoidal_pos_embed_2d(h, w, d, feat_map.device).unsqueeze(0)
        cam_emb = self.camera_embed.weight[cam_id].view(1, 1, d)
        return tokens + pos + cam_emb

    def _encode_cvae(
        self, proprio: Tensor, goal: Tensor, actions_cont: Tensor, is_pad: Tensor | None
    ) -> tuple[Tensor, Tensor, Tensor]:
        b, k, _ = actions_cont.shape
        device = proprio.device
        cls = self.cvae_cls_embed.expand(b, -1, -1)
        p_tok = self.cvae_proprio_proj(proprio).unsqueeze(1)
        g_tok = self.cvae_goal_proj(goal).unsqueeze(1)
        a_tok = self.cvae_action_proj(actions_cont)
        seq = torch.cat([cls, p_tok, g_tok, a_tok], dim=1)  # (B, 3 + K, D)
        pe = _sinusoidal_pos_embed_1d(3 + k, self.config.d_model, device).unsqueeze(0)
        seq = seq + pe

        pad_mask: Tensor | None = None
        if is_pad is not None:
            prefix_valid = torch.zeros((b, 3), dtype=torch.bool, device=device)
            pad_mask = torch.cat([prefix_valid, is_pad.to(dtype=torch.bool)], dim=1)

        encoded = self.cvae_encoder(seq, src_key_padding_mask=pad_mask)
        stats = self.cvae_latent_proj(encoded[:, 0])
        mu, logvar = stats.chunk(2, dim=-1)
        logvar = logvar.clamp(-10.0, 4.0)
        std = torch.exp(0.5 * logvar)
        z = mu + torch.randn_like(std) * std
        return z, mu, logvar

    def forward(
        self,
        head_rgbd: Tensor,
        left_wrist_rgb: Tensor,
        right_wrist_rgb: Tensor,
        proprio: Tensor,
        goal: Tensor,
        *,
        actions_cont: Tensor | None = None,
        is_pad: Tensor | None = None,
    ) -> dict[str, Tensor]:
        b = proprio.shape[0]
        device = proprio.device
        proprio_curr = proprio if proprio.ndim == 2 else proprio[:, -1]
        proprio_seq = proprio.unsqueeze(1) if proprio.ndim == 2 else proprio

        if actions_cont is not None:
            z, mu, logvar = self._encode_cvae(proprio_curr, goal, actions_cont, is_pad)
        else:
            z = torch.zeros((b, self.config.latent_dim), device=device, dtype=proprio.dtype)
            mu = z
            logvar = z

        # Normalize RGB channels while leaving metric depth + valid mask untouched.
        head_rgb = self._normalize_rgb(head_rgbd[:, :3])
        head_in = torch.cat([head_rgb, head_rgbd[:, 3:]], dim=1)
        left_in = self._normalize_rgb(left_wrist_rgb)
        right_in = self._normalize_rgb(right_wrist_rgb)

        head_feat = self.head_proj(self.head_backbone(head_in))
        # Batch left & right wrist through the shared wrist encoder in one pass.
        wrists_feat = self.wrist_proj(self.wrist_backbone(torch.cat([left_in, right_in], dim=0)))
        left_feat, right_feat = wrists_feat.chunk(2, dim=0)

        head_tok = self._encode_camera_tokens(head_feat, 0)
        left_tok = self._encode_camera_tokens(left_feat, 1)
        right_tok = self._encode_camera_tokens(right_feat, 2)

        d = self.config.d_model
        z_tok = self.latent_out_proj(z).unsqueeze(1) + self.token_type_embed.weight[0].view(1, 1, d)
        p_tok = self.proprio_proj(proprio_seq) + self.token_type_embed.weight[1].view(1, 1, d)
        if proprio_seq.shape[1] > 1:
            p_tok = p_tok + _sinusoidal_pos_embed_1d(proprio_seq.shape[1], d, device).unsqueeze(0)
        g_tok = self.goal_proj(goal).unsqueeze(1) + self.token_type_embed.weight[2].view(1, 1, d)

        src = torch.cat([z_tok, p_tok, g_tok, head_tok, left_tok, right_tok], dim=1)
        memory = self.encoder(src)

        queries = self.action_queries.expand(b, -1, -1)
        q_pe = _sinusoidal_pos_embed_1d(self.config.chunk_size, d, device).unsqueeze(0)
        decoded = self.decoder(queries + q_pe, memory)

        pred_cont = self.action_head(decoded)
        pred_done_logits = self.done_head(decoded).squeeze(-1)
        return {
            "pred_cont": pred_cont,
            "pred_done_logits": pred_done_logits,
            "mu": mu,
            "logvar": logvar,
        }

    def compute_loss(self, batch: dict[str, Tensor], *, kl_scale: float = 1.0) -> dict[str, Tensor]:
        out = self.forward(
            batch["head_rgbd"],
            batch["left_wrist_rgb"],
            batch["right_wrist_rgb"],
            batch["proprio"],
            batch["goal"],
            actions_cont=batch["actions_cont"],
            is_pad=batch["is_pad"],
        )
        pred_cont = out["pred_cont"].float()
        target_cont = batch["actions_cont"].float()
        is_pad = batch["is_pad"].to(dtype=torch.bool)
        valid_mask = (~is_pad).unsqueeze(-1).float()  # (B, K, 1)

        per_elem_l1 = (
            nnf.l1_loss(pred_cont, target_cont, reduction="none") * self.action_loss_weights.float()
        )
        denom = (valid_mask.sum() * self.action_loss_weights.float().sum()).clamp(min=1.0)
        l1_loss = (per_elem_l1 * valid_mask).sum() / denom

        pos_weight = torch.tensor(
            [self.config.done_pos_weight], device=pred_cont.device, dtype=torch.float32
        )
        done_loss = nnf.binary_cross_entropy_with_logits(
            out["pred_done_logits"].float(),
            batch["actions_done"].float(),
            pos_weight=pos_weight,
        )

        mu, logvar = out["mu"].float(), out["logvar"].float()
        kl_loss = -0.5 * torch.mean(torch.sum(1.0 + logvar - mu.pow(2) - logvar.exp(), dim=-1))

        total = (
            l1_loss
            + self.config.done_loss_weight * done_loss
            + (self.config.kl_weight * kl_scale) * kl_loss
        )
        return {
            "loss": total,
            "l1_loss": l1_loss.detach(),
            "done_loss": done_loss.detach(),
            "kl_loss": kl_loss.detach(),
        }


class VisuomotorSkillPolicy:
    """Deployable camera-only ``SkillPolicy`` wrapper for ``MultiCameraACT``.

    Supports temporal ensembling (exponentially weighted average over overlapping action
    chunks) or receding-horizon chunk execution. Strictly ignores any simulator privileged
    state passed by a caller.
    """

    def __init__(
        self,
        model: MultiCameraACT,
        normalizer: NormalizerStats,
        *,
        device: str | torch.device = "cpu",
        temporal_ensemble_k: float = 0.01,
        exec_horizon: int = 1,
        done_threshold: float = 0.65,
        done_consecutive: int = 2,
        min_steps_before_done: int = 8,
    ) -> None:
        self.model = model.to(device)
        self.model.eval()
        self.normalizer = normalizer
        self.device = torch.device(device)
        self.config = model.config
        self.temporal_ensemble_k = float(temporal_ensemble_k)
        self.exec_horizon = max(1, int(exec_horizon))
        self.done_threshold = float(done_threshold)
        self.done_consecutive = max(1, int(done_consecutive))
        self.min_steps_before_done = max(0, int(min_steps_before_done))

        self._goal: SkillGoal | None = None
        self._step_idx: int = 0
        self._done_streak: int = 0
        # For temporal ensembling: store recent predicted (chunk_size, 25) and (chunk_size,) done probs.
        self._pred_history: deque[tuple[int, np.ndarray[Any, Any], np.ndarray[Any, Any]]] = deque(
            maxlen=self.config.chunk_size
        )
        # For open-loop receding horizon (temporal_ensemble_k <= 0): queued steps.
        self._action_buffer: deque[SkillAction] = deque()
        hist_steps = max(1, int(self.config.proprio_history_steps))
        hist_stride = max(1, int(self.config.proprio_history_stride))
        self._proprio_ring: deque[np.ndarray[Any, Any]] = deque(
            maxlen=(hist_steps - 1) * hist_stride + 1
        )

    @classmethod
    def from_checkpoint(
        cls,
        checkpoint_path: Path | str,
        *,
        device: str | torch.device = "cpu",
        use_ema: bool = True,
        temporal_ensemble_k: float = 0.01,
        exec_horizon: int = 1,
        done_threshold: float = 0.65,
        done_consecutive: int = 2,
    ) -> VisuomotorSkillPolicy:
        payload = torch.load(Path(checkpoint_path), map_location="cpu", weights_only=False)
        cfg = ACTConfig.from_dict(payload["config"])
        # Never hit the network when reconstructing a trained checkpoint for inference.
        cfg_infer = replace(cfg, pretrained=False)
        model = MultiCameraACT(cfg_infer)
        state = payload["ema_state"] if (use_ema and payload.get("ema_state") is not None) else payload["model_state"]
        model.load_state_dict(state)
        normalizer = NormalizerStats.from_dict(payload["normalizer"])
        return cls(
            model,
            normalizer,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon,
            done_threshold=done_threshold,
            done_consecutive=done_consecutive,
        )

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        _ = proprio
        self._goal = goal
        self._step_idx = 0
        self._done_streak = 0
        self._pred_history.clear()
        self._action_buffer.clear()
        self._proprio_ring.clear()

    def will_infer(self) -> bool:
        """Return True if the next ``act()`` call will execute a neural network forward pass."""
        return self.temporal_ensemble_k > 0.0 or not self._action_buffer

    def _record_proprio(self, proprio: SkillProprioception) -> None:
        from examples.g1_skills.visuomotor_codec import encode_proprio

        self._proprio_ring.append(encode_proprio(proprio))

    def _proprio_window_norm(self) -> np.ndarray[Any, Any]:
        hist_steps = max(1, int(self.config.proprio_history_steps))
        hist_stride = max(1, int(self.config.proprio_history_stride))
        ring = list(self._proprio_ring)
        if hist_steps == 1:
            p = ring[-1]
            return np.asarray(
                (p - self.normalizer.proprio_mean) / self.normalizer.proprio_std,
                dtype=np.float32,
            )
        last_i = len(ring) - 1
        frames = [
            ring[max(0, last_i - (hist_steps - 1 - k) * hist_stride)]
            for k in range(hist_steps)
        ]
        arr = np.stack(frames, axis=0)  # (H, 44)
        return np.asarray(
            (arr - self.normalizer.proprio_mean[None, :]) / self.normalizer.proprio_std[None, :],
            dtype=np.float32,
        )

    @torch.inference_mode()
    def _predict_chunk(
        self, proprio: SkillProprioception, sensors: SkillSensorPacket | None
    ) -> tuple[np.ndarray[Any, Any], np.ndarray[Any, Any]]:
        assert self._goal is not None
        obs = encode_observation(
            proprio, sensors, self._goal, image_size=self.config.image_size
        )
        proprio_norm = self._proprio_window_norm()

        head_rgb = torch.from_numpy(obs.head_rgb).permute(2, 0, 1).float().div_(255.0)
        head_depth = torch.from_numpy(depth_mm_to_channels(obs.head_depth_mm))
        head_rgbd = torch.cat([head_rgb, head_depth], dim=0).unsqueeze(0).to(self.device)
        left_rgb = (
            torch.from_numpy(obs.left_wrist_rgb).permute(2, 0, 1).float().div_(255.0).unsqueeze(0).to(self.device)
        )
        right_rgb = (
            torch.from_numpy(obs.right_wrist_rgb).permute(2, 0, 1).float().div_(255.0).unsqueeze(0).to(self.device)
        )
        proprio_t = torch.from_numpy(proprio_norm.astype(np.float32)).unsqueeze(0).to(self.device)
        goal_t = torch.from_numpy(obs.goal.astype(np.float32)).unsqueeze(0).to(self.device)

        out = self.model(head_rgbd, left_rgb, right_rgb, proprio_t, goal_t)
        pred_norm = out["pred_cont"][0].float().cpu().numpy()  # (K, 25)
        pred_cont = pred_norm * self.normalizer.action_std[None, :] + self.normalizer.action_mean[None, :]
        pred_done = torch.sigmoid(out["pred_done_logits"][0].float()).cpu().numpy()  # (K,)
        return pred_cont, pred_done

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        # Strictly camera + proprioception only; never touch privileged ground truth.
        _ = privileged
        if self._goal is None:
            raise RuntimeError("VisuomotorSkillPolicy.reset() must be called before act()")
        self._record_proprio(proprio)

        if self.temporal_ensemble_k > 0.0:
            pred_cont, pred_done = self._predict_chunk(proprio, sensors)
            self._pred_history.append((self._step_idx, pred_cont, pred_done))

            cont_candidates = []
            done_candidates = []
            weights = []
            for pred_t, chunk_c, chunk_d in self._pred_history:
                offset = self._step_idx - pred_t
                if 0 <= offset < chunk_c.shape[0]:
                    cont_candidates.append(chunk_c[offset])
                    done_candidates.append(float(chunk_d[offset]))
                    weights.append(math.exp(-self.temporal_ensemble_k * offset))

            w = np.asarray(weights, dtype=np.float64)
            w /= w.sum()
            blended_cont = np.sum(np.asarray(cont_candidates, dtype=np.float64) * w[:, None], axis=0)
            blended_done = float(np.dot(np.asarray(done_candidates, dtype=np.float64), w))
        else:
            if not self._action_buffer:
                pred_cont, pred_done = self._predict_chunk(proprio, sensors)
                steps = min(self.exec_horizon, pred_cont.shape[0])
                for i in range(steps):
                    step_done_prob = float(pred_done[i])
                    if self._step_idx + i >= self.min_steps_before_done and step_done_prob >= self.done_threshold:
                        self._done_streak += 1
                    else:
                        self._done_streak = 0
                    is_done = self._done_streak >= self.done_consecutive
                    self._action_buffer.append(
                        vec_to_action(
                            pred_cont[i], emit_yaw=self.config.emit_yaw, done=is_done
                        )
                    )
                    if is_done:
                        break
            self._step_idx += 1
            return self._action_buffer.popleft()

        if self._step_idx >= self.min_steps_before_done and blended_done >= self.done_threshold:
            self._done_streak += 1
        else:
            self._done_streak = 0
        is_done = self._done_streak >= self.done_consecutive
        self._step_idx += 1
        return vec_to_action(blended_cont, emit_yaw=self.config.emit_yaw, done=is_done)
