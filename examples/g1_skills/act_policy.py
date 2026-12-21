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
    render_spatial_goal_heatmap_np,
    resolve_deployable_goal_uv,
    vec_to_action,
)

BackboneType = Literal["resnet18", "conv_tiny", "dinov2_vits14"]
PolicyHeadType = Literal["act_cvae", "flow_matching"]

# Native 4:3 DINOv2-ViT-S/14 resolution (16x12 = 192 patches, exact 640x480 aspect ratio).
DINOV2_IMAGE_SIZE: tuple[int, int] = (224, 168)  # (width, height)

# ImageNet statistics applied strictly to RGB channels (not depth/mask/goal_heatmap).
_IMAGENET_MEAN = (0.485, 0.456, 0.406)
_IMAGENET_STD = (0.229, 0.224, 0.225)


@dataclass(frozen=True)
class ACTConfig:
    """Architecture and chunking hyperparameters for multi-camera G1 ACT / Flow-Matching policies."""

    skill: str = "pick"
    backbone: BackboneType = "resnet18"
    policy_head: PolicyHeadType = "act_cvae"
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
    use_spatial_goal: bool = False
    flow_steps: int = 10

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


class _SinusoidalTimeEmbedding(nn.Module):
    """Continuous flow-time embedding mapping t in [0, 1] -> (B, d_model)."""

    def __init__(self, d_model: int) -> None:
        super().__init__()
        self.d_model = d_model
        self.mlp = nn.Sequential(
            nn.Linear(d_model, d_model),
            nn.SiLU(),
            nn.Linear(d_model, d_model),
        )

    def forward(self, t: Tensor) -> Tensor:
        half = self.d_model // 2
        freqs = torch.exp(
            torch.arange(half, device=t.device, dtype=torch.float32)
            * (-math.log(10000.0) / max(1, half - 1))
        )
        args = t.float().unsqueeze(-1) * freqs.unsqueeze(0) * 100.0
        emb = torch.cat([torch.sin(args), torch.cos(args)], dim=-1)
        if emb.shape[-1] < self.d_model:
            emb = nnf.pad(emb, (0, self.d_model - emb.shape[-1]))
        return self.mlp(emb.to(dtype=self.mlp[0].weight.dtype))


class _FlowDiTBlock(nn.Module):
    """AdaLN-Zero Cross-Attention DiT block for Rectified Flow-Matching action chunks."""

    def __init__(self, d_model: int, nhead: int, dim_feedforward: int, dropout: float) -> None:
        super().__init__()
        self.norm1 = nn.LayerNorm(d_model, elementwise_affine=False)
        self.self_attn = nn.MultiheadAttention(
            d_model, nhead, dropout=dropout, batch_first=True
        )
        self.norm2 = nn.LayerNorm(d_model, elementwise_affine=False)
        self.cross_attn = nn.MultiheadAttention(
            d_model, nhead, dropout=dropout, batch_first=True
        )
        self.norm3 = nn.LayerNorm(d_model, elementwise_affine=False)
        self.ffn = nn.Sequential(
            nn.Linear(d_model, dim_feedforward),
            nn.GELU(),
            nn.Dropout(dropout),
            nn.Linear(dim_feedforward, d_model),
            nn.Dropout(dropout),
        )
        self.adaln = nn.Sequential(nn.SiLU(), nn.Linear(d_model, 9 * d_model))
        nn.init.zeros_(self.adaln[1].weight)
        nn.init.zeros_(self.adaln[1].bias)

    @staticmethod
    def _modulate(x: Tensor, shift: Tensor, scale: Tensor) -> Tensor:
        return x * (1.0 + scale.unsqueeze(1)) + shift.unsqueeze(1)

    def forward(self, x: Tensor, memory: Tensor, t_emb: Tensor) -> Tensor:
        s1, sc1, g1, s2, sc2, g2, s3, sc3, g3 = self.adaln(t_emb).chunk(9, dim=-1)
        h1 = self._modulate(self.norm1(x), s1, sc1)
        sa_out, _ = self.self_attn(h1, h1, h1, need_weights=False)
        x = x + g1.unsqueeze(1) * sa_out

        h2 = self._modulate(self.norm2(x), s2, sc2)
        ca_out, _ = self.cross_attn(h2, memory, memory, need_weights=False)
        x = x + g2.unsqueeze(1) * ca_out

        h3 = self._modulate(self.norm3(x), s3, sc3)
        x = x + g3.unsqueeze(1) * self.ffn(h3)
        return x


class _FlowMatchingHead(nn.Module):
    """Conditional Rectified Flow-Matching velocity predictor over action chunks."""

    def __init__(
        self,
        *,
        d_model: int,
        nhead: int,
        num_layers: int,
        dim_feedforward: int,
        dropout: float,
        chunk_size: int,
    ) -> None:
        super().__init__()
        self.d_model = d_model
        self.chunk_size = chunk_size
        self.time_embed = _SinusoidalTimeEmbedding(d_model)
        self.action_in = nn.Linear(CONTINUOUS_ACTION_DIM, d_model)
        self.blocks = nn.ModuleList(
            [
                _FlowDiTBlock(d_model, nhead, dim_feedforward, dropout)
                for _ in range(num_layers)
            ]
        )
        self.final_norm = nn.LayerNorm(d_model, elementwise_affine=False)
        self.final_adaln = nn.Sequential(nn.SiLU(), nn.Linear(d_model, 2 * d_model))
        nn.init.zeros_(self.final_adaln[1].weight)
        nn.init.zeros_(self.final_adaln[1].bias)
        self.vel_out = nn.Linear(d_model, CONTINUOUS_ACTION_DIM)
        nn.init.zeros_(self.vel_out.weight)
        nn.init.zeros_(self.vel_out.bias)

    def forward(self, a_t: Tensor, t: Tensor, memory: Tensor) -> Tensor:
        t_emb = self.time_embed(t)
        pe = _sinusoidal_pos_embed_1d(a_t.shape[1], self.d_model, a_t.device).unsqueeze(0)
        x = self.action_in(a_t) + pe.to(dtype=a_t.dtype)
        for blk in self.blocks:
            x = blk(x, memory, t_emb)
        shift, scale = self.final_adaln(t_emb).chunk(2, dim=-1)
        x = self.final_norm(x) * (1.0 + scale.unsqueeze(1)) + shift.unsqueeze(1)
        return self.vel_out(x)


class _HeadAuxStride14Stem(nn.Module):
    """Exact stride-14 spatial CNN aligning head [norm_depth, valid_mask, (goal_heatmap)] to DINOv2 patches."""

    def __init__(self, in_channels: int, out_dim: int) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Conv2d(in_channels, 64, kernel_size=4, stride=2, padding=1, bias=False),
            nn.GroupNorm(8, 64),
            nn.SiLU(inplace=True),
            nn.Conv2d(64, 128, kernel_size=7, stride=7, padding=0, bias=False),
            nn.GroupNorm(16, 128),
            nn.SiLU(inplace=True),
            nn.Conv2d(128, out_dim, kernel_size=1, bias=True),
        )
        # Small init keeps pretrained DINOv2 RGB features clean at step 0 while letting depth/goal learn fast.
        last_conv = self.net[-1]
        assert isinstance(last_conv, nn.Conv2d)
        nn.init.normal_(last_conv.weight, std=0.02)
        if last_conv.bias is not None:
            nn.init.zeros_(last_conv.bias)

    def forward(self, x: Tensor) -> Tensor:
        return self.net(x)


class MultiCameraACT(nn.Module):
    """Multi-camera visuomotor policy supporting both CVAE-ACT (v1) and DINOv2 + Flow-Matching (v2)."""

    def __init__(self, config: ACTConfig) -> None:
        super().__init__()
        self.config = config
        d = config.d_model
        self._head_aux_channels = 3 if config.use_spatial_goal else 2

        self.register_buffer(
            "rgb_mean", torch.tensor(_IMAGENET_MEAN, dtype=torch.float32).view(1, 3, 1, 1)
        )
        self.register_buffer(
            "rgb_std", torch.tensor(_IMAGENET_STD, dtype=torch.float32).view(1, 3, 1, 1)
        )

        # Visual encoders: either pretrained DINOv2-ViT-S/14 (batched across 3 RGB cams + stride-14 aux)
        # or legacy ResNet-18 / conv_tiny (5-ch or 6-ch head + shared 3-ch wrist).
        self.dinov2: nn.Module | None = None
        self.head_aux_stem: nn.Module | None = None
        self.head_backbone: nn.Module | None = None
        self.wrist_backbone: nn.Module | None = None
        if config.backbone == "dinov2_vits14":
            import timm

            self.dinov2 = timm.create_model(
                "vit_small_patch14_dinov2.lvd142m",
                pretrained=config.pretrained,
                img_size=(DINOV2_IMAGE_SIZE[1], DINOV2_IMAGE_SIZE[0]),
                num_classes=0,
                dynamic_img_size=True,
            )
            embed_dim = int(getattr(self.dinov2, "embed_dim", 384))
            self.head_proj = nn.Conv2d(embed_dim, d, kernel_size=1)
            self.head_aux_stem = _HeadAuxStride14Stem(self._head_aux_channels, d)
            # Compress 12x16 wrist patch grid -> 6x8 (48 tokens/wrist) to keep memory sharp and fast.
            self.wrist_proj = nn.Conv2d(embed_dim, d, kernel_size=2, stride=2)
        else:
            self.head_backbone = _make_backbone(
                config.backbone,
                3 + self._head_aux_channels,
                d,
                config.pretrained,
                stride=config.head_stride,
            )
            self.wrist_backbone = _make_backbone(config.backbone, 3, d, config.pretrained, stride=16)
            self.head_proj = nn.Conv2d(int(self.head_backbone.out_channels), d, kernel_size=1)
            self.wrist_proj = nn.Conv2d(int(self.wrist_backbone.out_channels), d, kernel_size=1)

        # Learned per-camera type embeddings: 0=head, 1=left_wrist, 2=right_wrist.
        self.camera_embed = nn.Embedding(3, d)

        # Proprioception and goal token projections.
        self.proprio_proj = nn.Sequential(nn.Linear(PROPRIO_DIM, d), nn.LayerNorm(d), nn.GELU(), nn.Linear(d, d))
        self.goal_proj = nn.Sequential(nn.Linear(GOAL_DIM, d), nn.LayerNorm(d), nn.GELU(), nn.Linear(d, d))
        self.token_type_embed = nn.Embedding(3, d)  # 0=latent, 1=proprio, 2=goal

        # Policy observation Transformer encoder.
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

        self.action_queries = nn.Parameter(torch.zeros(1, config.chunk_size, d))
        nn.init.normal_(self.action_queries, std=0.02)
        self.done_head = nn.Linear(d, 1)

        if config.policy_head == "flow_matching":
            self.flow_head: _FlowMatchingHead | None = _FlowMatchingHead(
                d_model=d,
                nhead=config.nhead,
                num_layers=config.num_decoder_layers,
                dim_feedforward=config.dim_feedforward,
                dropout=config.dropout,
                chunk_size=config.chunk_size,
            )
            done_dec_layer = nn.TransformerDecoderLayer(
                d_model=d,
                nhead=config.nhead,
                dim_feedforward=config.dim_feedforward,
                dropout=config.dropout,
                activation="gelu",
                batch_first=True,
                norm_first=True,
            )
            self.done_decoder: nn.TransformerDecoder | None = nn.TransformerDecoder(
                done_dec_layer, num_layers=2
            )
            self.latent_out_proj = None
            self.cvae_cls_embed = None
            self.cvae_proprio_proj = None
            self.cvae_goal_proj = None
            self.cvae_action_proj = None
            self.cvae_encoder = None
            self.cvae_latent_proj = None
            self.decoder = None
            self.action_head = None
        else:
            self.flow_head = None
            self.done_decoder = None
            self.latent_out_proj = nn.Linear(config.latent_dim, d)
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
            self.action_head = nn.Linear(d, CONTINUOUS_ACTION_DIM)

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
        assert self.cvae_cls_embed is not None
        assert self.cvae_proprio_proj is not None
        assert self.cvae_goal_proj is not None
        assert self.cvae_action_proj is not None
        assert self.cvae_encoder is not None
        assert self.cvae_latent_proj is not None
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

    def _encode_visual_tokens(
        self,
        head_rgbd: Tensor,
        left_wrist_rgb: Tensor,
        right_wrist_rgb: Tensor,
    ) -> tuple[Tensor, Tensor, Tensor]:
        expected_c = 3 + self._head_aux_channels
        if head_rgbd.shape[1] < expected_c:
            # Backward-compatible zero goal heatmap channel if caller omitted it.
            pad = torch.zeros(
                (head_rgbd.shape[0], expected_c - head_rgbd.shape[1], head_rgbd.shape[2], head_rgbd.shape[3]),
                device=head_rgbd.device,
                dtype=head_rgbd.dtype,
            )
            head_rgbd = torch.cat([head_rgbd, pad], dim=1)
        elif head_rgbd.shape[1] > expected_c:
            head_rgbd = head_rgbd[:, :expected_c]

        if self.dinov2 is not None and self.head_aux_stem is not None:
            tgt_hw = (DINOV2_IMAGE_SIZE[1], DINOV2_IMAGE_SIZE[0])  # (168, 224)
            head_rgb = head_rgbd[:, :3]
            head_aux = head_rgbd[:, 3:]
            left_rgb = left_wrist_rgb
            right_rgb = right_wrist_rgb
            if head_rgb.shape[-2:] != tgt_hw:
                head_rgb = nnf.interpolate(head_rgb, size=tgt_hw, mode="bilinear", align_corners=False)
                # Keep depth+valid crisp with nearest-neighbor; upsample spatial goal heatmap bilinearly.
                depth_valid = nnf.interpolate(head_aux[:, :2], size=tgt_hw, mode="nearest")
                if head_aux.shape[1] > 2:
                    gmap = nnf.interpolate(head_aux[:, 2:], size=tgt_hw, mode="bilinear", align_corners=False)
                    head_aux = torch.cat([depth_valid, gmap], dim=1)
                else:
                    head_aux = depth_valid
            if left_rgb.shape[-2:] != tgt_hw:
                left_rgb = nnf.interpolate(left_rgb, size=tgt_hw, mode="bilinear", align_corners=False)
            if right_rgb.shape[-2:] != tgt_hw:
                right_rgb = nnf.interpolate(right_rgb, size=tgt_hw, mode="bilinear", align_corners=False)

            all_rgb = self._normalize_rgb(torch.cat([head_rgb, left_rgb, right_rgb], dim=0))
            feats = self.dinov2.forward_features(all_rgb)  # type: ignore[operator]
            n_prefix = int(getattr(self.dinov2, "num_prefix_tokens", 1))
            patch_toks = feats[:, n_prefix:, :]  # (3B, 12*16, C)
            gh, gw = tgt_hw[0] // 14, tgt_hw[1] // 14
            patch_map = patch_toks.transpose(1, 2).reshape(all_rgb.shape[0], -1, gh, gw)
            head_rgb_f, left_rgb_f, right_rgb_f = patch_map.chunk(3, dim=0)

            head_feat = self.head_proj(head_rgb_f) + self.head_aux_stem(head_aux)
            left_feat = self.wrist_proj(left_rgb_f)
            right_feat = self.wrist_proj(right_rgb_f)
        else:
            assert self.head_backbone is not None and self.wrist_backbone is not None
            head_rgb = self._normalize_rgb(head_rgbd[:, :3])
            head_in = torch.cat([head_rgb, head_rgbd[:, 3:]], dim=1)
            left_in = self._normalize_rgb(left_wrist_rgb)
            right_in = self._normalize_rgb(right_wrist_rgb)

            head_feat = self.head_proj(self.head_backbone(head_in))
            wrists_feat = self.wrist_proj(self.wrist_backbone(torch.cat([left_in, right_in], dim=0)))
            left_feat, right_feat = wrists_feat.chunk(2, dim=0)

        head_tok = self._encode_camera_tokens(head_feat, 0)
        left_tok = self._encode_camera_tokens(left_feat, 1)
        right_tok = self._encode_camera_tokens(right_feat, 2)
        return head_tok, left_tok, right_tok

    def encode_memory(
        self,
        head_rgbd: Tensor,
        left_wrist_rgb: Tensor,
        right_wrist_rgb: Tensor,
        proprio: Tensor,
        goal: Tensor,
        *,
        z: Tensor | None = None,
    ) -> Tensor:
        """Encode multi-camera observations + proprioception + goal once into Transformer memory."""
        device = proprio.device
        d = self.config.d_model
        proprio_seq = proprio.unsqueeze(1) if proprio.ndim == 2 else proprio
        head_tok, left_tok, right_tok = self._encode_visual_tokens(
            head_rgbd, left_wrist_rgb, right_wrist_rgb
        )
        p_tok = self.proprio_proj(proprio_seq) + self.token_type_embed.weight[1].view(1, 1, d)
        if proprio_seq.shape[1] > 1:
            p_tok = p_tok + _sinusoidal_pos_embed_1d(proprio_seq.shape[1], d, device).unsqueeze(0)
        g_tok = self.goal_proj(goal).unsqueeze(1) + self.token_type_embed.weight[2].view(1, 1, d)

        tokens: list[Tensor] = []
        if self.latent_out_proj is not None and z is not None:
            z_tok = self.latent_out_proj(z).unsqueeze(1) + self.token_type_embed.weight[0].view(1, 1, d)
            tokens.append(z_tok)
        tokens.extend([p_tok, g_tok, head_tok, left_tok, right_tok])
        return self.encoder(torch.cat(tokens, dim=1))

    def _predict_done_logits(self, memory: Tensor) -> Tensor:
        assert self.done_decoder is not None
        b = memory.shape[0]
        queries = self.action_queries.expand(b, -1, -1)
        q_pe = _sinusoidal_pos_embed_1d(self.config.chunk_size, self.config.d_model, memory.device).unsqueeze(0)
        dec = self.done_decoder(queries + q_pe.to(dtype=queries.dtype), memory)
        return self.done_head(dec).squeeze(-1)

    def sample_flow_actions(
        self,
        memory: Tensor,
        *,
        flow_steps: int | None = None,
        generator: torch.Generator | None = None,
    ) -> Tensor:
        """Integrate Rectified Flow ODE from Gaussian noise a_0 -> clean action chunk a_1."""
        assert self.flow_head is not None
        steps = max(1, int(self.config.flow_steps if flow_steps is None else flow_steps))
        b = memory.shape[0]
        a = torch.randn(
            (b, self.config.chunk_size, CONTINUOUS_ACTION_DIM),
            device=memory.device,
            dtype=memory.dtype,
            generator=generator,
        )
        dt = 1.0 / float(steps)
        for step_i in range(steps):
            t = torch.full((b,), float(step_i) / float(steps), device=memory.device, dtype=torch.float32)
            v = self.flow_head(a, t, memory)
            a = a + dt * v
        return a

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
        flow_steps: int | None = None,
        generator: torch.Generator | None = None,
    ) -> dict[str, Tensor]:
        b = proprio.shape[0]
        device = proprio.device
        proprio_curr = proprio if proprio.ndim == 2 else proprio[:, -1]

        if self.config.policy_head == "flow_matching":
            memory = self.encode_memory(head_rgbd, left_wrist_rgb, right_wrist_rgb, proprio, goal)
            pred_done_logits = self._predict_done_logits(memory)
            pred_cont = self.sample_flow_actions(memory, flow_steps=flow_steps, generator=generator)
            zeros = torch.zeros((b, 1), device=device, dtype=proprio.dtype)
            return {
                "pred_cont": pred_cont,
                "pred_done_logits": pred_done_logits,
                "mu": zeros,
                "logvar": zeros,
            }

        assert self.decoder is not None and self.action_head is not None
        if actions_cont is not None:
            z, mu, logvar = self._encode_cvae(proprio_curr, goal, actions_cont, is_pad)
        else:
            z = torch.zeros((b, self.config.latent_dim), device=device, dtype=proprio.dtype)
            mu = z
            logvar = z

        memory = self.encode_memory(
            head_rgbd, left_wrist_rgb, right_wrist_rgb, proprio, goal, z=z
        )
        queries = self.action_queries.expand(b, -1, -1)
        q_pe = _sinusoidal_pos_embed_1d(self.config.chunk_size, self.config.d_model, device).unsqueeze(0)
        decoded = self.decoder(queries + q_pe, memory)

        pred_cont = self.action_head(decoded)
        pred_done_logits = self.done_head(decoded).squeeze(-1)
        return {
            "pred_cont": pred_cont,
            "pred_done_logits": pred_done_logits,
            "mu": mu,
            "logvar": logvar,
        }

    def compute_loss(
        self,
        batch: dict[str, Tensor],
        *,
        kl_scale: float = 1.0,
        eval_ode: bool = False,
        generator: torch.Generator | None = None,
    ) -> dict[str, Tensor]:
        if self.config.policy_head == "flow_matching":
            assert self.flow_head is not None
            memory = self.encode_memory(
                batch["head_rgbd"],
                batch["left_wrist_rgb"],
                batch["right_wrist_rgb"],
                batch["proprio"],
                batch["goal"],
            )
            target_cont = batch["actions_cont"].to(dtype=memory.dtype)
            is_pad = batch["is_pad"].to(dtype=torch.bool)
            valid_mask = (~is_pad).unsqueeze(-1).float()  # (B, K, 1)
            b = target_cont.shape[0]
            device = target_cont.device

            # Logit-normal flow time distribution concentrates capacity on informative mid-ODE steps.
            z_t = torch.randn((b,), device=device, dtype=torch.float32, generator=generator)
            t = torch.sigmoid(z_t).clamp(1e-3, 1.0 - 1e-3)
            t_b = t.view(b, 1, 1).to(dtype=memory.dtype)
            a0 = torch.randn(
                target_cont.shape, device=device, dtype=memory.dtype, generator=generator
            )
            a_t = (1.0 - t_b) * a0 + t_b * target_cont
            u_t = target_cont - a0
            v_pred = self.flow_head(a_t, t, memory)

            per_elem_mse = (
                (v_pred.float() - u_t.float()).pow(2) * self.action_loss_weights.float()
            )
            denom = (valid_mask.sum() * self.action_loss_weights.float().sum()).clamp(min=1.0)
            fm_loss = (per_elem_mse * valid_mask).sum() / denom

            pred_done_logits = self._predict_done_logits(memory)
            pos_weight = torch.tensor(
                [self.config.done_pos_weight], device=device, dtype=torch.float32
            )
            done_loss = nnf.binary_cross_entropy_with_logits(
                pred_done_logits.float(),
                batch["actions_done"].float(),
                pos_weight=pos_weight,
            )
            total = fm_loss + self.config.done_loss_weight * done_loss
            zero = torch.zeros((), device=device, dtype=torch.float32)

            if eval_ode:
                with torch.no_grad():
                    pred_ode = self.sample_flow_actions(memory, generator=generator).float()
                    per_elem_l1 = (
                        nnf.l1_loss(pred_ode, batch["actions_cont"].float(), reduction="none")
                        * self.action_loss_weights.float()
                    )
                    ode_l1 = (per_elem_l1 * valid_mask).sum() / denom
            else:
                ode_l1 = fm_loss.detach()

            return {
                "loss": total,
                "l1_loss": ode_l1.detach(),
                "fm_loss": fm_loss.detach(),
                "done_loss": done_loss.detach(),
                "kl_loss": zero,
            }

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
        eff_te_k = float(temporal_ensemble_k)
        eff_eh = max(1, int(exec_horizon))
        if self.config.policy_head == "flow_matching" and eff_te_k > 0.0:
            # Never average overlapping Flow-Matching chunks drawn from independent noise modes.
            eff_te_k = 0.0
            if eff_eh == 1:
                eff_eh = 4
        self.temporal_ensemble_k = eff_te_k
        self.exec_horizon = eff_eh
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
        if self.config.use_spatial_goal:
            uv = resolve_deployable_goal_uv(self._goal, proprio, sensors)
            gmap = torch.from_numpy(
                render_spatial_goal_heatmap_np(uv, self.config.image_size)
            )
            head_rgbd = torch.cat([head_rgb, head_depth, gmap], dim=0).unsqueeze(0).to(self.device)
        else:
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
