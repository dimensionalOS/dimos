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

"""Sharded per-episode HDF5 visuomotor dataset writer and PyTorch ACT chunk loader."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any

import h5py
import numpy as np
from numpy.typing import NDArray
import torch
import torch.nn.functional as F
from torch.utils.data import Dataset

from dimos.robot.unitree.g1.skill_control import SkillGoal
from examples.g1_skills.harness import DecisionRecord
from examples.g1_skills.visuomotor_codec import (
    ACTION_DIM,
    CONTINUOUS_ACTION_DIM,
    DEFAULT_IMAGE_SIZE,
    DEPTH_MAX_M,
    DEPTH_MIN_M,
    GOAL_DIM,
    PROPRIO_DIM,
    NormalizerStats,
    action_to_vec,
    compute_teacher_goal_uv,
    depth_mm_to_channels,
    encode_goal,
    encode_observation,
    render_spatial_goal_heatmap_np,
)


@dataclass(frozen=True)
class EpisodeMeta:
    """Lightweight summary stored for every saved demonstration episode."""

    path: Path
    episode_id: str
    skill: str
    source: str
    num_steps: int
    seed: int
    weight: float = 1.0


def save_episode_h5(
    path: Path,
    *,
    episode_id: str,
    skill: str,
    goal: SkillGoal,
    decisions: tuple[DecisionRecord, ...] | list[DecisionRecord],
    seed: int,
    source: str = "teacher",
    image_size: tuple[int, int] = DEFAULT_IMAGE_SIZE,
    extra_attrs: dict[str, Any] | None = None,
    intervention_mask: NDArray[np.bool_] | None = None,
) -> EpisodeMeta:
    """Write one recorded 10 Hz episode atomically to a per-frame chunked HDF5 file."""
    if not decisions:
        raise ValueError("Cannot save an empty episode")
    width, height = image_size
    num_steps = len(decisions)

    head_rgb = np.empty((num_steps, height, width, 3), dtype=np.uint8)
    head_depth_mm = np.empty((num_steps, height, width), dtype=np.uint16)
    left_wrist_rgb = np.empty((num_steps, height, width, 3), dtype=np.uint8)
    right_wrist_rgb = np.empty((num_steps, height, width, 3), dtype=np.uint8)
    proprio = np.empty((num_steps, PROPRIO_DIM), dtype=np.float32)
    actions = np.empty((num_steps, ACTION_DIM), dtype=np.float32)
    sim_time = np.empty((num_steps,), dtype=np.float32)
    goal_uv = np.full((num_steps, 2), -1.0, dtype=np.float32)
    goal_vec = encode_goal(goal)

    for idx, rec in enumerate(decisions):
        obs = encode_observation(rec.proprio, rec.sensors, goal, image_size=image_size)
        head_rgb[idx] = obs.head_rgb
        head_depth_mm[idx] = obs.head_depth_mm
        left_wrist_rgb[idx] = obs.left_wrist_rgb
        right_wrist_rgb[idx] = obs.right_wrist_rgb
        proprio[idx] = obs.proprio
        actions[idx] = action_to_vec(rec.action)
        sim_time[idx] = float(rec.sim_time)
        intr = rec.sensors.head_intrinsics if rec.sensors is not None else None
        uv = compute_teacher_goal_uv(skill, goal, rec.proprio, rec.privileged, intrinsics=intr)
        if uv is not None:
            goal_uv[idx, 0] = uv[0]
            goal_uv[idx, 1] = uv[1]

    return save_episode_arrays_h5(
        path,
        episode_id=episode_id,
        skill=skill,
        seed=seed,
        source=source,
        head_rgb=head_rgb,
        head_depth_mm=head_depth_mm,
        left_wrist_rgb=left_wrist_rgb,
        right_wrist_rgb=right_wrist_rgb,
        proprio=proprio,
        goal=goal_vec,
        actions=actions,
        sim_time=sim_time,
        extra_attrs=extra_attrs,
        intervention_mask=intervention_mask,
        goal_uv=goal_uv,
    )


def save_episode_arrays_h5(
    path: Path,
    *,
    episode_id: str,
    skill: str,
    seed: int,
    source: str,
    head_rgb: NDArray[np.uint8],
    head_depth_mm: NDArray[np.uint16],
    left_wrist_rgb: NDArray[np.uint8],
    right_wrist_rgb: NDArray[np.uint8],
    proprio: NDArray[np.float32],
    goal: NDArray[np.float32],
    actions: NDArray[np.float32],
    sim_time: NDArray[np.float32],
    extra_attrs: dict[str, Any] | None = None,
    intervention_mask: NDArray[np.bool_] | None = None,
    goal_uv: NDArray[np.float32] | None = None,
) -> EpisodeMeta:
    """Atomically write pre-encoded episode arrays to an HDF5 file."""
    num_steps = int(actions.shape[0])
    if num_steps <= 0:
        raise ValueError("Cannot save an empty episode")
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    h, w = int(head_rgb.shape[1]), int(head_rgb.shape[2])

    with h5py.File(tmp_path, "w") as f:
        f.attrs["episode_id"] = str(episode_id)
        f.attrs["skill"] = str(skill)
        f.attrs["source"] = str(source)
        f.attrs["seed"] = int(seed)
        f.attrs["num_steps"] = num_steps
        f.attrs["image_width"] = w
        f.attrs["image_height"] = h
        if extra_attrs:
            f.attrs["extra_json"] = json.dumps(extra_attrs, sort_keys=True)

        f.create_dataset(
            "head_rgb", data=head_rgb, chunks=(1, h, w, 3), compression="lzf"
        )
        f.create_dataset(
            "head_depth_mm", data=head_depth_mm, chunks=(1, h, w), compression="lzf"
        )
        f.create_dataset(
            "left_wrist_rgb", data=left_wrist_rgb, chunks=(1, h, w, 3), compression="lzf"
        )
        f.create_dataset(
            "right_wrist_rgb", data=right_wrist_rgb, chunks=(1, h, w, 3), compression="lzf"
        )
        f.create_dataset("proprio", data=proprio.astype(np.float32, copy=False))
        f.create_dataset("goal", data=goal.astype(np.float32, copy=False))
        f.create_dataset("actions", data=actions.astype(np.float32, copy=False))
        f.create_dataset("sim_time", data=sim_time.astype(np.float32, copy=False))
        if intervention_mask is not None:
            f.create_dataset(
                "intervention_mask", data=np.asarray(intervention_mask, dtype=np.bool_)
            )
        if goal_uv is not None:
            f.create_dataset("goal_uv", data=np.asarray(goal_uv, dtype=np.float32))

    tmp_path.replace(path)
    return EpisodeMeta(
        path=path,
        episode_id=episode_id,
        skill=skill,
        source=source,
        num_steps=num_steps,
        seed=seed,
    )


def discover_episodes(
    dataset_dirs: list[Path] | tuple[Path, ...],
    *,
    skill: str | None = None,
    dagger_weight: float = 1.0,
) -> list[EpisodeMeta]:
    """Scan one or more dataset directories for valid per-episode ``.h5`` files."""
    metas: list[EpisodeMeta] = []
    seen_paths: set[Path] = set()
    for root in dataset_dirs:
        ep_dir = root / "episodes" if (root / "episodes").is_dir() else root
        if not ep_dir.is_dir():
            continue
        for h5_path in sorted(ep_dir.glob("*.h5")):
            resolved = h5_path.resolve()
            if resolved in seen_paths:
                continue
            seen_paths.add(resolved)
            with h5py.File(h5_path, "r") as f:
                ep_skill = str(f.attrs.get("skill", ""))
                if skill is not None and ep_skill != skill:
                    continue
                num_steps = int(f.attrs.get("num_steps", f["actions"].shape[0]))
                if num_steps <= 0:
                    continue
                source = str(f.attrs.get("source", "teacher"))
                weight = dagger_weight if source.startswith("dagger") else 1.0
                metas.append(
                    EpisodeMeta(
                        path=h5_path,
                        episode_id=str(f.attrs.get("episode_id", h5_path.stem)),
                        skill=ep_skill,
                        source=source,
                        num_steps=num_steps,
                        seed=int(f.attrs.get("seed", 0)),
                        weight=weight,
                    )
                )
    return metas


def compute_normalizer(episodes: list[EpisodeMeta]) -> NormalizerStats:
    """Fit exact channel-wise proprioception & continuous-action statistics over ``episodes``."""
    proprio_chunks: list[NDArray[np.float32]] = []
    action_chunks: list[NDArray[np.float32]] = []
    for meta in episodes:
        with h5py.File(meta.path, "r") as f:
            proprio_chunks.append(np.asarray(f["proprio"][:], dtype=np.float32))
            action_chunks.append(
                np.asarray(f["actions"][:, :CONTINUOUS_ACTION_DIM], dtype=np.float32)
            )
    if not proprio_chunks:
        raise ValueError("Cannot compute normalizer on empty episode list")
    return NormalizerStats.fit(
        np.concatenate(proprio_chunks, axis=0),
        np.concatenate(action_chunks, axis=0),
    )


def _resize_rgb_hwc(arr: NDArray[np.uint8], target_hw: tuple[int, int]) -> NDArray[np.uint8]:
    """Resize a (..., H, W, 3) uint8 array to ``target_hw`` via bilinear interpolation."""
    if arr.shape[-3:-1] == target_hw:
        return arr
    is_3d = arr.ndim == 3
    x = torch.from_numpy(arr[None] if is_3d else arr).permute(0, 3, 1, 2).float()
    y = F.interpolate(x, size=target_hw, mode="bilinear", align_corners=False)
    out = y.clamp_(0.0, 255.0).round_().to(torch.uint8).permute(0, 2, 3, 1).numpy()
    return out[0] if is_3d else out


def _resize_depth_hw(arr: NDArray[np.uint16], target_hw: tuple[int, int]) -> NDArray[np.uint16]:
    """Resize a (..., H, W) uint16 depth array to ``target_hw`` via nearest-neighbor (preserves holes)."""
    if arr.shape[-2:] == target_hw:
        return arr
    is_2d = arr.ndim == 2
    x = torch.from_numpy((arr[None] if is_2d else arr).astype(np.float32))[:, None]
    y = F.interpolate(x, size=target_hw, mode="nearest")[:, 0]
    out = y.clamp_(0.0, 65535.0).to(torch.int32).numpy().astype(np.uint16)
    return out[0] if is_2d else out


class _LoadedEpisode:
    """In-RAM arrays for one episode when ``preload_ram=True``."""

    __slots__ = (
        "actions",
        "goal",
        "goal_uv",
        "head_depth_mm",
        "head_rgb",
        "intervention_mask",
        "left_wrist_rgb",
        "proprio",
        "right_wrist_rgb",
    )

    def __init__(self, path: Path, target_hw: tuple[int, int] | None = None) -> None:
        with h5py.File(path, "r") as f:
            head_rgb = np.asarray(f["head_rgb"][:], dtype=np.uint8)
            head_depth_mm = np.asarray(f["head_depth_mm"][:], dtype=np.uint16)
            left_wrist_rgb = np.asarray(f["left_wrist_rgb"][:], dtype=np.uint8)
            right_wrist_rgb = np.asarray(f["right_wrist_rgb"][:], dtype=np.uint8)
            if target_hw is not None:
                head_rgb = _resize_rgb_hwc(head_rgb, target_hw)
                head_depth_mm = _resize_depth_hw(head_depth_mm, target_hw)
                left_wrist_rgb = _resize_rgb_hwc(left_wrist_rgb, target_hw)
                right_wrist_rgb = _resize_rgb_hwc(right_wrist_rgb, target_hw)
            self.head_rgb = head_rgb
            self.head_depth_mm = head_depth_mm
            self.left_wrist_rgb = left_wrist_rgb
            self.right_wrist_rgb = right_wrist_rgb
            self.proprio = np.asarray(f["proprio"][:], dtype=np.float32)
            self.goal = np.asarray(f["goal"][:], dtype=np.float32)
            self.actions = np.asarray(f["actions"][:], dtype=np.float32)
            self.intervention_mask: NDArray[np.bool_] | None = (
                np.asarray(f["intervention_mask"][:], dtype=np.bool_)
                if "intervention_mask" in f
                else None
            )
            self.goal_uv: NDArray[np.float32] | None = (
                np.asarray(f["goal_uv"][:], dtype=np.float32)
                if "goal_uv" in f
                else None
            )


@dataclass(frozen=True)
class NormalizerDeviceTensors:
    """Device-resident normalizer tensors for vectorized GPU batch preprocessing."""

    proprio_mean: torch.Tensor
    proprio_std: torch.Tensor

    @classmethod
    def from_stats(cls, stats: NormalizerStats, device: torch.device) -> NormalizerDeviceTensors:
        return cls(
            proprio_mean=torch.as_tensor(stats.proprio_mean, dtype=torch.float32, device=device),
            proprio_std=torch.as_tensor(stats.proprio_std, dtype=torch.float32, device=device),
        )


def _augment_rgb_batch(imgs: torch.Tensor) -> torch.Tensor:
    """Vectorized Sim2Real photometric augmentation on a ``(B, 3, H, W)`` float32 batch in [0, 1]."""
    b, _, h, w = imgs.shape
    dev = imgs.device
    dtype = imgs.dtype

    brightness = torch.empty((b, 1, 1, 1), device=dev, dtype=dtype).uniform_(-0.18, 0.18)
    contrast = torch.empty((b, 1, 1, 1), device=dev, dtype=dtype).uniform_(0.78, 1.22)
    saturation = torch.empty((b, 1, 1, 1), device=dev, dtype=dtype).uniform_(0.75, 1.25)
    gamma = torch.empty((b, 1, 1, 1), device=dev, dtype=dtype).uniform_(0.82, 1.22)
    channel_gain = torch.empty((b, 3, 1, 1), device=dev, dtype=dtype).uniform_(0.86, 1.14)

    out = imgs.clamp(1e-4, 1.0).pow(gamma)
    luma = 0.299 * out[:, 0:1] + 0.587 * out[:, 1:2] + 0.114 * out[:, 2:3]
    out = luma + (out - luma) * saturation
    mean = out.mean(dim=(2, 3), keepdim=True)
    out = (out - mean) * contrast + mean + brightness
    out = out * channel_gain

    ramp_mask = (torch.rand((b, 1, 1, 1), device=dev, dtype=dtype) < 0.5).to(dtype)
    gx = torch.empty((b, 1, 1, 1), device=dev, dtype=dtype).uniform_(-0.10, 0.10) * ramp_mask
    gy = torch.empty((b, 1, 1, 1), device=dev, dtype=dtype).uniform_(-0.10, 0.10) * ramp_mask
    ramp_x = torch.linspace(-0.5, 0.5, w, device=dev, dtype=dtype).view(1, 1, 1, w)
    ramp_y = torch.linspace(-0.5, 0.5, h, device=dev, dtype=dtype).view(1, 1, h, 1)
    out = out + gx * ramp_x + gy * ramp_y

    noise_mask = (torch.rand((b, 1, 1, 1), device=dev, dtype=dtype) < 0.6).to(dtype)
    sigma = torch.empty((b, 1, 1, 1), device=dev, dtype=dtype).uniform_(0.005, 0.020) * noise_mask
    out = out + torch.randn_like(out) * sigma
    return out.clamp_(0.0, 1.0)


def _augment_depth_mm_batch(depth_mm: torch.Tensor) -> torch.Tensor:
    """Vectorized RealSense depth noise, bias, dropouts, and specular cutouts on ``(B, H, W)``."""
    b, h, w = depth_mm.shape
    dev = depth_mm.device
    dtype = depth_mm.dtype
    zeros = torch.zeros_like(depth_mm)

    valid = depth_mm > 0.0
    bias_mm = torch.empty((b, 1, 1), device=dev, dtype=dtype).uniform_(-10.0, 10.0)
    sigma_mm = torch.empty((b, 1, 1), device=dev, dtype=dtype).uniform_(0.0, 5.5)
    noisy = (depth_mm + bias_mm + torch.randn_like(depth_mm) * sigma_mm).clamp_(min=0.0)
    d = torch.where(valid, noisy, zeros)

    drop_p = torch.empty((b, 1, 1), device=dev, dtype=dtype).uniform_(0.0, 0.08)
    d = torch.where(torch.rand_like(d) < drop_p, zeros, d)

    ys = torch.arange(h, device=dev).view(1, h, 1)
    xs = torch.arange(w, device=dev).view(1, 1, w)
    apply_cutout = torch.rand((b, 1, 1), device=dev) < 0.30
    num_boxes = torch.randint(1, 3, (b, 1, 1), device=dev)
    for box_i in range(2):
        active = apply_cutout & (num_boxes > box_i)
        rh = torch.randint(6, max(7, h // 6), (b, 1, 1), device=dev)
        rw = torch.randint(6, max(7, w // 6), (b, 1, 1), device=dev)
        y0 = (torch.rand((b, 1, 1), device=dev) * (h - rh).clamp(min=1)).long()
        x0 = (torch.rand((b, 1, 1), device=dev) * (w - rw).clamp(min=1)).long()
        in_box = active & (ys >= y0) & (ys < y0 + rh) & (xs >= x0) & (xs < x0 + rw)
        d = torch.where(in_box, zeros, d)

    full_drop = torch.rand((b, 1, 1), device=dev) < 0.03
    d = torch.where(full_drop, zeros, d)
    return d.round_().clamp_(0.0, 65535.0)


def _render_goal_heatmap_batch(
    goal_uv: torch.Tensor,
    h: int,
    w: int,
    *,
    augment: bool = False,
) -> torch.Tensor:
    """Synthesize ``(B, 1, H, W)`` 2D Gaussian spatial goal heatmaps on GPU with detector jitter."""
    b = goal_uv.shape[0]
    dev = goal_uv.device
    valid = (goal_uv[:, 0] >= 0.0) & (goal_uv[:, 1] >= 0.0)
    u = goal_uv[:, 0].float()
    v = goal_uv[:, 1].float()
    if augment:
        # ±12 px detector jitter (at 224x168) + sigma randomization + 15% dropout for robustness.
        u = (u + torch.randn((b,), device=dev) * 0.028).clamp(0.0, 1.0)
        v = (v + torch.randn((b,), device=dev) * 0.036).clamp(0.0, 1.0)
        sigma = torch.empty((b, 1, 1), device=dev).uniform_(0.032, 0.065)
        keep = valid & (torch.rand((b,), device=dev) >= 0.15)
    else:
        sigma = torch.full((b, 1, 1), 0.045, device=dev)
        keep = valid

    xs = (torch.arange(w, device=dev, dtype=torch.float32) + 0.5) / float(w)
    ys = (torch.arange(h, device=dev, dtype=torch.float32) + 0.5) / float(h)
    dx2 = (xs.view(1, 1, w) - u.view(b, 1, 1)).pow(2)
    dy2 = (ys.view(1, h, 1) - v.view(b, 1, 1)).pow(2)
    gmap = torch.exp(-0.5 * (dx2 + dy2) / sigma.pow(2).clamp(min=1e-5))
    gmap = gmap * keep.float().view(b, 1, 1)
    return gmap.unsqueeze(1)


@torch.no_grad()
def prepare_batch_on_device(
    batch: dict[str, torch.Tensor],
    normalizer_dev: NormalizerDeviceTensors,
    device: torch.device,
    *,
    augment: bool = False,
    proprio_noise_std: float = 0.0,
    use_spatial_goal: bool = False,
) -> dict[str, torch.Tensor]:
    """Move a raw or pre-encoded batch to ``device`` and run vectorized GPU augmentation."""
    if "head_rgbd" in batch:
        return {k: v.to(device, non_blocking=True) for k, v in batch.items()}

    head_rgb = (
        batch["head_rgb"].to(device, non_blocking=True).permute(0, 3, 1, 2).float().mul_(1.0 / 255.0)
    )
    left_rgb = (
        batch["left_wrist_rgb"]
        .to(device, non_blocking=True)
        .permute(0, 3, 1, 2)
        .float()
        .mul_(1.0 / 255.0)
    )
    right_rgb = (
        batch["right_wrist_rgb"]
        .to(device, non_blocking=True)
        .permute(0, 3, 1, 2)
        .float()
        .mul_(1.0 / 255.0)
    )
    depth_mm = batch["head_depth_mm"].to(device, non_blocking=True).float()
    proprio = batch["proprio"].to(device, non_blocking=True).float()

    if augment:
        head_rgb = _augment_rgb_batch(head_rgb)
        left_rgb = _augment_rgb_batch(left_rgb)
        right_rgb = _augment_rgb_batch(right_rgb)
        depth_mm = _augment_depth_mm_batch(depth_mm)
        if proprio_noise_std > 0.0:
            proprio = proprio + torch.randn_like(proprio) * proprio_noise_std
            b = proprio.shape[0]
            grip_bias = torch.randn((b, 6), device=device, dtype=proprio.dtype) * 0.002
            shaft_bias = torch.randn((b, 2), device=device, dtype=proprio.dtype) * 0.04
            if proprio.ndim == 3:
                proprio[:, :, 0:6] += grip_bias[:, None, :]
                proprio[:, :, 20:22] += shaft_bias[:, None, :]
            else:
                proprio[:, 0:6] += grip_bias
                proprio[:, 20:22] += shaft_bias

    if proprio.ndim == 3:
        proprio_norm = (
            proprio - normalizer_dev.proprio_mean[None, None, :]
        ) / normalizer_dev.proprio_std[None, None, :]
    else:
        proprio_norm = (
            proprio - normalizer_dev.proprio_mean[None, :]
        ) / normalizer_dev.proprio_std[None, :]

    depth_m = depth_mm * 0.001
    valid = ((depth_m >= DEPTH_MIN_M) & (depth_m <= DEPTH_MAX_M)).float()
    norm = ((depth_m - DEPTH_MIN_M) / (DEPTH_MAX_M - DEPTH_MIN_M)).clamp_(0.0, 1.0) * valid
    head_parts = [head_rgb, norm.unsqueeze(1), valid.unsqueeze(1)]
    if use_spatial_goal:
        if "goal_uv" in batch:
            goal_uv_dev = batch["goal_uv"].to(device, non_blocking=True)
            gmap = _render_goal_heatmap_batch(
                goal_uv_dev, head_rgb.shape[2], head_rgb.shape[3], augment=augment
            )
        else:
            gmap = torch.zeros(
                (head_rgb.shape[0], 1, head_rgb.shape[2], head_rgb.shape[3]),
                device=device,
                dtype=head_rgb.dtype,
            )
        head_parts.append(gmap)
    head_rgbd = torch.cat(head_parts, dim=1)

    return {
        "head_rgbd": head_rgbd,
        "left_wrist_rgb": left_rgb,
        "right_wrist_rgb": right_rgb,
        "proprio": proprio_norm,
        "goal": batch["goal"].to(device, non_blocking=True),
        "actions_cont": batch["actions_cont"].to(device, non_blocking=True),
        "actions_done": batch["actions_done"].to(device, non_blocking=True),
        "is_pad": batch["is_pad"].to(device, non_blocking=True),
    }


class SkillChunkDataset(Dataset[dict[str, torch.Tensor]]):
    """PyTorch Dataset returning 10 Hz multi-camera observations and future action chunks."""

    def __init__(
        self,
        episodes: list[EpisodeMeta],
        normalizer: NormalizerStats,
        *,
        chunk_size: int = 16,
        proprio_history_steps: int = 1,
        proprio_history_stride: int = 2,
        augment: bool = False,
        preload_ram: bool = False,
        proprio_noise_std: float = 0.002,
        phase_boost: float = 1.0,
        raw_tensors: bool = False,
        use_spatial_goal: bool = False,
    ) -> None:
        if not episodes:
            raise ValueError("SkillChunkDataset requires at least one episode")
        self.episodes = list(episodes)
        self.normalizer = normalizer
        self.chunk_size = int(chunk_size)
        self.proprio_history_steps = max(1, int(proprio_history_steps))
        self.proprio_history_stride = max(1, int(proprio_history_stride))
        self.augment = bool(augment)
        self.preload_ram = bool(preload_ram)
        self.proprio_noise_std = float(proprio_noise_std)
        self.phase_boost = max(1.0, float(phase_boost))
        self.raw_tensors = bool(raw_tensors)
        self.use_spatial_goal = bool(use_spatial_goal)

        # Detect mixed image resolutions across datasets and harmonize to the largest (H, W).
        seen_dirs: set[Path] = set()
        max_h, max_w = 0, 0
        distinct_hws: set[tuple[int, int]] = set()
        for meta in self.episodes:
            parent = meta.path.parent
            if parent in seen_dirs:
                continue
            seen_dirs.add(parent)
            with h5py.File(meta.path, "r") as f:
                h, w = int(f["head_rgb"].shape[1]), int(f["head_rgb"].shape[2])
            distinct_hws.add((h, w))
            if h * w > max_h * max_w:
                max_h, max_w = h, w
        self._target_hw: tuple[int, int] | None = (max_h, max_w) if len(distinct_hws) > 1 else None

        if preload_ram:
            if len(self.episodes) >= 16:
                with ThreadPoolExecutor(max_workers=12) as pool:
                    self._ram_cache: list[_LoadedEpisode] | None = list(
                        pool.map(lambda m: _LoadedEpisode(m.path, self._target_hw), self.episodes)
                    )
            else:
                self._ram_cache = [_LoadedEpisode(meta.path, self._target_hw) for meta in self.episodes]
        else:
            self._ram_cache = None
        # Build flat index table (ep_idx, step_t) plus per-sample sampling weights.
        # When an episode includes an explicit ``intervention_mask`` (true DAgger recovery),
        # apply ``meta.weight`` selectively to the intervention/recovery windows rather than
        # blindly upweighting hundreds of vanilla cruising steps.
        self._index: list[tuple[int, int]] = []
        self._weights: list[float] = []
        for ep_idx, meta in enumerate(self.episodes):
            ep_actions: NDArray[np.float32] | None = None
            ep_mask: NDArray[np.bool_] | None = None
            if self._ram_cache is not None:
                if self.phase_boost > 1.0:
                    ep_actions = self._ram_cache[ep_idx].actions
                ep_mask = self._ram_cache[ep_idx].intervention_mask
            else:
                if self.phase_boost > 1.0 or meta.weight > 1.0:
                    with h5py.File(meta.path, "r") as f:
                        if self.phase_boost > 1.0:
                            ep_actions = np.asarray(f["actions"][:], dtype=np.float32)
                        if "intervention_mask" in f:
                            ep_mask = np.asarray(f["intervention_mask"][:], dtype=np.bool_)
            has_step_mask = ep_mask is not None and bool(ep_mask.any())
            for t in range(meta.num_steps):
                if has_step_mask and ep_mask is not None:
                    w = meta.weight if bool(ep_mask[t]) else 1.0
                else:
                    w = meta.weight
                if self.phase_boost > 1.0 and ep_actions is not None:
                    if meta.skill == "carry":
                        drive_norm = float(np.linalg.norm(ep_actions[t, 22:25]))
                        if drive_norm < 0.03:
                            w *= self.phase_boost
                    elif meta.skill == "place":
                        if t >= int(0.25 * meta.num_steps):
                            w *= self.phase_boost
                    elif meta.skill == "pick":
                        if min(float(ep_actions[t, 18]), float(ep_actions[t, 19])) < 0.95 or t >= int(0.30 * meta.num_steps):
                            w *= self.phase_boost
                self._index.append((ep_idx, t))
                self._weights.append(w)
        # Per-worker lazy HDF5 file handle cache (safe across DataLoader worker forks).
        self._handles: dict[int, h5py.File] = {}

    @property
    def sample_weights(self) -> list[float]:
        return self._weights

    def __len__(self) -> int:
        return len(self._index)

    def _get_handle(self, ep_idx: int) -> h5py.File:
        h = self._handles.get(ep_idx)
        if h is None or not h.id.valid:
            h = h5py.File(self.episodes[ep_idx].path, "r")
            self._handles[ep_idx] = h
        return h

    def _augment_rgb(self, img: torch.Tensor) -> torch.Tensor:
        """Geometry-preserving Sim2Real photometric augmentation on a (3, H, W) tensor in [0, 1]."""
        # Brightness + contrast + saturation + gamma + per-channel white balance jitter.
        brightness = float(torch.empty(1).uniform_(-0.18, 0.18).item())
        contrast = float(torch.empty(1).uniform_(0.78, 1.22).item())
        saturation = float(torch.empty(1).uniform_(0.75, 1.25).item())
        gamma = float(torch.empty(1).uniform_(0.82, 1.22).item())
        channel_gain = torch.empty(3, 1, 1).uniform_(0.86, 1.14)

        out = img.clamp(1e-4, 1.0).pow(gamma)
        luma = (0.299 * out[0] + 0.587 * out[1] + 0.114 * out[2]).unsqueeze(0)
        out = luma + (out - luma) * saturation
        mean = out.mean(dim=(1, 2), keepdim=True)
        out = (out - mean) * contrast + mean + brightness
        out = out * channel_gain

        # Smooth 2D illumination gradient simulating overhead office light & shadow shifts.
        if float(torch.rand(1).item()) < 0.5:
            _, h, w = out.shape
            gx = float(torch.empty(1).uniform_(-0.10, 0.10).item())
            gy = float(torch.empty(1).uniform_(-0.10, 0.10).item())
            ramp_x = torch.linspace(-0.5, 0.5, w, dtype=out.dtype).view(1, 1, w)
            ramp_y = torch.linspace(-0.5, 0.5, h, dtype=out.dtype).view(1, h, 1)
            out = out + gx * ramp_x + gy * ramp_y

        if float(torch.rand(1).item()) < 0.6:
            sigma = float(torch.empty(1).uniform_(0.005, 0.020).item())
            out = out + torch.randn_like(out) * sigma
        return out.clamp_(0.0, 1.0)

    def _augment_depth_mm(self, depth_mm: NDArray[np.uint16]) -> NDArray[np.uint16]:
        """Inject realistic RealSense depth bias, noise, specular holes, and transient dropouts."""
        # Rare full depth-frame dropout teaches RGB + wrist fallback if RealSense hiccups.
        if float(np.random.random()) < 0.03:
            return np.zeros_like(depth_mm)
        d = depth_mm.astype(np.float32)
        valid = d > 0.0
        bias_mm = float(np.random.uniform(-10.0, 10.0))
        sigma_mm = float(np.random.uniform(0.0, 5.5))
        if sigma_mm > 0.0:
            d = np.where(valid, np.maximum(0.0, d + bias_mm + np.random.normal(0.0, sigma_mm, d.shape)), 0.0)
        else:
            d = np.where(valid, np.maximum(0.0, d + bias_mm), 0.0)
        drop_p = float(np.random.uniform(0.0, 0.08))
        if drop_p > 0.0:
            d = np.where(np.random.random(d.shape) < drop_p, 0.0, d)
        # Small rectangular specular/glossy depth cutouts.
        if float(np.random.random()) < 0.30:
            h, w = d.shape
            for _ in range(int(np.random.randint(1, 3))):
                rh = int(np.random.randint(6, max(7, h // 6)))
                rw = int(np.random.randint(6, max(7, w // 6)))
                y0 = int(np.random.randint(0, max(1, h - rh)))
                x0 = int(np.random.randint(0, max(1, w - rw)))
                d[y0 : y0 + rh, x0 : x0 + rw] = 0.0
        return np.clip(np.rint(d), 0.0, 65535.0).astype(np.uint16)

    def __getitem__(self, idx: int) -> dict[str, torch.Tensor]:
        ep_idx, t = self._index[idx]
        hist_steps = self.proprio_history_steps
        hist_stride = self.proprio_history_stride
        hist_indices = [
            max(0, t - (hist_steps - 1 - k) * hist_stride) for k in range(hist_steps)
        ]
        if self._ram_cache is not None:
            ep = self._ram_cache[ep_idx]
            head_rgb_np = ep.head_rgb[t]
            head_depth_np = ep.head_depth_mm[t]
            left_rgb_np = ep.left_wrist_rgb[t]
            right_rgb_np = ep.right_wrist_rgb[t]
            proprio_np = (
                ep.proprio[t].copy()
                if hist_steps == 1
                else ep.proprio[hist_indices].copy()
            )
            goal_np = ep.goal
            goal_uv_np = (
                ep.goal_uv[t].copy()
                if ep.goal_uv is not None
                else np.array([-1.0, -1.0], dtype=np.float32)
            )
            ep_actions = ep.actions
            num_steps = ep_actions.shape[0]
        else:
            f = self._get_handle(ep_idx)
            head_rgb_np = np.asarray(f["head_rgb"][t], dtype=np.uint8)
            head_depth_np = np.asarray(f["head_depth_mm"][t], dtype=np.uint16)
            left_rgb_np = np.asarray(f["left_wrist_rgb"][t], dtype=np.uint8)
            right_rgb_np = np.asarray(f["right_wrist_rgb"][t], dtype=np.uint8)
            if self._target_hw is not None:
                head_rgb_np = _resize_rgb_hwc(head_rgb_np, self._target_hw)
                head_depth_np = _resize_depth_hw(head_depth_np, self._target_hw)
                left_rgb_np = _resize_rgb_hwc(left_rgb_np, self._target_hw)
                right_rgb_np = _resize_rgb_hwc(right_rgb_np, self._target_hw)
            if hist_steps == 1:
                proprio_np = np.asarray(f["proprio"][t], dtype=np.float32)
            else:
                p_dset = f["proprio"]
                proprio_np = np.stack(
                    [np.asarray(p_dset[i], dtype=np.float32) for i in hist_indices], axis=0
                )
            goal_np = np.asarray(f["goal"][:], dtype=np.float32)
            goal_uv_np = (
                np.asarray(f["goal_uv"][t], dtype=np.float32)
                if "goal_uv" in f
                else np.array([-1.0, -1.0], dtype=np.float32)
            )
            ep_actions = f["actions"]
            num_steps = int(ep_actions.shape[0])

        # Slice future action chunk [t .. t + chunk_size - 1] with tail padding.
        end = min(t + self.chunk_size, num_steps)
        valid_len = end - t
        raw_slice = np.asarray(ep_actions[t:end], dtype=np.float32)

        actions_cont = np.empty((self.chunk_size, CONTINUOUS_ACTION_DIM), dtype=np.float32)
        actions_done = np.zeros((self.chunk_size,), dtype=np.float32)
        is_pad = np.zeros((self.chunk_size,), dtype=np.bool_)

        actions_cont[:valid_len] = raw_slice[:, :CONTINUOUS_ACTION_DIM]
        actions_done[:valid_len] = raw_slice[:, CONTINUOUS_ACTION_DIM]
        if valid_len < self.chunk_size:
            last_cont = raw_slice[-1, :CONTINUOUS_ACTION_DIM].copy()
            # Zero drive on padded post-completion tail while holding final pose & done=1.
            last_cont[22:25] = 0.0
            actions_cont[valid_len:] = last_cont
            actions_done[valid_len:] = 1.0
            is_pad[valid_len:] = True

        if self.raw_tensors:
            actions_cont_norm = (
                actions_cont - self.normalizer.action_mean[None, :]
            ) / self.normalizer.action_std[None, :]
            return {
                "head_rgb": torch.from_numpy(np.ascontiguousarray(head_rgb_np)),
                "head_depth_mm": torch.from_numpy(
                    np.ascontiguousarray(head_depth_np, dtype=np.int32)
                ),
                "left_wrist_rgb": torch.from_numpy(np.ascontiguousarray(left_rgb_np)),
                "right_wrist_rgb": torch.from_numpy(np.ascontiguousarray(right_rgb_np)),
                "proprio": torch.from_numpy(np.ascontiguousarray(proprio_np, dtype=np.float32)),
                "goal": torch.from_numpy(
                    np.ascontiguousarray(goal_np, dtype=np.float32).reshape(GOAL_DIM)
                ),
                "goal_uv": torch.from_numpy(np.ascontiguousarray(goal_uv_np, dtype=np.float32)),
                "actions_cont": torch.from_numpy(actions_cont_norm.astype(np.float32, copy=False)),
                "actions_done": torch.from_numpy(actions_done),
                "is_pad": torch.from_numpy(is_pad),
            }

        if self.augment:
            head_depth_np = self._augment_depth_mm(head_depth_np)
            if self.proprio_noise_std > 0.0:
                proprio_np = proprio_np + np.random.normal(
                    0.0, self.proprio_noise_std, size=proprio_np.shape
                ).astype(np.float32)
                # Small constant kinematic/calibration bias across the history window
                # forces closed-loop visual reliance instead of proprio memorization.
                grip_bias = np.random.normal(0.0, 0.002, size=(6,)).astype(np.float32)
                shaft_bias = np.random.normal(0.0, 0.04, size=(2,)).astype(np.float32)
                if proprio_np.ndim == 2:
                    proprio_np[:, 0:6] += grip_bias[None, :]
                    proprio_np[:, 20:22] += shaft_bias[None, :]
                else:
                    proprio_np[0:6] += grip_bias
                    proprio_np[20:22] += shaft_bias

        # Normalize proprioception and continuous actions using saved dataset stats.
        if proprio_np.ndim == 2:
            proprio_norm = (
                proprio_np - self.normalizer.proprio_mean[None, :]
            ) / self.normalizer.proprio_std[None, :]
        else:
            proprio_norm = (proprio_np - self.normalizer.proprio_mean) / self.normalizer.proprio_std
        actions_cont_norm = (
            actions_cont - self.normalizer.action_mean[None, :]
        ) / self.normalizer.action_std[None, :]

        # Convert images to float32 CHW tensors in [0, 1].
        head_rgb_t = torch.from_numpy(head_rgb_np).permute(2, 0, 1).float().div_(255.0)
        left_rgb_t = torch.from_numpy(left_rgb_np).permute(2, 0, 1).float().div_(255.0)
        right_rgb_t = torch.from_numpy(right_rgb_np).permute(2, 0, 1).float().div_(255.0)

        if self.augment:
            head_rgb_t = self._augment_rgb(head_rgb_t)
            left_rgb_t = self._augment_rgb(left_rgb_t)
            right_rgb_t = self._augment_rgb(right_rgb_t)

        head_depth_t = torch.from_numpy(depth_mm_to_channels(head_depth_np))  # (2, H, W)
        if self.use_spatial_goal:
            uv_pair: tuple[float, float] | None = (
                (float(goal_uv_np[0]), float(goal_uv_np[1]))
                if (goal_uv_np[0] >= 0.0 and goal_uv_np[1] >= 0.0)
                else None
            )
            if self.augment and uv_pair is not None:
                if float(np.random.random()) < 0.15:
                    uv_pair = None
                else:
                    uv_pair = (
                        float(np.clip(uv_pair[0] + np.random.normal(0.0, 0.028), 0.0, 1.0)),
                        float(np.clip(uv_pair[1] + np.random.normal(0.0, 0.036), 0.0, 1.0)),
                    )
            sigma = float(np.random.uniform(0.032, 0.065)) if self.augment else 0.045
            gmap_t = torch.from_numpy(
                render_spatial_goal_heatmap_np(
                    uv_pair, (head_rgb_np.shape[1], head_rgb_np.shape[0]), sigma_norm=sigma
                )
            )
            head_rgbd_t = torch.cat([head_rgb_t, head_depth_t, gmap_t], dim=0)  # (6, H, W)
        else:
            head_rgbd_t = torch.cat([head_rgb_t, head_depth_t], dim=0)  # (5, H, W)

        return {
            "head_rgbd": head_rgbd_t,
            "left_wrist_rgb": left_rgb_t,
            "right_wrist_rgb": right_rgb_t,
            "proprio": torch.from_numpy(proprio_norm.astype(np.float32, copy=False)),
            "goal": torch.from_numpy(goal_np.astype(np.float32, copy=False).reshape(GOAL_DIM)),
            "actions_cont": torch.from_numpy(actions_cont_norm.astype(np.float32, copy=False)),
            "actions_done": torch.from_numpy(actions_done),
            "is_pad": torch.from_numpy(is_pad),
        }
