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

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any

import h5py
import numpy as np
from numpy.typing import NDArray
import torch
from torch.utils.data import Dataset

from dimos.robot.unitree.g1.skill_control import SkillGoal
from examples.g1_skills.harness import DecisionRecord
from examples.g1_skills.visuomotor_codec import (
    ACTION_DIM,
    CONTINUOUS_ACTION_DIM,
    DEFAULT_IMAGE_SIZE,
    GOAL_DIM,
    PROPRIO_DIM,
    NormalizerStats,
    action_to_vec,
    depth_mm_to_channels,
    encode_goal,
    encode_observation,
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


class _LoadedEpisode:
    """In-RAM arrays for one episode when ``preload_ram=True``."""

    __slots__ = (
        "actions",
        "goal",
        "head_depth_mm",
        "head_rgb",
        "left_wrist_rgb",
        "proprio",
        "right_wrist_rgb",
    )

    def __init__(self, path: Path) -> None:
        with h5py.File(path, "r") as f:
            self.head_rgb = np.asarray(f["head_rgb"][:], dtype=np.uint8)
            self.head_depth_mm = np.asarray(f["head_depth_mm"][:], dtype=np.uint16)
            self.left_wrist_rgb = np.asarray(f["left_wrist_rgb"][:], dtype=np.uint8)
            self.right_wrist_rgb = np.asarray(f["right_wrist_rgb"][:], dtype=np.uint8)
            self.proprio = np.asarray(f["proprio"][:], dtype=np.float32)
            self.goal = np.asarray(f["goal"][:], dtype=np.float32)
            self.actions = np.asarray(f["actions"][:], dtype=np.float32)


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

        # Build flat index table (ep_idx, step_t) plus per-sample sampling weights.
        self._index: list[tuple[int, int]] = []
        self._weights: list[float] = []
        for ep_idx, meta in enumerate(self.episodes):
            for t in range(meta.num_steps):
                self._index.append((ep_idx, t))
                self._weights.append(meta.weight)

        self._ram_cache: list[_LoadedEpisode] | None = (
            [_LoadedEpisode(meta.path) for meta in self.episodes] if preload_ram else None
        )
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
        """Geometry-preserving photometric augmentation on a (3, H, W) tensor in [0, 1]."""
        # Brightness + contrast + per-channel color balance jitter.
        brightness = float(torch.empty(1).uniform_(-0.12, 0.12).item())
        contrast = float(torch.empty(1).uniform_(0.85, 1.15).item())
        channel_gain = torch.empty(3, 1, 1).uniform_(0.90, 1.10)
        mean = img.mean(dim=(1, 2), keepdim=True)
        out = (img - mean) * contrast + mean + brightness
        out = out * channel_gain
        if float(torch.rand(1).item()) < 0.5:
            out = out + torch.randn_like(out) * 0.015
        return out.clamp_(0.0, 1.0)

    def _augment_depth_mm(self, depth_mm: NDArray[np.uint16]) -> NDArray[np.uint16]:
        """Inject realistic RealSense depth bias, jitter, and pixel dropout."""
        d = depth_mm.astype(np.float32)
        valid = d > 0.0
        bias_mm = float(np.random.uniform(-6.0, 6.0))
        sigma_mm = float(np.random.uniform(0.0, 4.0))
        if sigma_mm > 0.0:
            d = np.where(valid, np.maximum(0.0, d + bias_mm + np.random.normal(0.0, sigma_mm, d.shape)), 0.0)
        else:
            d = np.where(valid, np.maximum(0.0, d + bias_mm), 0.0)
        drop_p = float(np.random.uniform(0.0, 0.05))
        if drop_p > 0.0:
            d = np.where(np.random.random(d.shape) < drop_p, 0.0, d)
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
            ep_actions = ep.actions
            num_steps = ep_actions.shape[0]
        else:
            f = self._get_handle(ep_idx)
            head_rgb_np = np.asarray(f["head_rgb"][t], dtype=np.uint8)
            head_depth_np = np.asarray(f["head_depth_mm"][t], dtype=np.uint16)
            left_rgb_np = np.asarray(f["left_wrist_rgb"][t], dtype=np.uint8)
            right_rgb_np = np.asarray(f["right_wrist_rgb"][t], dtype=np.uint8)
            if hist_steps == 1:
                proprio_np = np.asarray(f["proprio"][t], dtype=np.float32)
            else:
                p_dset = f["proprio"]
                proprio_np = np.stack(
                    [np.asarray(p_dset[i], dtype=np.float32) for i in hist_indices], axis=0
                )
            goal_np = np.asarray(f["goal"][:], dtype=np.float32)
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

        if self.augment:
            head_depth_np = self._augment_depth_mm(head_depth_np)
            if self.proprio_noise_std > 0.0:
                proprio_np = proprio_np + np.random.normal(
                    0.0, self.proprio_noise_std, size=proprio_np.shape
                ).astype(np.float32)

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
