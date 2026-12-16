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

"""Shared online chunk-policy training and serving runtime (1-GPU gated or multi-GPU split)."""

from __future__ import annotations

from collections.abc import Iterator
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import dataclass
import errno
import io
import ipaddress
import os
from pathlib import Path
import select
import socket
import ssl
import threading
import time
from typing import Any, cast

import numpy as np
from numpy.typing import NDArray
import torch
from torch.amp.autocast_mode import autocast
from torch.amp.grad_scaler import GradScaler

from dimos.imitation.live.client import read_local_token
from dimos.imitation.live.episode import ReplayBuffer, bc_rows, policy_rows
from dimos.inference.chunking import SmoothingKind, pick_candidate, smooth_chunks
from dimos.inference.wire import recv_frame, send_frame
from dimos.training.online.spec import OnlineModelSpec, PrecisionMode
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


@dataclass(frozen=True)
class OnlineRuntimeConfig:
    """Hyperparameters for :class:`OnlineChunkRuntime`."""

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
    infer_device: str | None = None
    train_device: str | None = None
    sync_every: int = 1
    split_inference_replica: bool = False
    drq_pad: int = 0
    include_policy: bool = False
    human_weight: int = 4
    policy_mask_s: float = 1.5
    frozen: bool = False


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


def _resolve_amp_dtype(device: torch.device, precision: PrecisionMode) -> torch.dtype | None:
    if device.type != "cuda":
        return None
    if precision == "auto":
        return torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16
    if precision == "bf16":
        return torch.bfloat16
    if precision == "fp16":
        return torch.float16
    return None


def _copy_tensor_to_device(tensor: torch.Tensor, device: torch.device) -> torch.Tensor:
    detached = tensor.detach()
    if detached.device.type == "cuda" and device.type == "cuda" and detached.device != device:
        # Stage cross-GPU copies via CPU: some PCIe multi-GPU topologies report P2P support
        # while silently dropping direct GPU-to-GPU writes.
        return detached.to(device="cpu", copy=True).to(device=device)
    return detached.to(device=device, copy=True)


def _copy_state_to_device(state: dict[str, Any], device: torch.device) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for key, val in state.items():
        if isinstance(val, torch.Tensor):
            out[key] = _copy_tensor_to_device(val, device)
        elif isinstance(val, dict):
            out[key] = _copy_state_to_device(val, device)
        else:
            out[key] = val
    return out


def _snapshot_cpu(obj: Any) -> Any:
    """Recursively copy all tensors in a state dict to CPU so serialization never races."""
    if isinstance(obj, torch.Tensor):
        return obj.detach().to(device="cpu", copy=True)
    if isinstance(obj, dict):
        return {key: _snapshot_cpu(val) for key, val in obj.items()}
    if isinstance(obj, list):
        return [_snapshot_cpu(item) for item in obj]
    if isinstance(obj, tuple):
        return tuple(_snapshot_cpu(item) for item in obj)
    return obj


def _pack_state_for_wire(state: dict[str, Any], *, half: bool) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for key, val in state.items():
        if isinstance(val, torch.Tensor):
            tensor = val.detach().to(device="cpu", copy=True)
            if half and tensor.is_floating_point():
                tensor = tensor.to(torch.bfloat16)
            out[key] = tensor
        elif isinstance(val, dict):
            out[key] = _pack_state_for_wire(val, half=half)
        else:
            out[key] = val
    return out


def serialize_trainable_state(state: dict[str, Any], *, half: bool = True) -> bytes:
    """Serialize trainable weights (no optimizer state) to compact bytes (bf16 when ``half=True``)."""
    buf = io.BytesIO()
    torch.save(_pack_state_for_wire(state, half=half), buf)
    return buf.getvalue()


def deserialize_trainable_state(
    raw: bytes, map_location: torch.device | str = "cpu"
) -> dict[str, Any]:
    """Deserialize compact trainable weights produced by :func:`serialize_trainable_state`."""
    loaded = torch.load(io.BytesIO(raw), map_location=map_location, weights_only=True)
    return cast("dict[str, Any]", loaded)


class OnlineChunkRuntime:
    """Algorithm-agnostic online learner wrapping any :class:`OnlineModelSpec`.

    Supports both:
    - **1-GPU shared mode:** ``InferenceGate`` pauses training microbatches around
      incoming 20 Hz queries under a shared ``gpu_lock``.
    - **Multi-GPU split mode (``infer_device != train_device``):** a dedicated
      inference replica runs lock-free against training while trainable weights are
      synced every ``sync_every`` optimizer steps.
    """

    def __init__(
        self,
        model: OnlineModelSpec,
        spec: dict[str, Any],
        norm: dict[str, Any],
        config: OnlineRuntimeConfig,
    ) -> None:
        self.model = model
        self.spec = spec
        self.norm = norm
        self.config = config
        self.horizon = int(spec["chunk"])
        self.execute = int(spec["execute"])
        self.dim = int(spec["dim"])
        shape = spec["image_shape"]
        self.image_shape = (int(shape[0]), int(shape[1]), int(shape[2]))

        torch.manual_seed(config.seed)
        default_dev = (
            torch.device(config.device)
            if config.device is not None
            else (torch.device("cuda:0") if torch.cuda.is_available() else torch.device("cpu"))
        )
        self.train_device = (
            torch.device(config.train_device) if config.train_device is not None else default_dev
        )
        self.infer_device = (
            torch.device(config.infer_device) if config.infer_device is not None else default_dev
        )
        self.device = self.train_device
        self.split_devices = config.split_inference_replica or (
            self.infer_device != self.train_device
        )

        for dev in (self.train_device, self.infer_device):
            if dev.type == "cuda":
                torch.backends.cudnn.benchmark = True
                torch.backends.cuda.matmul.allow_tf32 = True
                torch.backends.cudnn.allow_tf32 = True

        self.train_amp_dtype = _resolve_amp_dtype(self.train_device, config.precision)
        self.infer_amp_dtype = _resolve_amp_dtype(self.infer_device, config.precision)
        self.amp_dtype = self.train_amp_dtype

        self.frozen = bool(config.frozen)
        self.model.prepare_device(self.train_device)
        if self.frozen:
            self.model.eval()
        set_norm = getattr(self.model, "set_norm", None)
        if callable(set_norm):
            set_norm(norm)
        self.optimizers: dict[str, torch.optim.Optimizer] = (
            {} if self.frozen else self.model.make_optimizers()
        )
        use_scaler = (
            not self.frozen
            and self.train_device.type == "cuda"
            and self.train_amp_dtype == torch.float16
        )
        self.scaler = GradScaler("cuda", enabled=use_scaler)

        self.infer_model: OnlineModelSpec = (
            self.model.clone_for_inference(self.infer_device) if self.split_devices else self.model
        )

        self.act_mean = torch.tensor(
            norm["action"]["mean"], device=self.infer_device, dtype=torch.float32
        )
        self.act_std = torch.tensor(
            norm["action"]["std"], device=self.infer_device, dtype=torch.float32
        )
        self.q_mean = torch.tensor(
            norm["qpos"]["mean"], device=self.infer_device, dtype=torch.float32
        )
        self.q_std = torch.tensor(
            norm["qpos"]["std"], device=self.infer_device, dtype=torch.float32
        )

        self.rows = ReplayBuffer(seed=config.seed + 3)
        self._episode_row_counts: list[int] = []
        self.lock = threading.Lock()
        self.gpu_lock = threading.Lock()
        self.infer_lock = threading.Lock() if self.split_devices else self.gpu_lock
        self._save_lock = threading.Lock()
        self.gate = InferenceGate()
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.next_batch: Future[dict[str, NDArray[Any]] | None] | None = None
        self.updates = 0
        self.weight_syncs = 0

        logger.info(
            "online chunk runtime ready",
            model=type(self.model).__name__,
            train_device=str(self.train_device),
            infer_device=str(self.infer_device),
            split_devices=self.split_devices,
            frozen=self.frozen,
            amp=str(self.train_amp_dtype),
            batch=config.batch,
            micro=config.micro,
            dim=self.dim,
            image_shape=self.image_shape,
        )
        self._warmup()

    @property
    def num_rows(self) -> int:
        return len(self.rows)

    @contextmanager
    def _amp_ctx(self, device: torch.device, amp_dtype: torch.dtype | None) -> Iterator[None]:
        if device.type == "cuda" and amp_dtype is not None:
            with autocast("cuda", dtype=amp_dtype):
                yield
        else:
            yield

    def _sync_infer_replica(self) -> None:
        if not self.split_devices:
            return
        with self.gpu_lock:
            if self.train_device.type == "cuda":
                torch.cuda.synchronize(self.train_device)
            copied = _copy_state_to_device(self.model.trainable_state_dict(), self.infer_device)
        with self.infer_lock:
            self.infer_model.load_trainable_state_dict(copied)
            self.infer_model.eval()
            if self.infer_device.type == "cuda":
                torch.cuda.synchronize(self.infer_device)
            self.weight_syncs += 1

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
        if self.frozen:
            if self.infer_device.type == "cuda":
                torch.cuda.synchronize(self.infer_device)
            return
        micro = min(self.config.micro, 4) if self.train_device.type == "cpu" else self.config.micro
        dummy: dict[str, NDArray[Any]] = {
            "images": np.zeros((micro, height, width, channels), dtype=np.uint8),
            "qpos": np.zeros((micro, self.dim), dtype=np.float32),
            "actions": np.zeros((micro, self.horizon, self.dim), dtype=np.float32),
            "valid": np.ones((micro, self.horizon), dtype=np.float32),
        }
        with self.gpu_lock:
            for opt in self.optimizers.values():
                opt.zero_grad(set_to_none=True)
            loss = self._micro_loss(dummy)
            loss.backward()  # type: ignore[no-untyped-call]
            for opt in self.optimizers.values():
                opt.zero_grad(set_to_none=True)
            if self.train_device.type == "cuda":
                torch.cuda.synchronize(self.train_device)

    def _micro_loss(self, shard: dict[str, NDArray[Any]]) -> torch.Tensor:
        imgs = (
            torch.from_numpy(shard["images"])
            .to(self.train_device, non_blocking=True)
            .float()
            .div_(255.0)
        )
        qpos = torch.from_numpy(shard["qpos"]).to(self.train_device, non_blocking=True)
        actions = torch.from_numpy(shard["actions"]).to(self.train_device, non_blocking=True)
        valid = (
            torch.from_numpy(shard["valid"]).to(self.train_device, non_blocking=True).unsqueeze(-1)
        )
        with self._amp_ctx(self.train_device, self.train_amp_dtype):
            return self.model.loss(imgs, qpos, actions, valid)

    def add_episode(self, ep: dict[str, Any]) -> int:
        """Add human/replay (and optional masked policy) rows from a successful episode."""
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
        """Predict ``K`` chunks, align lag, apply polynomial smoothing, and safety-filter."""
        received = time.monotonic()
        k_samples = self.config.candidates

        def _run_forward() -> NDArray[np.float64]:
            self.infer_model.eval()
            img = torch.from_numpy(arrays["images"]).to(self.infer_device).float().div_(255.0)
            img = img.unsqueeze(0).permute(0, 3, 1, 2).contiguous()
            qpos = torch.from_numpy(arrays["qpos"]).to(self.infer_device).float()
            q_norm = ((qpos - self.q_mean) / self.q_std).unsqueeze(0)
            with self._amp_ctx(self.infer_device, self.infer_amp_dtype):
                chunks_norm = self.infer_model.predict_chunks(img, q_norm, k_samples)
            raw_np = (
                (chunks_norm * self.act_std + self.act_mean)
                .detach()
                .cpu()
                .numpy()
                .astype(np.float64)
            )
            if not self.split_devices and not self.frozen:
                self.infer_model.train()
            return raw_np

        if self.split_devices:
            with self.infer_lock:
                raw_np = _run_forward()
        else:
            with self.gate.inference():
                with self.gpu_lock:
                    raw_np = _run_forward()

        delay = int(header["delay"])
        rate = float(self.spec["rate"])
        if not self.split_devices:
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
        if self.frozen or len(self.rows) < self.config.min_rows:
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
        if self.frozen:
            raise RuntimeError("cannot run training step on a frozen OnlineChunkRuntime")
        total_samples = len(next(iter(batch.values())))
        micro = min(self.config.micro, total_samples)
        with self.gpu_lock:
            for opt in self.optimizers.values():
                opt.zero_grad(set_to_none=True)

        weighted_loss = 0.0
        for offset in range(0, total_samples, micro):
            if stop_event is not None and stop_event.is_set():
                return None
            if not self.split_devices:
                self.gate.wait()
            if stop_event is not None and stop_event.is_set():
                return None
            shard_end = min(offset + micro, total_samples)
            shard = {key: arr[offset:shard_end] for key, arr in batch.items()}
            weight = float(shard_end - offset) / float(total_samples)
            t0 = time.perf_counter()
            with self.gpu_lock:
                self.model.train()
                loss = self._micro_loss(shard)
                self.scaler.scale(loss * weight).backward()  # type: ignore[no-untyped-call]
                if self.train_device.type == "cuda":
                    torch.cuda.synchronize(self.train_device)
                weighted_loss += float(loss.detach().item()) * weight
            if not self.split_devices:
                self.gate.timed(time.perf_counter() - t0)

        if stop_event is not None and stop_event.is_set():
            return None
        if not self.split_devices:
            self.gate.wait()
        if stop_event is not None and stop_event.is_set():
            return None
        with self.gpu_lock:
            for opt in self.optimizers.values():
                self.scaler.step(opt)
            self.scaler.update()
            if self.train_device.type == "cuda":
                torch.cuda.synchronize(self.train_device)
            self.updates += 1

        if self.split_devices and self.updates % max(1, self.config.sync_every) == 0:
            self._sync_infer_replica()
        return weighted_loss

    def save_checkpoint(self, run_dir: Path) -> Path:
        """Atomically save only trainable weights, optimizer states, and update counter."""
        with self._save_lock:
            with self.gate.inference():
                with self.gpu_lock:
                    if self.train_device.type == "cuda":
                        torch.cuda.synchronize(self.train_device)
                    trainable = _snapshot_cpu(self.model.trainable_state_dict())
                    optimizers = {
                        opt_name: _snapshot_cpu(opt.state_dict())
                        for opt_name, opt in self.optimizers.items()
                    }
                    payload: dict[str, Any] = {
                        "model_type": type(self.model).__name__,
                        "model": trainable,
                        "optimizers": optimizers,
                        "updates": int(self.updates),
                        "norm": self.norm,
                        "spec": self.spec,
                    }
                    # Preserve top-level v1 keys when saving LiveDiffusionModel.
                    if "encoder" in trainable and "denoiser" in trainable:
                        payload["encoder"] = trainable["encoder"]
                        payload["denoiser"] = trainable["denoiser"]
                    if "opt_enc" in optimizers and "opt_den" in optimizers:
                        payload["opt_enc"] = optimizers["opt_enc"]
                        payload["opt_den"] = optimizers["opt_den"]
            dst = run_dir / "checkpoint.pt"
            tmp = dst.with_suffix(".pt.tmp")
            torch.save(payload, tmp)
            os.replace(tmp, dst)
            return dst

    def load_checkpoint(self, path: Path, *, weights_only_init: bool = False) -> bool:
        """Load trainable weights (and optimizer states unless frozen or ``weights_only_init=True``)."""
        if not path.exists():
            return False
        skip_optimizers = self.frozen or weights_only_init
        map_location: torch.device | str = "cpu" if skip_optimizers else self.train_device
        ckpt = torch.load(path, map_location=map_location, weights_only=True)
        if not isinstance(ckpt, dict):
            raise ValueError(f"invalid checkpoint payload in {path}: expected dict")
        model_state = ckpt["model"] if "model" in ckpt else ckpt
        with self.gpu_lock:
            self.model.load_trainable_state_dict(model_state)
            set_norm = getattr(self.model, "set_norm", None)
            if callable(set_norm):
                set_norm(self.norm)
            if self.frozen:
                self.model.eval()
            if not skip_optimizers:
                saved_opts = ckpt.get("optimizers", {})
                for name, opt in self.optimizers.items():
                    if name in saved_opts:
                        opt.load_state_dict(saved_opts[name])
                    elif name in ckpt:
                        opt.load_state_dict(ckpt[name])
            self.updates = 0 if weights_only_init else int(ckpt.get("updates", 0))
        if self.split_devices:
            self._sync_infer_replica()
        return True

    def export_trainable_bytes(self, *, half: bool = True) -> tuple[bytes, int]:
        """Export only trainable weights (no optimizer/frozen base) as compact bytes for remote sync."""
        with self.gate.inference():
            with self.gpu_lock:
                if self.train_device.type == "cuda":
                    torch.cuda.synchronize(self.train_device)
                packed = _pack_state_for_wire(self.model.trainable_state_dict(), half=half)
                upd = self.updates
        buf = io.BytesIO()
        torch.save(packed, buf)
        return buf.getvalue(), upd

    def import_trainable_bytes(self, raw: bytes, *, updates: int | None = None) -> None:
        """Hot-swap trainable weights received from a remote trainer into the local inference model."""
        state = deserialize_trainable_state(raw, map_location=self.infer_device)
        with self.infer_lock:
            self.infer_model.load_trainable_state_dict(state)
            set_norm = getattr(self.infer_model, "set_norm", None)
            if callable(set_norm):
                set_norm(self.norm)
            self.infer_model.eval()
            if self.infer_device.type == "cuda":
                torch.cuda.synchronize(self.infer_device)
            if updates is not None:
                self.updates = int(updates)
            self.weight_syncs += 1

    def close(self) -> None:
        self.pool.shutdown(wait=False)


def _is_loopback_host(host: str) -> bool:
    stripped = host.strip().strip("[]")
    if stripped.lower() == "localhost":
        return True
    try:
        return ipaddress.ip_address(stripped).is_loopback
    except ValueError:
        return False


class RemoteWeightSyncClient:
    """Background client pulling compact trainable weights from a remote cloud/LAN trainer.

    Enables ``local infer (~5 ms) + remote cloud training`` when network RTT is too high
    for 20 Hz closed-loop remote inference (e.g., cross-region Colab/AWS/Cortex).
    """

    def __init__(
        self,
        address: str,
        token: str,
        hello: dict[str, Any],
        target: OnlineChunkRuntime,
        *,
        half: bool = True,
        timeout_s: float = 10.0,
        tls: bool = False,
        tls_ca: str | Path | None = None,
        allow_insecure_remote: bool = False,
    ) -> None:
        host, port_s = address.rsplit(":", 1)
        self._host = host.strip().strip("[]")
        self._port = int(port_s)
        self._token = token
        self._hello = hello
        self._target = target
        self._half = half
        self._timeout_s = timeout_s
        self._tls = bool(tls or tls_ca is not None)
        self._tls_ca = tls_ca
        self._allow_insecure_remote = bool(allow_insecure_remote)
        self._sock: socket.socket | None = None
        self._connecting_sock: socket.socket | None = None
        self._sock_lock = threading.Lock()
        self._last_updates = -1
        self._server_generation: str | None = None
        self.last_sync_bytes = 0
        self.last_sync_ms = 0.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def _set_connecting_sock(self, sock: socket.socket) -> None:
        with self._sock_lock:
            if self._stop.is_set():
                raise ConnectionError("weight sync stopped")
            self._connecting_sock = sock

    def _complete_tls_handshake(self, wrapped: ssl.SSLSocket, deadline: float) -> None:
        wrapped.setblocking(False)
        while not self._stop.is_set():
            try:
                wrapped.do_handshake()
                wrapped.settimeout(self._timeout_s)
                return
            except ssl.SSLWantReadError:
                wait_read, wait_write = True, False
            except ssl.SSLWantWriteError:
                wait_read, wait_write = False, True
            except (OSError, ValueError) as exc:
                if self._stop.is_set():
                    raise ConnectionError("weight sync stopped") from exc
                raise
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError("weight sync TLS handshake timed out")
            try:
                select.select(
                    [wrapped] if wait_read else [],
                    [wrapped] if wait_write else [],
                    [],
                    min(0.1, remaining),
                )
            except (OSError, ValueError) as exc:
                raise ConnectionError("weight sync socket closed") from exc
        raise ConnectionError("weight sync stopped")

    def _wait_readable(self, sock: socket.socket, deadline: float) -> None:
        if isinstance(sock, ssl.SSLSocket) and sock.pending() > 0:
            return
        while not self._stop.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("weight sync timed out")
            try:
                readable, _, _ = select.select([sock], [], [], min(0.1, remaining))
            except (OSError, ValueError) as exc:
                raise ConnectionError("weight sync socket closed") from exc
            if readable:
                return
        raise ConnectionError("weight sync stopped")

    def _connect_tcp(self, deadline: float) -> socket.socket:
        if self._stop.is_set():
            raise ConnectionError("weight sync stopped")
        infos = socket.getaddrinfo(self._host, self._port, 0, socket.SOCK_STREAM)
        if not infos:
            raise OSError(f"getaddrinfo returned no addresses for {self._host}:{self._port}")
        last_exc: OSError | None = None
        for af, socktype, proto, _canonname, sa in infos:
            if self._stop.is_set():
                raise ConnectionError("weight sync stopped")
            if deadline - time.monotonic() <= 0.0:
                raise (
                    last_exc
                    if last_exc is not None
                    else TimeoutError("weight sync connect timed out")
                )
            sock = socket.socket(af, socktype, proto)
            try:
                self._set_connecting_sock(sock)
                sock.setblocking(False)
                err = sock.connect_ex(sa)
                if err in (errno.EINPROGRESS, errno.EALREADY, errno.EWOULDBLOCK, errno.EINTR):
                    while not self._stop.is_set():
                        remaining = deadline - time.monotonic()
                        if remaining <= 0.0:
                            raise TimeoutError("weight sync connect timed out")
                        try:
                            _, writable, exceptional = select.select(
                                [], [sock], [sock], min(0.1, remaining)
                            )
                        except (OSError, ValueError) as exc:
                            if self._stop.is_set():
                                raise ConnectionError("weight sync stopped") from exc
                            raise ConnectionError("weight sync socket closed") from exc
                        if self._stop.is_set():
                            raise ConnectionError("weight sync stopped")
                        if writable or exceptional:
                            err = sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
                            break
                    else:
                        raise ConnectionError("weight sync stopped")
                if self._stop.is_set():
                    raise ConnectionError("weight sync stopped")
                if err != 0:
                    raise OSError(err, os.strerror(err))
                sock.settimeout(self._timeout_s)
                return sock
            except Exception as exc:
                with self._sock_lock:
                    if self._connecting_sock is sock:
                        self._connecting_sock = None
                try:
                    sock.close()
                except OSError:
                    pass
                if self._stop.is_set():
                    raise ConnectionError("weight sync stopped") from exc
                if isinstance(exc, OSError):
                    last_exc = exc
                    continue
                raise
        if last_exc is not None:
            raise last_exc
        raise OSError(f"failed to connect to {self._host}:{self._port}")

    def _ensure_connected(self) -> socket.socket:
        with self._sock_lock:
            if self._stop.is_set():
                raise ConnectionError("weight sync stopped")
            if self._sock is not None:
                return self._sock
        is_loopback = _is_loopback_host(self._host)
        effective_token = self._token
        if not effective_token and is_loopback:
            effective_token = read_local_token(self._port)
        if not is_loopback and not self._tls and not self._allow_insecure_remote:
            raise ValueError(
                "Refusing unencrypted remote TCP weight sync; use an SSH tunnel to 127.0.0.1, "
                "enable tls=True, or set allow_insecure_remote=True on a trusted private LAN"
            )
        if not is_loopback and not effective_token:
            raise ValueError("Refusing unauthenticated remote TCP weight sync; set LI_TOKEN")
        sock = self._connect_tcp(time.monotonic() + self._timeout_s)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            if self._tls:
                ctx = ssl.create_default_context(
                    cafile=str(Path(self._tls_ca).expanduser())
                    if self._tls_ca is not None
                    else None
                )
                ctx.minimum_version = ssl.TLSVersion.TLSv1_2
                wrapped = ctx.wrap_socket(
                    sock,
                    server_hostname=self._host,
                    do_handshake_on_connect=False,
                )
                sock = wrapped
                self._set_connecting_sock(sock)
                self._complete_tls_handshake(wrapped, time.monotonic() + self._timeout_s)
            send_frame(sock, {"op": "hello", "token": effective_token, **self._hello})
            deadline = time.monotonic() + self._timeout_s
            self._wait_readable(sock, deadline)
            reply, _ = recv_frame(sock, deadline=deadline)
            if "error" in reply:
                raise RuntimeError(str(reply["error"]))
            with self._sock_lock:
                self._connecting_sock = None
                if self._stop.is_set():
                    raise ConnectionError("weight sync stopped")
                self._sock = sock
        except Exception:
            with self._sock_lock:
                self._connecting_sock = None
            sock.close()
            raise
        # Reset version tracking on every fresh connection so a learner restart from an
        # older or frozen checkpoint never stalls weight pulls.
        self._last_updates = -1
        gen = reply.get("generation")
        self._server_generation = str(gen) if gen is not None else None
        return sock

    def pull_once(self) -> bool:
        """Pull newer trainable weights if available and hot-swap them into ``target``."""
        t0 = time.perf_counter()
        try:
            sock = self._ensure_connected()
            req_header: dict[str, Any] = {
                "op": "pull_weights",
                "since_updates": self._last_updates,
                "half": self._half,
            }
            if self._server_generation is not None:
                req_header["generation"] = self._server_generation
            send_frame(sock, req_header)
            deadline = time.monotonic() + self._timeout_s
            self._wait_readable(sock, deadline)
            reply, arrays = recv_frame(sock, deadline=deadline)
        except (ConnectionError, OSError):
            self.close_socket()
            raise
        gen = reply.get("generation")
        if gen is not None:
            self._server_generation = str(gen)
        if not reply.get("changed"):
            return False
        raw = bytes(arrays["weights"].tobytes())
        upd = int(reply.get("updates", self._last_updates))
        self._target.import_trainable_bytes(raw, updates=upd)
        self._last_updates = upd
        self.last_sync_bytes = len(raw)
        self.last_sync_ms = (time.perf_counter() - t0) * 1000.0
        return True

    def start(self, interval_s: float = 2.0) -> None:
        """Start a daemon thread pulling fresh trainable weights every ``interval_s`` seconds."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()

        def _loop() -> None:
            try:
                while not self._stop.is_set():
                    try:
                        self.pull_once()
                    except Exception as exc:
                        logger.debug("remote weight sync poll skipped", error=str(exc))
                    self._stop.wait(max(0.1, interval_s))
            finally:
                self.close_socket()

        self._thread = threading.Thread(target=_loop, daemon=True, name="OnlineWeightSync")
        self._thread.start()

    def close_socket(self) -> None:
        with self._sock_lock:
            socks = (self._sock, self._connecting_sock)
            self._sock = None
            self._connecting_sock = None
        for sock in socks:
            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except (OSError, ValueError):
                    pass
                try:
                    sock.close()
                except OSError:
                    pass
        self._last_updates = -1
        self._server_generation = None

    def stop(self) -> None:
        self._stop.set()
        self.close_socket()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=5.0)
        self.close_socket()
