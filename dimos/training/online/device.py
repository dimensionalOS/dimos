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

"""Empirical local GPU capability probing and local-vs-remote learner placement."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import asdict, dataclass
import time
from typing import Any, Literal

import psutil

from dimos.hosted.tags import Tag, gpu_tags
from dimos.inference.wire import DEFAULT_LEARNER_PORT
from dimos.training.online.spec import PrecisionMode
from dimos.utils.nvidia_env import Hardware, detect_hardware

OnlineComputeTier = Literal["local_train_infer", "local_infer_only", "remote_required"]
LearnerRouteKind = Literal["local", "hosted_lan", "remote", "collect_only"]

_UNIFIED_MEMORY_HARDWARE: frozenset[str] = frozenset(
    {"thor", "orin", "xavier", "nano", "darwin-apple-silicon"}
)


@dataclass(frozen=True)
class GpuProbeResult:
    """Result of an empirical startup GPU capability check for online learning."""

    tier: OnlineComputeTier
    device: str
    device_name: str
    hardware: Hardware
    unified_memory: bool
    free_mem_gb: float
    total_mem_gb: float
    infer_ms: float | None
    micro_ms: float | None
    recommended_micro: int
    recommended_precision: PrecisionMode
    reason: str

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _available_ram_gb() -> tuple[float, float]:
    vm = psutil.virtual_memory()
    return float(vm.available) / (1024.0**3), float(vm.total) / (1024.0**3)


def _classify_probe(
    *,
    device: str,
    device_name: str,
    hardware: Hardware,
    unified_memory: bool,
    free_mem_gb: float,
    total_mem_gb: float,
    infer_ms: float | None,
    micro_ms: float | None,
    precision: PrecisionMode,
    min_train_mem_gb: float = 6.0,
    min_infer_mem_gb: float = 2.0,
    max_infer_ms: float = 25.0,
    max_micro_ms: float = 40.0,
    benchmark_skipped: bool = False,
) -> GpuProbeResult:
    """Classify measured memory and latency into an online-learning compute tier."""
    if device == "cpu":
        return GpuProbeResult(
            tier="remote_required",
            device="cpu",
            device_name=device_name,
            hardware=hardware,
            unified_memory=unified_memory,
            free_mem_gb=round(free_mem_gb, 2),
            total_mem_gb=round(total_mem_gb, 2),
            infer_ms=None if infer_ms is None else round(infer_ms, 2),
            micro_ms=None if micro_ms is None else round(micro_ms, 2),
            recommended_micro=16,
            recommended_precision="fp32",
            reason="no GPU accelerator available; route online training to LAN or cloud GPU",
        )

    rec_micro = 64 if free_mem_gb >= 12.0 else 32
    if benchmark_skipped:
        if free_mem_gb >= min_train_mem_gb:
            tier: OnlineComputeTier = "local_train_infer"
            micro_choice = rec_micro
            note = f"local GPU meets VRAM budget ({free_mem_gb:.1f} GB free; benchmark skipped)"
        elif free_mem_gb >= min_infer_mem_gb:
            tier = "local_infer_only"
            micro_choice = 16
            note = (
                f"local GPU meets infer VRAM budget ({free_mem_gb:.1f} GB free; benchmark skipped)"
            )
        else:
            tier = "remote_required"
            micro_choice = 16
            note = f"local GPU below VRAM budget ({free_mem_gb:.1f} GB free; benchmark skipped)"
        return GpuProbeResult(
            tier=tier,
            device=device,
            device_name=device_name,
            hardware=hardware,
            unified_memory=unified_memory,
            free_mem_gb=round(free_mem_gb, 2),
            total_mem_gb=round(total_mem_gb, 2),
            infer_ms=None,
            micro_ms=None,
            recommended_micro=micro_choice,
            recommended_precision=precision,
            reason=note,
        )
    can_train = (
        free_mem_gb >= min_train_mem_gb
        and infer_ms is not None
        and micro_ms is not None
        and infer_ms <= max_infer_ms
        and micro_ms <= max_micro_ms
    )
    if can_train:
        return GpuProbeResult(
            tier="local_train_infer",
            device=device,
            device_name=device_name,
            hardware=hardware,
            unified_memory=unified_memory,
            free_mem_gb=round(free_mem_gb, 2),
            total_mem_gb=round(total_mem_gb, 2),
            infer_ms=round(infer_ms, 2) if infer_ms is not None else None,
            micro_ms=round(micro_ms, 2) if micro_ms is not None else None,
            recommended_micro=rec_micro,
            recommended_precision=precision,
            reason="local GPU meets real-time 20 Hz online training and inference budget",
        )

    can_infer = (
        free_mem_gb >= min_infer_mem_gb and infer_ms is not None and infer_ms <= max_infer_ms * 1.4
    )
    if can_infer:
        return GpuProbeResult(
            tier="local_infer_only",
            device=device,
            device_name=device_name,
            hardware=hardware,
            unified_memory=unified_memory,
            free_mem_gb=round(free_mem_gb, 2),
            total_mem_gb=round(total_mem_gb, 2),
            infer_ms=round(infer_ms, 2) if infer_ms is not None else None,
            micro_ms=round(micro_ms, 2) if micro_ms is not None else None,
            recommended_micro=16,
            recommended_precision=precision,
            reason=(
                f"local GPU fast enough for frozen rollout ({infer_ms:.1f} ms), "
                f"but insufficient headroom/speed for online backprop "
                f"(free={free_mem_gb:.1f} GB, micro={micro_ms} ms)"
            ),
        )

    return GpuProbeResult(
        tier="remote_required",
        device=device,
        device_name=device_name,
        hardware=hardware,
        unified_memory=unified_memory,
        free_mem_gb=round(free_mem_gb, 2),
        total_mem_gb=round(total_mem_gb, 2),
        infer_ms=None if infer_ms is None else round(infer_ms, 2),
        micro_ms=None if micro_ms is None else round(micro_ms, 2),
        recommended_micro=16,
        recommended_precision=precision,
        reason=(
            f"local GPU below real-time online budget "
            f"(free={free_mem_gb:.1f} GB, infer={infer_ms} ms, micro={micro_ms} ms)"
        ),
    )


def _benchmark_torch_device(
    device_str: str,
    precision: PrecisionMode,
    *,
    image_shape: tuple[int, int, int] = (128, 128, 6),
    dim: int = 7,
    horizon: int = 5,
    micro: int = 32,
) -> tuple[float | None, float | None]:
    """Run one timed dummy forward chunk and one dummy backward microbatch (~150 ms)."""
    import torch
    from torch.amp.autocast_mode import autocast

    from dimos.models.policy.live_diffusion import LiveDiffusionModel

    dev = torch.device(device_str)
    amp_dtype: torch.dtype | None = None
    if dev.type == "cuda":
        if precision == "bf16" or (precision == "auto" and torch.cuda.is_bf16_supported()):
            amp_dtype = torch.bfloat16
        elif precision in ("fp16", "auto"):
            amp_dtype = torch.float16

    height, width, channels = image_shape

    def _sync() -> None:
        if dev.type == "cuda":
            torch.cuda.synchronize(dev)
        elif dev.type == "mps" and hasattr(torch, "mps"):
            torch.mps.synchronize()

    def _run_infer(bench_model: LiveDiffusionModel) -> float:
        img_inf = torch.zeros((1, channels, height, width), device=dev, dtype=torch.float32)
        q_inf = torch.zeros((1, dim), device=dev, dtype=torch.float32)
        bench_model.eval()
        with torch.inference_mode():
            for _ in range(2):
                if dev.type == "cuda" and amp_dtype is not None:
                    with autocast("cuda", dtype=amp_dtype):
                        bench_model.predict_chunks(img_inf, q_inf, candidates=8)
                else:
                    bench_model.predict_chunks(img_inf, q_inf, candidates=8)
            _sync()
            t0 = time.perf_counter()
            if dev.type == "cuda" and amp_dtype is not None:
                with autocast("cuda", dtype=amp_dtype):
                    bench_model.predict_chunks(img_inf, q_inf, candidates=8)
            else:
                bench_model.predict_chunks(img_inf, q_inf, candidates=8)
            _sync()
            return (time.perf_counter() - t0) * 1000.0

    def _run_train(bench_model: LiveDiffusionModel) -> float:
        bench_model.train()
        img_tr = torch.zeros((micro, height, width, channels), device=dev, dtype=torch.float32)
        q_tr = torch.zeros((micro, dim), device=dev, dtype=torch.float32)
        act_tr = torch.zeros((micro, horizon, dim), device=dev, dtype=torch.float32)
        val_tr = torch.ones((micro, horizon, 1), device=dev, dtype=torch.float32)

        for _ in range(2):
            bench_model.zero_grad(set_to_none=True)
            if dev.type == "cuda" and amp_dtype is not None:
                with autocast("cuda", dtype=amp_dtype):
                    loss = bench_model.loss(img_tr, q_tr, act_tr, val_tr)
            else:
                loss = bench_model.loss(img_tr, q_tr, act_tr, val_tr)
            loss.backward()  # type: ignore[no-untyped-call]
        _sync()

        t1 = time.perf_counter()
        bench_model.zero_grad(set_to_none=True)
        if dev.type == "cuda" and amp_dtype is not None:
            with autocast("cuda", dtype=amp_dtype):
                loss = bench_model.loss(img_tr, q_tr, act_tr, val_tr)
        else:
            loss = bench_model.loss(img_tr, q_tr, act_tr, val_tr)
        loss.backward()  # type: ignore[no-untyped-call]
        _sync()
        return (time.perf_counter() - t1) * 1000.0

    infer_ms: float | None = None
    micro_ms: float | None = None
    model: LiveDiffusionModel | None = None
    try:
        try:
            model = LiveDiffusionModel(image_shape, dim, horizon)
            model.prepare_device(dev)
            infer_ms = _run_infer(model)
        except RuntimeError:
            return None, None

        try:
            micro_ms = _run_train(model)
        except RuntimeError:
            micro_ms = None
    finally:
        model = None
        if dev.type == "cuda":
            torch.cuda.empty_cache()

    return infer_ms, micro_ms


def probe_local_gpu(
    *,
    run_benchmark: bool = True,
    image_shape: tuple[int, int, int] = (128, 128, 6),
    dim: int = 7,
    horizon: int = 5,
    min_train_mem_gb: float = 6.0,
    max_infer_ms: float = 25.0,
    max_micro_ms: float = 40.0,
) -> GpuProbeResult:
    """Detect local hardware and empirically classify online-learning readiness."""
    hardware = detect_hardware()
    unified = hardware in _UNIFIED_MEMORY_HARDWARE
    tags = gpu_tags()

    try:
        import torch
    except ImportError:
        free_ram, total_ram = _available_ram_gb()
        return _classify_probe(
            device="cpu",
            device_name="cpu (torch not installed)",
            hardware=hardware,
            unified_memory=unified,
            free_mem_gb=free_ram,
            total_mem_gb=total_ram,
            infer_ms=None,
            micro_ms=None,
            precision="fp32",
            min_train_mem_gb=min_train_mem_gb,
            max_infer_ms=max_infer_ms,
            max_micro_ms=max_micro_ms,
        )

    device = "cpu"
    device_name = "cpu"
    precision: PrecisionMode = "fp32"
    free_gb, total_gb = _available_ram_gb()

    if torch.cuda.is_available():
        device = "cuda:0"
        device_name = torch.cuda.get_device_name(0)
        precision = "bf16" if torch.cuda.is_bf16_supported() else "fp16"
        if not unified:
            free_b, total_b = torch.cuda.mem_get_info(0)
            free_gb = float(free_b) / (1024.0**3)
            total_gb = float(total_b) / (1024.0**3)
    elif hasattr(torch.backends, "mps") and torch.backends.mps.is_available():
        device = "mps"
        device_name = "Apple Silicon MPS"
        precision = "fp32"
    elif tags.get("gpu"):
        device_name = f"cpu (detected {tags['gpu']} without usable torch CUDA)"

    infer_ms: float | None = None
    micro_ms: float | None = None
    if run_benchmark and device != "cpu":
        bench_micro = 64 if free_gb >= 12.0 else 32
        try:
            infer_ms, micro_ms = _benchmark_torch_device(
                device,
                precision,
                image_shape=image_shape,
                dim=dim,
                horizon=horizon,
                micro=bench_micro,
            )
        except RuntimeError:
            infer_ms, micro_ms = None, None

    return _classify_probe(
        device=device,
        device_name=device_name,
        hardware=hardware,
        unified_memory=unified,
        free_mem_gb=free_gb,
        total_mem_gb=total_gb,
        infer_ms=infer_ms,
        micro_ms=micro_ms,
        precision=precision,
        min_train_mem_gb=min_train_mem_gb,
        max_infer_ms=max_infer_ms,
        max_micro_ms=max_micro_ms,
        benchmark_skipped=not run_benchmark,
    )


def resolve_learner_endpoint(
    probe: GpuProbeResult,
    *,
    remote_address: str | None = None,
    hosted_hosts: Mapping[str, Mapping[str, str]] | None = None,
    port: int = DEFAULT_LEARNER_PORT,
    min_lan_free_gb: float = 8.0,
) -> tuple[LearnerRouteKind, str | None]:
    """Select local, LAN hosted GPU, explicit remote GPU, or collect-only mode."""
    if remote_address:
        return "remote", remote_address
    if probe.tier == "local_train_infer":
        return "local", f"127.0.0.1:{port}"
    if hosted_hosts:
        best_host: str | None = None
        best_score = -1.0
        for host_id, tags in hosted_hosts.items():
            raw_free = tags.get(Tag.free_gpu_mem.value) or tags.get(Tag.gpu_mem.value)
            if raw_free is None:
                continue
            try:
                mem_gb = float(raw_free)
            except ValueError:
                continue
            if mem_gb >= min_lan_free_gb and mem_gb > best_score:
                best_score = mem_gb
                best_host = host_id
        if best_host is not None:
            return "hosted_lan", best_host
    return "collect_only", None
