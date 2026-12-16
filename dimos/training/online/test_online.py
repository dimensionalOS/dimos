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

"""Unit tests for OnlineModelSpec, OnlineChunkRuntime, local GPU probe, and backend registry."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
import pytest
import torch

from dimos.models.policy.residual import FrozenBaseResidualModel
from dimos.training.online.device import (
    _classify_probe,
    probe_local_gpu,
    resolve_learner_endpoint,
)
from dimos.training.online.registry import available_backends, build_learner
from dimos.training.online.runtime import (
    OnlineChunkRuntime,
    OnlineRuntimeConfig,
    RemoteWeightSyncClient,
)
from dimos.training.online.spec import OnlineLearnerSpec, OnlineModelSpec, WeightSyncSpec


def _tiny_spec() -> dict[str, Any]:
    return {
        "rate": 20.0,
        "chunk": 5,
        "execute": 4,
        "dim": 3,
        "image_shape": [16, 16, 3],
        "bounds": [[-2.0, 2.0], [-2.0, 2.0], [0.0, 0.1]],
        "step": [0.2, 0.2, 0.02],
        "accel_limits": [300.0, 300.0, 10.0],
    }


def _tiny_norm() -> dict[str, Any]:
    return {
        "qpos": {"mean": [0.0, 0.0, 0.05], "std": [0.5, 0.5, 0.02]},
        "action": {"mean": [0.0, 0.0, 0.05], "std": [0.5, 0.5, 0.02]},
    }


def _tiny_episode(rows: int = 12) -> dict[str, Any]:
    timestamps = np.arange(rows, dtype=np.float64) * 0.05
    qpos = np.stack([0.02 * np.arange(rows), -0.01 * np.arange(rows), np.full(rows, 0.05)], axis=1)
    act = np.roll(qpos, -1, axis=0)
    act[-1] = qpos[-1]
    return {
        "attrs": {"outcome": "success", "replay_of": -1},
        "time": timestamps,
        "qpos": qpos.astype(np.float32),
        "action": act.astype(np.float32),
        "image": np.full((rows, 16, 16, 3), 120, dtype=np.uint8),
        "human": np.ones(rows, dtype=bool),
        "source": np.ones(rows, dtype=np.uint8),
        "segment": np.zeros(rows, dtype=np.int32),
        "segment_end": np.full(rows, rows, dtype=np.int64),
        "complete": np.ones(rows, dtype=bool),
    }


def _dummy_infer_arrays() -> dict[str, NDArray[Any]]:
    qpos = np.array([0.0, 0.0, 0.05], dtype=np.float32)
    return {
        "images": np.full((16, 16, 3), 120, dtype=np.uint8),
        "qpos": qpos,
        "anchor": qpos,
        "start": qpos,
        "velocity": np.zeros(3, dtype=np.float32),
    }


def test_gpu_probe_classification_and_endpoint_routing() -> None:
    rtx = _classify_probe(
        device="cuda:0",
        device_name="RTX 5090",
        hardware="linux-x86-nvidia",
        unified_memory=False,
        free_mem_gb=22.0,
        total_mem_gb=24.0,
        infer_ms=9.0,
        micro_ms=11.0,
        precision="bf16",
    )
    assert rtx.tier == "local_train_infer"
    assert rtx.recommended_micro == 64
    assert resolve_learner_endpoint(rtx) == ("local", "127.0.0.1:8299")

    thor = _classify_probe(
        device="cuda:0",
        device_name="Jetson Thor",
        hardware="thor",
        unified_memory=True,
        free_mem_gb=96.0,
        total_mem_gb=128.0,
        infer_ms=16.0,
        micro_ms=24.0,
        precision="bf16",
    )
    assert thor.tier == "local_train_infer"
    assert thor.unified_memory is True

    edge = _classify_probe(
        device="cuda:0",
        device_name="Jetson Orin Nano",
        hardware="orin",
        unified_memory=True,
        free_mem_gb=4.5,
        total_mem_gb=8.0,
        infer_ms=19.0,
        micro_ms=75.0,
        precision="fp16",
    )
    assert edge.tier == "local_infer_only"
    assert resolve_learner_endpoint(
        edge,
        hosted_hosts={
            "small": {"free_gpu_mem_gb": "6"},
            "lab-5090": {"free_gpu_mem_gb": "22"},
        },
    ) == ("hosted_lan", "lab-5090")
    assert resolve_learner_endpoint(edge) == ("collect_only", None)

    cpu_only = _classify_probe(
        device="cpu",
        device_name="cpu",
        hardware="linux-x86-no-nvidia",
        unified_memory=False,
        free_mem_gb=16.0,
        total_mem_gb=32.0,
        infer_ms=None,
        micro_ms=None,
        precision="fp32",
    )
    assert cpu_only.tier == "remote_required"
    assert resolve_learner_endpoint(cpu_only, remote_address="10.0.0.5:8299") == (
        "remote",
        "10.0.0.5:8299",
    )

    quick_probe = probe_local_gpu(run_benchmark=False)
    assert quick_probe.tier in ("local_train_infer", "local_infer_only", "remote_required")
    assert quick_probe.infer_ms is None
    assert quick_probe.micro_ms is None
    if quick_probe.device != "cpu":
        assert "benchmark skipped" in quick_probe.reason


def test_frozen_base_residual_model_starts_at_base_and_checkpoints_only_residual(
    tmp_path: Path,
) -> None:
    def _base_fn(_imgs: torch.Tensor, qpos: torch.Tensor) -> torch.Tensor:
        return qpos.unsqueeze(1).expand(-1, 5, -1) + 0.25

    model = FrozenBaseResidualModel((16, 16, 3), dim=3, horizon=5, base_fn=_base_fn)
    assert isinstance(model, OnlineModelSpec)

    imgs = torch.zeros((1, 3, 16, 16), dtype=torch.float32)
    qpos = torch.tensor([[0.1, -0.2, 0.3]], dtype=torch.float32)
    with torch.inference_mode():
        pred0 = model.predict_chunks(imgs, qpos, candidates=2)
        expected = _base_fn(imgs, qpos).repeat(2, 1, 1)
    assert torch.allclose(pred0, expected, atol=1e-6)

    state = model.trainable_state_dict()
    assert set(state.keys()) == {"residual_stem", "residual_head", "qpos_to_act"}

    cfg = OnlineRuntimeConfig(batch=5, micro=3, updates=2, device="cpu", precision="fp32")
    runtime = OnlineChunkRuntime(model, _tiny_spec(), _tiny_norm(), cfg)
    try:
        runtime.add_episode(_tiny_episode())
        stats = runtime.train_block(updates=2)
        assert stats is not None and stats["updates"] == 2
        ckpt = runtime.save_checkpoint(tmp_path)
        payload = torch.load(ckpt, map_location="cpu", weights_only=True)
        assert set(payload["model"].keys()) == {"residual_stem", "residual_head", "qpos_to_act"}
        # Snapshot helper and CPU half=False wire pack must not alias live tensors.
        from dimos.training.online.runtime import _pack_state_for_wire, _snapshot_cpu

        live_weight = model.residual_head[0].weight  # type: ignore[union-attr]
        snap = _snapshot_cpu(model.trainable_state_dict())
        wire_fp32 = _pack_state_for_wire(model.trainable_state_dict(), half=False)
        assert snap["residual_head"]["0.weight"].data_ptr() != live_weight.data_ptr()
        assert wire_fp32["residual_head"]["0.weight"].data_ptr() != live_weight.data_ptr()
    finally:
        runtime.close()


def test_online_chunk_runtime_dual_replica_sync_and_rollback(tmp_path: Path) -> None:
    cfg = OnlineRuntimeConfig(
        batch=4,
        micro=4,
        updates=2,
        device="cpu",
        precision="fp32",
        split_inference_replica=True,
        sync_every=1,
    )
    learner = build_learner("residual", _tiny_spec(), _tiny_norm(), cfg)
    assert isinstance(learner, OnlineChunkRuntime)
    assert isinstance(learner, OnlineLearnerSpec)
    assert learner.infer_model is not learner.model
    try:
        added = learner.add_episode(_tiny_episode(rows=10))
        assert added > 0
        assert learner.num_rows == added

        stats = learner.train_block(updates=2)
        assert stats is not None and stats["updates"] == 2
        assert learner.weight_syncs == 2

        actions, info = learner.infer({"delay": 1, "smoothing": "poly2"}, _dummy_infer_arrays())
        assert actions.shape == (4, 3)
        assert info["updates"] == 2

        ckpt = learner.save_checkpoint(tmp_path)
        reloaded = build_learner("residual", _tiny_spec(), _tiny_norm(), cfg)
        try:
            assert reloaded.load_checkpoint(ckpt) is True
            assert reloaded.updates == 2
        finally:
            reloaded.close()

        removed = learner.pop_last_episode()
        assert removed == added
        assert learner.num_rows == 0
    finally:
        learner.close()


def custom_residual_factory(
    spec: dict[str, Any],
    _norm: dict[str, Any],
    _config: OnlineRuntimeConfig,
    _kwargs: Mapping[str, Any],
) -> OnlineModelSpec:
    shape = spec["image_shape"]
    return FrozenBaseResidualModel(
        (int(shape[0]), int(shape[1]), int(shape[2])), int(spec["dim"]), int(spec["chunk"])
    )


def test_registry_resolves_builtins_and_external_factory() -> None:
    assert {"diffusion", "live_diffusion", "residual"} <= set(available_backends())
    cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")

    external = build_learner(f"{__name__}:custom_residual_factory", _tiny_spec(), _tiny_norm(), cfg)
    try:
        assert isinstance(external, OnlineChunkRuntime)
        assert isinstance(external.model, FrozenBaseResidualModel)
    finally:
        external.close()

    with pytest.raises(ValueError, match="unknown backend"):
        build_learner("nonexistent_backend", _tiny_spec(), _tiny_norm(), cfg)


def test_remote_weight_sync_transfers_compact_residual_weights_over_tcp(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import json
    import threading
    import time

    from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer

    monkeypatch.setattr(LiveLearnerServer, "_train_loop", lambda _self, *_args, **_kwargs: None)

    spec = _tiny_spec()
    norm = _tiny_norm()
    run_dir = tmp_path / "remote_trainer"
    run_dir.mkdir()
    (run_dir / "spec.json").write_text(json.dumps(spec), encoding="utf-8")
    (run_dir / "norm.json").write_text(json.dumps(norm), encoding="utf-8")

    srv = LiveLearnerServer(
        LearnerConfig(
            run_dir=run_dir,
            host="127.0.0.1",
            port=0,
            token="sync-tok",
            backend="residual",
            frozen=False,
            batch=4,
            micro=4,
            updates=2,
            device="cpu",
            precision="fp32",
            save_every_s=9999.0,
        )
    )
    srv_thread: threading.Thread | None = None
    local_runtime: OnlineChunkRuntime | None = None
    sync_client: RemoteWeightSyncClient | None = None
    srv_restarted: LiveLearnerServer | None = None
    srv_restarted_thread: threading.Thread | None = None
    try:
        port = srv.bind()
        srv_thread = threading.Thread(target=srv.serve, daemon=True)
        srv_thread.start()

        local_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")
        built = build_learner("residual", spec, norm, local_cfg)
        assert isinstance(built, OnlineChunkRuntime)
        assert isinstance(built, WeightSyncSpec)
        local_runtime = built

        sync_client = RemoteWeightSyncClient(
            f"127.0.0.1:{port}", "sync-tok", spec, local_runtime, half=True
        )
        # First call connects and launches the server's algorithm from norm.json; wait until ready.
        deadline = time.monotonic() + 15.0
        while srv.algo is None and time.monotonic() < deadline:
            sync_client.pull_once()
            time.sleep(0.05)
        assert srv.algo is not None
        assert isinstance(srv.algo, OnlineChunkRuntime)
        srv.algo.add_episode(_tiny_episode(rows=10))
        srv.algo.train_block(updates=2)

        raw_fp32, _ = srv.algo.export_trainable_bytes(half=False)
        raw_bf16, upd = srv.algo.export_trainable_bytes(half=True)
        assert upd >= 2
        assert len(raw_bf16) < len(raw_fp32) * 0.65

        before_syncs = local_runtime.weight_syncs
        assert sync_client.pull_once() is True
        assert local_runtime.updates == upd
        assert local_runtime.weight_syncs == before_syncs + 1
        assert sync_client.last_sync_bytes == len(raw_bf16)
        # Second pull with no new updates skips payload cleanly.
        assert sync_client.pull_once() is False

        actions, info = local_runtime.infer(
            {"delay": 1, "smoothing": "poly2"}, _dummy_infer_arrays()
        )
        assert actions.shape == (4, 3)
        assert info["updates"] == upd

        # Simulate learner restart with an older/frozen checkpoint (updates=0 < previous upd=2):
        # client must reset version tracking on reconnect and still pull the restarted weights.
        srv.stop()
        srv_thread.join(timeout=5.0)
        srv_thread = None

        run_dir_2 = tmp_path / "remote_trainer_restarted"
        run_dir_2.mkdir()
        (run_dir_2 / "spec.json").write_text(json.dumps(spec), encoding="utf-8")
        (run_dir_2 / "norm.json").write_text(json.dumps(norm), encoding="utf-8")
        fresh_frozen_src = build_learner("residual", spec, norm, local_cfg)
        assert isinstance(fresh_frozen_src, OnlineChunkRuntime)
        try:
            fresh_frozen_src.save_checkpoint(run_dir_2)
        finally:
            fresh_frozen_src.close()
        srv_restarted = LiveLearnerServer(
            LearnerConfig(
                run_dir=run_dir_2,
                host="127.0.0.1",
                port=port,
                token="sync-tok",
                backend="residual",
                frozen=True,
                batch=4,
                micro=4,
                updates=1,
                device="cpu",
                precision="fp32",
                save_every_s=9999.0,
            )
        )
        srv_restarted.bind()
        srv_restarted_thread = threading.Thread(target=srv_restarted.serve, daemon=True)
        srv_restarted_thread.start()

        deadline = time.monotonic() + 15.0
        while srv_restarted.algo is None and time.monotonic() < deadline:
            time.sleep(0.05)
        assert srv_restarted.algo is not None
        assert srv_restarted.algo.updates == 0

        # Next pull sees closed old socket -> reconnects cleanly -> resets _last_updates -> pulls 0!
        with pytest.raises((ConnectionError, OSError)):
            sync_client.pull_once()
        assert sync_client.pull_once() is True
        assert local_runtime.updates == 0
    finally:
        if sync_client is not None:
            sync_client.stop()
        if local_runtime is not None:
            local_runtime.close()
        srv.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)
        if srv_restarted is not None:
            srv_restarted.stop()
        if srv_restarted_thread is not None:
            srv_restarted_thread.join(timeout=5.0)
    leaked_handlers = [
        thr.name for thr in threading.enumerate() if thr.is_alive() and "_handle_client" in thr.name
    ]
    assert leaked_handlers == [], f"leaked client handler threads: {leaked_handlers}"


def test_frozen_base_residual_keeps_module_base_in_eval_mode_during_training() -> None:
    class _NormDropBasePolicy(torch.nn.Module):
        def __init__(self, dim: int, horizon: int) -> None:
            super().__init__()
            self.horizon = horizon
            self.norm = torch.nn.BatchNorm1d(dim)
            self.drop = torch.nn.Dropout(p=0.5)
            self.proj = torch.nn.Linear(dim, dim)

        def forward(self, _images: torch.Tensor, qpos_norm: torch.Tensor) -> torch.Tensor:
            hidden = self.drop(self.norm(qpos_norm))
            step_act: torch.Tensor = self.proj(hidden)
            return step_act.unsqueeze(1).expand(-1, self.horizon, -1)

    base_module = _NormDropBasePolicy(dim=3, horizon=5)
    assert base_module.training is True

    model = FrozenBaseResidualModel((16, 16, 3), dim=3, horizon=5, base_fn=base_module)
    assert base_module.training is False
    assert base_module.norm.training is False
    assert base_module.drop.training is False

    assert base_module.norm.running_mean is not None
    assert base_module.norm.running_var is not None
    assert base_module.norm.num_batches_tracked is not None
    mean_before = base_module.norm.running_mean.detach().clone()
    var_before = base_module.norm.running_var.detach().clone()
    batches_before = int(base_module.norm.num_batches_tracked.item())

    returned = model.train(True)
    assert returned is model
    assert model.training is True
    assert model.residual_head.training is True
    assert base_module.training is False
    assert base_module.norm.training is False
    assert base_module.drop.training is False

    images_nhwc = torch.rand((4, 16, 16, 3), dtype=torch.float32)
    qpos_batch = torch.randn((4, 3), dtype=torch.float32) * 2.0 + 1.5
    actions_batch = torch.zeros((4, 5, 3), dtype=torch.float32)
    valid_batch = torch.ones((4, 5, 1), dtype=torch.float32)

    loss = model.loss(images_nhwc, qpos_batch, actions_batch, valid_batch)
    loss.backward()  # type: ignore[no-untyped-call]

    assert base_module.training is False
    assert base_module.norm.training is False
    assert base_module.drop.training is False
    assert torch.equal(base_module.norm.running_mean, mean_before)
    assert torch.equal(base_module.norm.running_var, var_before)
    assert int(base_module.norm.num_batches_tracked.item()) == batches_before

    images_nchw = images_nhwc.permute(0, 3, 1, 2).contiguous()
    out_first = model._base_actions(images_nchw, qpos_batch)
    out_second = model._base_actions(images_nchw, qpos_batch)
    assert torch.equal(out_first, out_second)


def test_benchmark_training_oom_preserves_infer_ms_and_classifies_local_infer_only(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from dimos.models.policy.live_diffusion import LiveDiffusionModel
    import dimos.training.online.device as device_mod
    from dimos.training.online.spec import PrecisionMode

    def _raise_train_oom(*_args: Any, **_kwargs: Any) -> torch.Tensor:
        raise RuntimeError("CUDA out of memory")

    monkeypatch.setattr(LiveDiffusionModel, "loss", _raise_train_oom)

    infer_ms, micro_ms = device_mod._benchmark_torch_device(
        "cpu",
        "fp32",
        image_shape=(16, 16, 3),
        dim=3,
        horizon=5,
        micro=2,
    )
    assert infer_ms is not None and infer_ms >= 0.0
    assert micro_ms is None

    real_benchmark = device_mod._benchmark_torch_device

    def _cpu_backed_benchmark(
        _device_str: str,
        _precision: PrecisionMode,
        *,
        image_shape: tuple[int, int, int] = (128, 128, 6),
        dim: int = 7,
        horizon: int = 5,
        micro: int = 32,
    ) -> tuple[float | None, float | None]:
        return real_benchmark(
            "cpu",
            "fp32",
            image_shape=image_shape,
            dim=dim,
            horizon=horizon,
            micro=micro,
        )

    monkeypatch.setattr(device_mod, "detect_hardware", lambda: "linux-x86-nvidia")
    monkeypatch.setattr(device_mod, "_benchmark_torch_device", _cpu_backed_benchmark)
    monkeypatch.setattr(torch.cuda, "is_available", lambda: True)
    monkeypatch.setattr(torch.cuda, "get_device_name", lambda _idx=0: "Small Edge GPU")
    monkeypatch.setattr(torch.cuda, "is_bf16_supported", lambda: False)
    monkeypatch.setattr(
        torch.cuda,
        "mem_get_info",
        lambda _idx=0: (int(8.0 * 1024**3), int(8.0 * 1024**3)),
    )

    probe = probe_local_gpu(
        run_benchmark=True,
        image_shape=(16, 16, 3),
        dim=3,
        horizon=5,
        max_infer_ms=10_000.0,
    )
    assert probe.tier == "local_infer_only"
    assert probe.infer_ms is not None and probe.infer_ms >= 0.0
    assert probe.micro_ms is None


def test_frozen_base_residual_zero_head_holds_qpos_across_mismatched_norm_stats() -> None:
    mismatched_spec: dict[str, Any] = {
        "rate": 20.0,
        "chunk": 5,
        "execute": 4,
        "dim": 2,
        "image_shape": [16, 16, 3],
        "bounds": [[-10.0, 10.0], [-10.0, 10.0]],
        "step": [1.0, 1.0],
        "accel_limits": [300.0, 300.0],
    }
    mismatched_norm: dict[str, Any] = {
        "qpos": {"mean": [1.0, -2.0], "std": [0.5, 0.25]},
        "action": {"mean": [-0.5, 3.0], "std": [2.0, 0.8]},
    }
    current_qpos = np.array([1.35, -1.65], dtype=np.float32)
    infer_arrays: dict[str, NDArray[Any]] = {
        "images": np.full((16, 16, 3), 90, dtype=np.uint8),
        "qpos": current_qpos,
        "anchor": current_qpos,
        "start": current_qpos,
        "velocity": np.zeros(2, dtype=np.float32),
    }

    for split_replica in (False, True):
        model = FrozenBaseResidualModel((16, 16, 3), dim=2, horizon=5)
        cfg = OnlineRuntimeConfig(
            batch=4,
            micro=4,
            updates=1,
            device="cpu",
            precision="fp32",
            split_inference_replica=split_replica,
        )
        runtime = OnlineChunkRuntime(model, mismatched_spec, mismatched_norm, cfg)
        try:
            actions, _info = runtime.infer({"delay": 0, "smoothing": "poly2"}, infer_arrays)
            expected = np.broadcast_to(current_qpos, actions.shape)
            assert np.allclose(actions, expected, atol=1e-5)

            # Standalone checkpoint without passing norm to constructor must preserve hold-qpos map.
            saved_state = model.trainable_state_dict()
            restored = FrozenBaseResidualModel((16, 16, 3), dim=2, horizon=5)
            restored.load_trainable_state_dict(saved_state)
            q_mean = torch.tensor(mismatched_norm["qpos"]["mean"], dtype=torch.float32)
            q_std = torch.tensor(mismatched_norm["qpos"]["std"], dtype=torch.float32)
            act_mean = torch.tensor(mismatched_norm["action"]["mean"], dtype=torch.float32)
            act_std = torch.tensor(mismatched_norm["action"]["std"], dtype=torch.float32)
            qpos_t = torch.from_numpy(current_qpos)
            qpos_norm = ((qpos_t - q_mean) / q_std).unsqueeze(0)
            imgs = torch.zeros((1, 3, 16, 16), dtype=torch.float32)
            with torch.inference_mode():
                chunks_norm = restored.predict_chunks(imgs, qpos_norm, candidates=2)
                chunks_phys = (chunks_norm * act_std + act_mean).numpy()
            assert np.allclose(
                chunks_phys, np.broadcast_to(current_qpos, chunks_phys.shape), atol=1e-5
            )

            # Legacy state dict without qpos_to_act loads cleanly and defaults to identity.
            legacy_state = {
                "residual_stem": saved_state["residual_stem"],
                "residual_head": saved_state["residual_head"],
            }
            legacy_model = FrozenBaseResidualModel((16, 16, 3), dim=2, horizon=5)
            legacy_model.load_trainable_state_dict(legacy_state)
            with torch.inference_mode():
                legacy_chunks = legacy_model.predict_chunks(imgs, qpos_norm, candidates=1)
            assert torch.allclose(
                legacy_chunks, qpos_norm.unsqueeze(1).expand(-1, 5, -1), atol=1e-6
            )
        finally:
            runtime.close()


def test_frozen_base_residual_clone_for_inference_isolates_module_base_fn() -> None:
    class _ModuleBasePolicy(torch.nn.Module):
        def __init__(self, dim: int, horizon: int) -> None:
            super().__init__()
            self.horizon = horizon
            self.proj = torch.nn.Linear(dim, dim)
            torch.nn.init.eye_(self.proj.weight)  # type: ignore[no-untyped-call]
            torch.nn.init.constant_(self.proj.bias, 0.25)

        def forward(self, _images: torch.Tensor, qpos_norm: torch.Tensor) -> torch.Tensor:
            step_act: torch.Tensor = self.proj(qpos_norm)
            return step_act.unsqueeze(1).expand(-1, self.horizon, -1)

    base_module = _ModuleBasePolicy(dim=3, horizon=5)
    train_model = FrozenBaseResidualModel((16, 16, 3), dim=3, horizon=5, base_fn=base_module)
    train_model.prepare_device(torch.device("cpu"))

    replica = train_model.clone_for_inference(torch.device("cpu"))
    assert replica._base_fn is not train_model._base_fn
    assert isinstance(train_model._base_fn, _ModuleBasePolicy)
    assert isinstance(replica._base_fn, _ModuleBasePolicy)

    orig_weight = train_model._base_fn.proj.weight.detach().clone()
    orig_bias = train_model._base_fn.proj.bias.detach().clone()

    with torch.no_grad():
        replica._base_fn.proj.weight.fill_(7.0)
        replica._base_fn.proj.bias.fill_(-3.0)
    replica.to(torch.device("meta"))

    assert train_model._base_fn.proj.weight.device.type == "cpu"
    assert replica._base_fn.proj.weight.device.type == "meta"
    assert torch.equal(train_model._base_fn.proj.weight, orig_weight)
    assert torch.equal(train_model._base_fn.proj.bias, orig_bias)

    if torch.cuda.is_available():
        cuda_replica = train_model.clone_for_inference(torch.device("cuda:0"))
        assert cuda_replica._base_fn is not train_model._base_fn
        assert isinstance(cuda_replica._base_fn, _ModuleBasePolicy)
        assert cuda_replica._base_fn.proj.weight.device.type == "cuda"
        assert train_model._base_fn.proj.weight.device.type == "cpu"


def test_wire_recv_frame_calls_recv_into_without_flags() -> None:
    from dimos.inference.wire import recv_frame, send_frame

    class _StrictNoFlagsSocket:
        def __init__(self) -> None:
            self._buf = bytearray()
            self._pos = 0

        def sendall(self, data: bytes) -> None:
            self._buf.extend(data)

        def recv_into(self, buffer: memoryview, nbytes: int = 0, flags: int = 0) -> int:
            if flags != 0:
                raise ValueError(f"non-zero flags not allowed in recv_into: {flags}")
            end = min(len(self._buf), self._pos + (nbytes or len(buffer)))
            chunk = self._buf[self._pos : end]
            self._pos = end
            buffer[: len(chunk)] = chunk
            return len(chunk)

        def recv(self, nbytes: int, flags: int = 0) -> bytes:
            if flags != 0:
                raise ValueError(f"non-zero flags not allowed in recv: {flags}")
            end = min(len(self._buf), self._pos + nbytes)
            chunk = bytes(self._buf[self._pos : end])
            self._pos = end
            return chunk

    fake_sock = _StrictNoFlagsSocket()
    payload = np.arange(12, dtype=np.float32).reshape(3, 4)
    send_frame(fake_sock, {"op": "ping", "seq": 7}, {"arr": payload})  # type: ignore[arg-type]
    header, arrays = recv_frame(fake_sock)  # type: ignore[arg-type]
    assert header == {"op": "ping", "seq": 7}
    assert np.array_equal(arrays["arr"], payload)


def test_remote_weight_sync_rejects_plaintext_non_loopback(monkeypatch: pytest.MonkeyPatch) -> None:
    import socket

    def _forbid_connect(*_args: Any, **_kwargs: Any) -> Any:
        raise AssertionError("network connect must not be called for refused remote TCP")

    monkeypatch.setattr(socket, "create_connection", _forbid_connect)
    monkeypatch.setattr(socket, "getaddrinfo", _forbid_connect)
    monkeypatch.setattr(socket, "socket", _forbid_connect)

    spec = _tiny_spec()
    norm = _tiny_norm()
    local_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")
    local_runtime = build_learner("residual", spec, norm, local_cfg)
    assert isinstance(local_runtime, OnlineChunkRuntime)
    try:
        for token in ("secret-token", ""):
            client = RemoteWeightSyncClient("198.51.100.10:8299", token, spec, local_runtime)
            with pytest.raises(ValueError, match="unencrypted remote TCP"):
                client.pull_once()

        hostname_client = RemoteWeightSyncClient(
            "trainer.example.com:8299", "secret-token", spec, local_runtime
        )
        with pytest.raises(ValueError, match="unencrypted remote TCP"):
            hostname_client.pull_once()
    finally:
        local_runtime.close()


def test_remote_weight_sync_transfers_weights_over_tls(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import json
    import shutil
    import ssl
    import subprocess
    import threading
    import time

    from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer

    monkeypatch.setattr(LiveLearnerServer, "_train_loop", lambda _self, *_args, **_kwargs: None)

    openssl_bin = shutil.which("openssl")
    if openssl_bin is None:
        pytest.skip("openssl binary not available for TLS test")

    cert_path = tmp_path / "server.crt"
    key_path = tmp_path / "server.key"
    subprocess.run(
        [
            openssl_bin,
            "req",
            "-x509",
            "-newkey",
            "rsa:2048",
            "-nodes",
            "-keyout",
            str(key_path),
            "-out",
            str(cert_path),
            "-days",
            "1",
            "-subj",
            "/CN=127.0.0.1",
            "-addext",
            "subjectAltName=IP:127.0.0.1,DNS:localhost",
        ],
        check=True,
        capture_output=True,
    )

    spec = _tiny_spec()
    norm = _tiny_norm()
    run_dir = tmp_path / "tls_trainer"
    run_dir.mkdir()
    (run_dir / "spec.json").write_text(json.dumps(spec), encoding="utf-8")
    (run_dir / "norm.json").write_text(json.dumps(norm), encoding="utf-8")

    srv = LiveLearnerServer(
        LearnerConfig(
            run_dir=run_dir,
            host="127.0.0.1",
            port=0,
            token="tls-tok",
            backend="residual",
            frozen=False,
            batch=4,
            micro=4,
            updates=2,
            device="cpu",
            precision="fp32",
            save_every_s=9999.0,
            tls_cert=cert_path,
            tls_key=key_path,
        )
    )
    srv_thread: threading.Thread | None = None
    local_runtime: OnlineChunkRuntime | None = None
    sync_client: RemoteWeightSyncClient | None = None
    try:
        port = srv.bind()
        srv_thread = threading.Thread(target=srv.serve, daemon=True)
        srv_thread.start()

        local_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")
        built = build_learner("residual", spec, norm, local_cfg)
        assert isinstance(built, OnlineChunkRuntime)
        local_runtime = built

        sync_client = RemoteWeightSyncClient(
            f"127.0.0.1:{port}",
            "tls-tok",
            spec,
            local_runtime,
            half=True,
            tls=True,
            tls_ca=cert_path,
        )
        deadline = time.monotonic() + 15.0
        while srv.algo is None and time.monotonic() < deadline:
            time.sleep(0.05)
        assert srv.algo is not None
        assert isinstance(srv.algo, OnlineChunkRuntime)

        srv.algo.add_episode(_tiny_episode(rows=10))
        srv.algo.train_block(updates=2)

        assert sync_client.pull_once() is True
        assert isinstance(sync_client._sock, ssl.SSLSocket)
        assert local_runtime.updates >= 2
        assert sync_client.last_sync_bytes > 0
        assert sync_client.pull_once() is False
    finally:
        if sync_client is not None:
            sync_client.stop()
        if local_runtime is not None:
            local_runtime.close()
        srv.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_online_chunk_runtime_frozen_skips_backward_and_optimizers(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import json
    import time

    from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer

    spec = _tiny_spec()
    norm = _tiny_norm()

    # 1. Produce a real trained checkpoint containing optimizer states.
    train_dir = tmp_path / "trained_run"
    train_dir.mkdir()
    train_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=2, device="cpu", precision="fp32")
    train_runtime = build_learner("residual", spec, norm, train_cfg)
    assert isinstance(train_runtime, OnlineChunkRuntime)
    try:
        train_runtime.add_episode(_tiny_episode(rows=10))
        stats = train_runtime.train_block(updates=2)
        assert stats is not None and stats["updates"] == 2
        ckpt_path = train_runtime.save_checkpoint(train_dir)
    finally:
        train_runtime.close()

    # 2. Frozen OnlineChunkRuntime must never call model.loss() or make_optimizers().
    frozen_model = FrozenBaseResidualModel((16, 16, 3), dim=3, horizon=5)

    def _forbid_loss(*_args: Any, **_kwargs: Any) -> torch.Tensor:
        raise AssertionError("must not call loss/backward in frozen mode")

    def _forbid_make_optimizers(*_args: Any, **_kwargs: Any) -> dict[str, torch.optim.Optimizer]:
        raise AssertionError("must not allocate optimizers in frozen mode")

    monkeypatch.setattr(frozen_model, "loss", _forbid_loss)
    monkeypatch.setattr(frozen_model, "make_optimizers", _forbid_make_optimizers)

    frozen_cfg = OnlineRuntimeConfig(
        batch=4, micro=4, updates=2, device="cpu", precision="fp32", frozen=True
    )
    frozen_runtime = OnlineChunkRuntime(frozen_model, spec, norm, frozen_cfg)
    try:
        assert frozen_runtime.frozen is True
        assert frozen_runtime.optimizers == {}
        assert frozen_model.training is False

        actions, info = frozen_runtime.infer(
            {"delay": 0, "smoothing": "poly2"}, _dummy_infer_arrays()
        )
        assert actions.shape == (4, 3)
        assert np.isfinite(actions).all()
        assert info["updates"] == 0
        assert frozen_model.training is False

        frozen_runtime.add_episode(_tiny_episode(rows=10))
        assert frozen_runtime.train_block(updates=1) is None

        assert frozen_runtime.load_checkpoint(ckpt_path) is True
        assert frozen_runtime.updates == 2
        assert frozen_runtime.optimizers == {}
        assert frozen_model.training is False

        saved_frozen_dir = tmp_path / "frozen_saved"
        saved_frozen_dir.mkdir()
        saved_frozen_ckpt = frozen_runtime.save_checkpoint(saved_frozen_dir)
        saved_payload = torch.load(saved_frozen_ckpt, map_location="cpu", weights_only=True)
        assert saved_payload["optimizers"] == {}
        assert saved_payload["updates"] == 2
    finally:
        frozen_runtime.close()

    # 3. LiveLearnerServer(frozen=True) forwards frozen=True and never runs backward or training.
    (train_dir / "spec.json").write_text(json.dumps(spec), encoding="utf-8")
    (train_dir / "norm.json").write_text(json.dumps(norm), encoding="utf-8")
    monkeypatch.setattr(FrozenBaseResidualModel, "loss", _forbid_loss)
    monkeypatch.setattr(FrozenBaseResidualModel, "make_optimizers", _forbid_make_optimizers)

    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=train_dir,
            host="127.0.0.1",
            port=0,
            backend="residual",
            frozen=True,
            batch=4,
            micro=4,
            updates=2,
            device="cpu",
            precision="fp32",
        )
    )
    try:
        deadline = time.monotonic() + 15.0
        while server.algo is None and time.monotonic() < deadline:
            assert server._start_error is None, server._start_error
            time.sleep(0.05)
        assert server.algo is not None
        assert isinstance(server.algo, OnlineChunkRuntime)
        assert server.algo.frozen is True
        assert server.algo.optimizers == {}
        assert server.algo.updates == 2
        assert server._train_thread is None
        server._train_loop()
    finally:
        server.stop()


def test_build_learner_seeds_initial_weights_deterministically() -> None:
    spec = _tiny_spec()
    norm = _tiny_norm()
    config = OnlineRuntimeConfig(
        batch=4,
        micro=4,
        updates=1,
        seed=123,
        device="cpu",
        precision="fp32",
        frozen=True,
    )

    for backend_name in ("residual", "live_diffusion"):
        first_learner = build_learner(backend_name, spec, norm, config)
        # Advance global RNGs between calls so identical weights must come from build_learner.
        _unused_torch = torch.randn(64)
        _unused_numpy = np.random.rand(64)
        second_learner = build_learner(backend_name, spec, norm, config)
        try:
            assert isinstance(first_learner, OnlineChunkRuntime)
            assert isinstance(second_learner, OnlineChunkRuntime)
            assert isinstance(first_learner.model, torch.nn.Module)
            assert isinstance(second_learner.model, torch.nn.Module)
            first_params = dict(first_learner.model.named_parameters())
            second_params = dict(second_learner.model.named_parameters())
            assert set(first_params.keys()) == set(second_params.keys())
            assert len(first_params) > 0
            for param_name, first_tensor in first_params.items():
                assert torch.equal(first_tensor, second_params[param_name]), (
                    f"{backend_name} parameter {param_name} differed across identical seeds"
                )
        finally:
            first_learner.close()
            second_learner.close()

    other_config = OnlineRuntimeConfig(
        batch=4,
        micro=4,
        updates=1,
        seed=456,
        device="cpu",
        precision="fp32",
        frozen=True,
    )
    seed_a_learner = build_learner("residual", spec, norm, config)
    seed_b_learner = build_learner("residual", spec, norm, other_config)
    try:
        assert isinstance(seed_a_learner, OnlineChunkRuntime)
        assert isinstance(seed_b_learner, OnlineChunkRuntime)
        assert isinstance(seed_a_learner.model, torch.nn.Module)
        assert isinstance(seed_b_learner.model, torch.nn.Module)
        params_a = dict(seed_a_learner.model.named_parameters())
        params_b = dict(seed_b_learner.model.named_parameters())
        assert any(
            not torch.equal(params_a[param_name], params_b[param_name]) for param_name in params_a
        )
    finally:
        seed_a_learner.close()
        seed_b_learner.close()


def test_remote_weight_sync_rejects_unauthenticated_non_loopback(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import socket

    def _forbid_connect(*_args: Any, **_kwargs: Any) -> Any:
        raise AssertionError("network connect must not be called without a token")

    monkeypatch.setattr(socket, "create_connection", _forbid_connect)
    monkeypatch.setattr(socket, "getaddrinfo", _forbid_connect)
    monkeypatch.setattr(socket, "socket", _forbid_connect)

    spec = _tiny_spec()
    norm = _tiny_norm()
    local_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")
    local_runtime = build_learner("residual", spec, norm, local_cfg)
    assert isinstance(local_runtime, OnlineChunkRuntime)
    try:
        insecure_lan_client = RemoteWeightSyncClient(
            "198.51.100.10:8299",
            "",
            spec,
            local_runtime,
            allow_insecure_remote=True,
        )
        with pytest.raises(ValueError, match="unauthenticated remote TCP"):
            insecure_lan_client.pull_once()

        tls_no_token_client = RemoteWeightSyncClient(
            "198.51.100.10:8299",
            "",
            spec,
            local_runtime,
            tls=True,
        )
        with pytest.raises(ValueError, match="unauthenticated remote TCP"):
            tls_no_token_client.pull_once()
    finally:
        local_runtime.close()


def test_wire_recv_frame_deadline_rejects_slow_drip() -> None:
    import socket
    import struct
    import threading
    import time

    from dimos.inference.wire import MAX_HELLO_HEADER_BYTES, recv_frame

    assert MAX_HELLO_HEADER_BYTES == 16 * 1024

    server_sock, client_sock = socket.socketpair()
    stop_drip = threading.Event()

    def _drip_sender() -> None:
        try:
            client_sock.sendall(struct.pack(">I", 1024))
            while not stop_drip.is_set():
                client_sock.sendall(b"a")
                stop_drip.wait(0.04)
        except OSError:
            pass

    drip_thread = threading.Thread(target=_drip_sender, daemon=True)
    try:
        server_sock.settimeout(2.0)
        drip_thread.start()
        started = time.monotonic()
        with pytest.raises(TimeoutError):
            recv_frame(
                server_sock,
                max_header_bytes=MAX_HELLO_HEADER_BYTES,
                allow_arrays=False,
                deadline=started + 0.2,
            )
        elapsed = time.monotonic() - started
        assert elapsed < 0.8
        assert server_sock.gettimeout() == pytest.approx(2.0)
    finally:
        stop_drip.set()
        client_sock.close()
        server_sock.close()
        drip_thread.join(timeout=2.0)


def test_remote_weight_sync_stop_interrupts_slow_hello() -> None:
    import socket
    import threading
    import time

    from dimos.inference.wire import recv_frame

    hello_received = threading.Event()
    peer_closed = threading.Event()
    server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server_sock.bind(("127.0.0.1", 0))
    server_sock.listen(1)
    server_sock.settimeout(5.0)
    port = int(server_sock.getsockname()[1])

    def _slow_hello_server() -> None:
        conn: socket.socket | None = None
        try:
            conn, _addr = server_sock.accept()
            conn.settimeout(5.0)
            recv_frame(conn)
            hello_received.set()
            try:
                if conn.recv(1) == b"":
                    peer_closed.set()
            except OSError:
                peer_closed.set()
        except OSError:
            pass
        finally:
            if conn is not None:
                conn.close()

    spec = _tiny_spec()
    norm = _tiny_norm()
    local_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")
    local_runtime = build_learner("residual", spec, norm, local_cfg)
    assert isinstance(local_runtime, OnlineChunkRuntime)
    server_thread = threading.Thread(target=_slow_hello_server, daemon=True)
    sync_client = RemoteWeightSyncClient(
        f"127.0.0.1:{port}",
        "tok",
        spec,
        local_runtime,
        timeout_s=10.0,
    )
    try:
        server_thread.start()
        sync_client.start(interval_s=0.1)
        assert hello_received.wait(timeout=5.0), "client never sent hello"

        started = time.monotonic()
        sync_client.stop()
        elapsed = time.monotonic() - started

        assert elapsed < 2.0, f"stop() blocked for {elapsed:.2f}s while hello was pending"
        assert sync_client._thread is None or not sync_client._thread.is_alive()
        assert sync_client._sock is None
        assert sync_client._connecting_sock is None
        assert peer_closed.wait(timeout=2.0), "server did not observe client socket close"
        leaked_sync = [
            thr.name
            for thr in threading.enumerate()
            if thr.is_alive() and thr.name == "OnlineWeightSync"
        ]
        assert leaked_sync == [], f"leaked weight sync threads: {leaked_sync}"
    finally:
        sync_client.stop()
        local_runtime.close()
        server_sock.close()
        server_thread.join(timeout=2.0)


def test_copy_state_to_device_stages_cross_cuda_via_cpu() -> None:
    from dimos.models.policy.live_diffusion import LiveDiffusionModel
    from dimos.training.online.runtime import _copy_state_to_device

    calls: list[tuple[str, str, bool]] = []

    class _FakeDeviceTensor(torch.Tensor):
        _fake_device: torch.device

        @staticmethod
        def __new__(cls, data: torch.Tensor, fake_device: torch.device) -> _FakeDeviceTensor:
            tensor = torch.Tensor._make_subclass(cls, data, require_grad=False)
            tensor._fake_device = fake_device
            return tensor

        @property
        def device(self) -> torch.device:  # type: ignore[override]
            return self._fake_device

        def detach(self) -> _FakeDeviceTensor:
            return _FakeDeviceTensor(torch.Tensor.detach(self), self._fake_device)

        def to(self, *args: Any, **kwargs: Any) -> _FakeDeviceTensor:
            target = kwargs.get("device", args[0] if args else self._fake_device)
            target_dev = torch.device(target)
            copy_flag = bool(kwargs.get("copy", False))
            calls.append((str(self._fake_device), str(target_dev), copy_flag))
            return _FakeDeviceTensor(self.as_subclass(torch.Tensor).clone(), target_dev)

    # Cross-CUDA (cuda:1 -> cuda:0) must stage through CPU before landing on target GPU.
    src_cuda1 = _FakeDeviceTensor(torch.tensor([1.5, -2.5]), torch.device("cuda:1"))
    copied_cross = _copy_state_to_device(
        {"group": {"weight": src_cuda1}, "meta": [1.0, 2.0]},
        torch.device("cuda:0"),
    )
    assert calls == [("cuda:1", "cpu", True), ("cpu", "cuda:0", False)]
    assert copied_cross["group"]["weight"].device == torch.device("cuda:0")
    assert torch.equal(
        copied_cross["group"]["weight"].as_subclass(torch.Tensor),
        torch.tensor([1.5, -2.5]),
    )
    assert copied_cross["meta"] == [1.0, 2.0]

    # Same-CUDA (cuda:0 -> cuda:0) copies directly without an unnecessary CPU hop.
    calls.clear()
    src_cuda0 = _FakeDeviceTensor(torch.tensor([3.0]), torch.device("cuda:0"))
    copied_same = _copy_state_to_device({"weight": src_cuda0}, torch.device("cuda:0"))
    assert calls == [("cuda:0", "cuda:0", True)]
    assert copied_same["weight"].device == torch.device("cuda:0")

    # LiveDiffusionModel.clone_for_inference copies weights into an isolated eval replica.
    live_model = LiveDiffusionModel((16, 16, 3), dim=3, horizon=5)
    live_replica = live_model.clone_for_inference(torch.device("cpu"))
    assert live_replica.training is False
    src_weight = live_model.encoder.head.weight
    rep_weight = live_replica.encoder.head.weight
    assert torch.equal(src_weight, rep_weight)
    assert src_weight.data_ptr() != rep_weight.data_ptr()


def test_runtime_train_block_and_step_respect_stop_event(monkeypatch: pytest.MonkeyPatch) -> None:
    import threading

    runtime = build_learner(
        "live_diffusion",
        _tiny_spec(),
        _tiny_norm(),
        OnlineRuntimeConfig(batch=4, micro=2, updates=4, device="cpu", seed=1),
    )
    assert isinstance(runtime, OnlineChunkRuntime)
    try:
        runtime.add_episode(_tiny_episode(rows=12))

        # 1. Pre-set stop_event exits train_block immediately without running any step.
        preset = threading.Event()
        preset.set()
        assert runtime.train_block(updates=4, stop_event=preset) is None
        assert runtime.updates == 0

        # 2. stop_event set mid-step exits between microbatches without optimizer step.
        mid_step = threading.Event()
        orig_micro_loss = runtime._micro_loss
        micro_calls = 0

        def _stop_after_first_micro(shard: dict[str, NDArray[Any]]) -> torch.Tensor:
            nonlocal micro_calls
            micro_calls += 1
            out = orig_micro_loss(shard)
            mid_step.set()
            return out

        monkeypatch.setattr(runtime, "_micro_loss", _stop_after_first_micro)
        batch = runtime.sample_batch()
        assert batch is not None
        assert runtime.step(batch, stop_event=mid_step) is None
        assert micro_calls == 1
        assert runtime.updates == 0

        # 3. stop_event set after first update in train_block stops early with partial stats.
        monkeypatch.setattr(runtime, "_micro_loss", orig_micro_loss)
        after_one = threading.Event()
        orig_step = runtime.step

        def _stop_after_first_update(
            batch_in: dict[str, NDArray[Any]],
            *,
            stop_event: threading.Event | None = None,
        ) -> float | None:
            loss_val = orig_step(batch_in, stop_event=stop_event)
            after_one.set()
            return loss_val

        monkeypatch.setattr(runtime, "step", _stop_after_first_update)
        stats = runtime.train_block(updates=4, stop_event=after_one)
        assert stats is not None
        assert stats["updates"] == 1
        assert runtime.updates == 1
    finally:
        runtime.close()


def _make_hdf5_episode_bytes(
    outcome: str = "success", rows: int = 12, offset: float = 0.0
) -> bytes:
    from dimos.imitation.live.episode import EpisodeRecorder

    recorder = EpisodeRecorder(number=0, rate=20.0)
    image = np.full((16, 16, 3), 120, dtype=np.uint8)
    for step_idx in range(rows):
        qpos = np.array(
            [offset + 0.02 * step_idx, -0.01 * step_idx, 0.05],
            dtype=np.float32,
        )
        sample = {
            "time": step_idx * 0.05,
            "image": image,
            "qpos": qpos,
            "qvel": np.zeros(3, dtype=np.float32),
        }
        recorder.begin(sample, "human")
        next_sample = {
            "time": (step_idx + 1) * 0.05,
            "image": image,
            "qpos": qpos + np.array([0.01, 0.0, 0.0], dtype=np.float32),
            "qvel": np.zeros(3, dtype=np.float32),
        }
        recorder.finish(next_sample)
    return recorder.to_hdf5_bytes(outcome=outcome, replay_of=-1)


def test_discard_reset_bumps_generation_and_syncs_replacement_weights(tmp_path: Path) -> None:
    import threading
    import time

    from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer

    spec = _tiny_spec()
    norm = _tiny_norm()
    run_dir = tmp_path / "reset_gen_run"
    srv = LiveLearnerServer(
        LearnerConfig(
            run_dir=run_dir,
            host="127.0.0.1",
            port=0,
            token="gen-tok",
            backend="residual",
            autonorm=1,
            batch=4,
            micro=4,
            updates=1,
            min_rows=1000,
            device="cpu",
            precision="fp32",
            save_every_s=9999.0,
        )
    )
    srv_thread: threading.Thread | None = None
    local_runtime: OnlineChunkRuntime | None = None
    sync_client: RemoteWeightSyncClient | None = None
    try:
        port = srv.bind()
        srv_thread = threading.Thread(target=srv.serve, daemon=True)
        srv_thread.start()

        local_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")
        built = build_learner("residual", spec, norm, local_cfg)
        assert isinstance(built, OnlineChunkRuntime)
        local_runtime = built

        sync_client = RemoteWeightSyncClient(
            f"127.0.0.1:{port}", "gen-tok", spec, local_runtime, half=False
        )
        # Connect first so spec.json is registered via hello.
        assert sync_client.pull_once() is False

        ep_bytes = _make_hdf5_episode_bytes(outcome="success", rows=10)
        ep_arr = np.frombuffer(ep_bytes, dtype=np.uint8)
        reply = srv._receive_episode({"outcome": "success", "replay_of": -1}, {"data": ep_arr})
        assert "saved_file" in reply

        deadline = time.monotonic() + 15.0
        while srv.algo is None and time.monotonic() < deadline:
            time.sleep(0.05)
        assert srv.algo is not None
        gen_first = srv._generation
        srv.algo.updates = 5

        assert sync_client.pull_once() is True
        assert local_runtime.updates == 5
        assert sync_client.pull_once() is False

        # Undo below autonorm resets self.algo and bumps generation.
        discard_reply = srv._discard_last_episode()
        assert discard_reply["discarded"] is not None
        assert srv.algo is None
        gen_reset = srv._generation
        assert gen_reset != gen_first

        # Polling during the reset window must not block syncing the later replacement learner.
        assert sync_client.pull_once() is False

        # Re-upload triggers a replacement learner whose update count (0) is below client's last (5).
        reply2 = srv._receive_episode({"outcome": "success", "replay_of": -1}, {"data": ep_arr})
        assert "saved_file" in reply2
        deadline = time.monotonic() + 15.0
        while srv.algo is None and time.monotonic() < deadline:
            time.sleep(0.05)
        assert srv.algo is not None
        assert srv.algo.updates == 0
        assert srv._generation != gen_first
        assert srv._generation != gen_reset

        assert sync_client.pull_once() is True
        assert local_runtime.updates == 0
    finally:
        if sync_client is not None:
            sync_client.stop()
        if local_runtime is not None:
            local_runtime.close()
        srv.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_failed_episodes_preserved_on_resume_and_offline_training(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import json
    import time

    from dimos.imitation.live.episode import load_episode
    from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer, train_offline
    from dimos.training.online import registry as online_registry

    spec = _tiny_spec()
    norm = _tiny_norm()
    run_dir = tmp_path / "failed_resume_run"
    ep_dir = run_dir / "episodes"
    ep_dir.mkdir(parents=True)
    (run_dir / "spec.json").write_text(json.dumps(spec), encoding="utf-8")
    (run_dir / "norm.json").write_text(json.dumps(norm), encoding="utf-8")

    ok_path = ep_dir / "000000.hdf5"
    fail_path = ep_dir / "000001.hdf5"
    ok_path.write_bytes(_make_hdf5_episode_bytes(outcome="success", rows=12, offset=0.1))
    fail_path.write_bytes(_make_hdf5_episode_bytes(outcome="failure", rows=10, offset=0.7))
    ledger_lines = [
        json.dumps(
            {"file": "000000.hdf5", "outcome": "success", "replay_of": -1, "rows": 12, "human": 1.0}
        ),
        json.dumps(
            {"file": "000001.hdf5", "outcome": "failure", "replay_of": -1, "rows": 10, "human": 1.0}
        ),
    ]
    (run_dir / "episodes.jsonl").write_text("\n".join(ledger_lines) + "\n", encoding="utf-8")

    recorded_by_run: list[list[tuple[str, tuple[int, ...], tuple[int, ...]]]] = []

    class _RecordingCustomLearner:
        def __init__(self) -> None:
            self.updates = 0
            self._rows = 0
            self.seen: list[tuple[str, tuple[int, ...], tuple[int, ...]]] = []
            recorded_by_run.append(self.seen)

        @property
        def num_rows(self) -> int:
            return self._rows

        def add_episode(self, ep: dict[str, Any]) -> int:
            qpos = np.asarray(ep["qpos"])
            image = np.asarray(ep["image"])
            action = np.asarray(ep["action"])
            assert len(qpos) == len(action)
            outcome = str(ep["attrs"]["outcome"])
            self.seen.append((outcome, tuple(qpos.shape), tuple(image.shape)))
            self._rows += len(qpos)
            return len(qpos)

        def pop_last_episode(self) -> int:
            return 0

        def infer(
            self, header: dict[str, Any], arrays: dict[str, NDArray[Any]]
        ) -> tuple[NDArray[np.float32], dict[str, Any]]:
            del header, arrays
            return np.zeros((4, 3), dtype=np.float32), {"updates": self.updates}

        def train_block(
            self,
            updates: int | None = None,
            *,
            stop_event: Any = None,
        ) -> dict[str, float | int] | None:
            del stop_event
            self.updates += 1 if updates is None else updates
            return {
                "loss": 0.1,
                "updates": self.updates,
                "rows": self._rows,
                "samples_per_s": 10.0,
            }

        def save_checkpoint(self, out_dir: Path) -> Path:
            ckpt = out_dir / "checkpoint.pt"
            ckpt.write_bytes(b"custom")
            return ckpt

        def load_checkpoint(self, path: Path, *, weights_only_init: bool = False) -> bool:
            del path, weights_only_init
            return True

        def close(self) -> None:
            return None

    def _custom_factory(
        _spec: dict[str, Any],
        _norm: dict[str, Any],
        _cfg: OnlineRuntimeConfig,
        _kwargs: Mapping[str, Any],
    ) -> OnlineLearnerSpec:
        return _RecordingCustomLearner()

    monkeypatch.setitem(online_registry._BUILTIN_BACKENDS, "custom_grader", _custom_factory)

    # 1. Resume in LiveLearnerServer must pass complete failed episodes (with qpos/image/action).
    srv = LiveLearnerServer(
        LearnerConfig(
            run_dir=run_dir,
            backend="custom_grader",
            device="cpu",
            precision="fp32",
            save_every_s=9999.0,
        )
    )
    try:
        deadline = time.monotonic() + 10.0
        while srv.algo is None and time.monotonic() < deadline:
            time.sleep(0.05)
        assert srv.algo is not None
        assert recorded_by_run[0] == [
            ("success", (12, 3), (12, 16, 16, 3)),
            ("failure", (10, 3), (10, 16, 16, 3)),
        ]
    finally:
        srv.stop()

    # 2. train_offline must also pass complete failed episodes instead of skipping them.
    offline_stats = train_offline(
        LearnerConfig(
            run_dir=run_dir,
            backend="custom_grader",
            device="cpu",
            precision="fp32",
        ),
        steps=1,
        log_every=1,
    )
    assert offline_stats["updates"] >= 1
    assert recorded_by_run[1] == [
        ("success", (12, 3), (12, 16, 16, 3)),
        ("failure", (10, 3), (10, 16, 16, 3)),
    ]

    # 3. BC-only OnlineChunkRuntime cleanly ignores failed episodes without crashing.
    bc_runtime = build_learner(
        "residual",
        spec,
        norm,
        OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32"),
    )
    assert isinstance(bc_runtime, OnlineChunkRuntime)
    try:
        ok_ep = load_episode(ok_path)
        fail_ep = load_episode(fail_path)
        added_ok = bc_runtime.add_episode(ok_ep)
        assert added_ok > 0
        rows_before = bc_runtime.num_rows
        assert bc_runtime.add_episode(fail_ep) == 0
        assert bc_runtime.num_rows == rows_before
        assert bc_runtime.pop_last_episode() == 0
        assert bc_runtime.num_rows == rows_before
    finally:
        bc_runtime.close()


def test_residual_clone_for_inference_stages_non_cpu_base_via_cpu(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import copy

    import torch.nn as nn

    device_moves: list[str] = []
    deepcopy_devices: list[str] = []

    class _FakeCudaParam(torch.Tensor):
        _fake_device: torch.device

        @staticmethod
        def __new__(cls, data: torch.Tensor, fake_device: torch.device) -> _FakeCudaParam:
            tensor = torch.Tensor._make_subclass(cls, data, require_grad=False)
            tensor._fake_device = fake_device
            return tensor

        @property
        def device(self) -> torch.device:  # type: ignore[override]
            return self._fake_device

        def __deepcopy__(self, memo: dict[int, Any]) -> _FakeCudaParam:
            del memo
            return _FakeCudaParam(self.as_subclass(torch.Tensor).clone(), self._fake_device)

    class _FakeNonCpuBase(nn.Module):
        def __init__(self) -> None:
            super().__init__()
            self._weight = _FakeCudaParam(torch.ones(3), torch.device("cuda:1"))

        def parameters(self, recurse: bool = True) -> Any:
            del recurse
            yield self._weight

        def to(self, *args: Any, **kwargs: Any) -> _FakeNonCpuBase:
            target = kwargs.get("device", args[0] if args else "cpu")
            target_dev = torch.device(target)
            device_moves.append(str(target_dev))
            self._weight = _FakeCudaParam(self._weight.as_subclass(torch.Tensor), target_dev)
            return self

        def forward(self, images: torch.Tensor, qpos: torch.Tensor) -> torch.Tensor:
            del images
            return qpos.unsqueeze(1).expand(-1, 5, -1)

    orig_deepcopy = copy.deepcopy

    def _spy_deepcopy(obj: Any) -> Any:
        if isinstance(obj, _FakeNonCpuBase):
            deepcopy_devices.append(str(obj._weight.device))
        return orig_deepcopy(obj)

    monkeypatch.setattr(copy, "deepcopy", _spy_deepcopy)

    base = _FakeNonCpuBase()
    model = FrozenBaseResidualModel((16, 16, 3), dim=3, horizon=5, base_fn=base)
    # Reset move log after init and force fake cuda:1 location to simulate train_device placement.
    device_moves.clear()
    base._weight = _FakeCudaParam(base._weight.as_subclass(torch.Tensor), torch.device("cuda:1"))

    replica = model.clone_for_inference(torch.device("cpu"))
    assert deepcopy_devices == ["cpu"]
    assert device_moves == ["cpu", "cuda:1"]
    assert base._weight.device == torch.device("cuda:1")
    assert base.training is False
    assert isinstance(replica._base_fn, _FakeNonCpuBase)
    assert replica._base_fn is not base
    assert replica._base_fn._weight.device == torch.device("cpu")
    assert replica._base_fn.training is False

    # Even if deepcopy fails, original base must be restored to its original device and eval mode.
    def _failing_deepcopy(obj: Any) -> Any:
        del obj
        raise RuntimeError("boom")

    monkeypatch.setattr(copy, "deepcopy", _failing_deepcopy)
    device_moves.clear()
    with pytest.raises(RuntimeError, match="boom"):
        model.clone_for_inference(torch.device("cpu"))
    assert device_moves == ["cpu", "cuda:1"]
    assert base._weight.device == torch.device("cuda:1")
    assert base.training is False

    # Zero-parameter / zero-buffer nn.Module base clones cleanly without crashing.
    monkeypatch.setattr(copy, "deepcopy", orig_deepcopy)

    class _StatelessBase(nn.Module):
        def forward(self, images: torch.Tensor, qpos: torch.Tensor) -> torch.Tensor:
            del images
            return qpos.unsqueeze(1).expand(-1, 5, -1)

    stateless_model = FrozenBaseResidualModel(
        (16, 16, 3), dim=3, horizon=5, base_fn=_StatelessBase()
    )
    stateless_replica = stateless_model.clone_for_inference(torch.device("cpu"))
    assert isinstance(stateless_replica._base_fn, _StatelessBase)
    assert stateless_replica._base_fn.training is False


def test_remote_weight_sync_stop_interrupts_stalled_tls_handshake() -> None:
    import socket
    import threading
    import time

    handshake_started = threading.Event()
    peer_closed = threading.Event()
    server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server_sock.bind(("127.0.0.1", 0))
    server_sock.listen(1)
    server_sock.settimeout(5.0)
    port = int(server_sock.getsockname()[1])

    def _stalled_tls_server() -> None:
        conn: socket.socket | None = None
        try:
            conn, _addr = server_sock.accept()
            conn.settimeout(5.0)
            # Read TLS ClientHello bytes and never send ServerHello.
            chunk = conn.recv(64)
            if chunk:
                handshake_started.set()
            try:
                while conn.recv(64):
                    pass
                peer_closed.set()
            except OSError:
                peer_closed.set()
        except OSError:
            pass
        finally:
            if conn is not None:
                conn.close()

    spec = _tiny_spec()
    norm = _tiny_norm()
    local_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")
    local_runtime = build_learner("residual", spec, norm, local_cfg)
    assert isinstance(local_runtime, OnlineChunkRuntime)
    server_thread = threading.Thread(target=_stalled_tls_server, daemon=True)
    sync_client = RemoteWeightSyncClient(
        f"127.0.0.1:{port}",
        "tok",
        spec,
        local_runtime,
        timeout_s=10.0,
        tls=True,
    )
    try:
        server_thread.start()
        sync_client.start(interval_s=0.1)
        assert handshake_started.wait(timeout=5.0), "client never started TLS handshake"

        started = time.monotonic()
        sync_client.stop()
        elapsed = time.monotonic() - started

        assert elapsed < 2.0, f"stop() blocked for {elapsed:.2f}s during stalled TLS handshake"
        assert sync_client._thread is None or not sync_client._thread.is_alive()
        assert sync_client._sock is None
        assert sync_client._connecting_sock is None
        assert peer_closed.wait(timeout=2.0), "server did not observe wrapped TLS socket close"
        leaked_sync = [
            thr.name
            for thr in threading.enumerate()
            if thr.is_alive() and thr.name == "OnlineWeightSync"
        ]
        assert leaked_sync == [], f"leaked weight sync threads: {leaked_sync}"
    finally:
        sync_client.stop()
        local_runtime.close()
        server_sock.close()
        server_thread.join(timeout=2.0)


def test_remote_weight_sync_stop_interrupts_stalled_tcp_connect(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import errno
    import select as select_mod
    import socket as socket_mod
    import threading
    import time

    connect_started = threading.Event()
    registered_before_connect = False
    observed_select_timeouts: list[float | None] = []
    created_socks: list[_StalledConnectSocket] = []
    active_client: RemoteWeightSyncClient | None = None

    class _StalledConnectSocket:
        def __init__(self, family: int, sock_type: int, proto: int) -> None:
            self.family = family
            self.type = sock_type
            self.proto = proto
            self.blocking = True
            self.timeout: float | None = None
            self.closed = False
            self._closed_evt = threading.Event()
            created_socks.append(self)

        def setblocking(self, flag: bool) -> None:
            self.blocking = flag

        def settimeout(self, value: float | None) -> None:
            self.timeout = value

        def connect_ex(self, _addr: Any) -> int:
            nonlocal registered_before_connect
            if active_client is not None:
                connecting: object = active_client._connecting_sock
                registered_before_connect = connecting is self
            connect_started.set()
            return errno.EINPROGRESS

        def shutdown(self, _how: int) -> None:
            if self.closed:
                raise OSError(errno.EBADF, "closed")

        def close(self) -> None:
            self.closed = True
            self._closed_evt.set()

    def _fake_getaddrinfo(
        _host: Any, _port: Any, _family: int = 0, _type: int = 0
    ) -> list[tuple[Any, ...]]:
        return [
            (
                socket_mod.AF_INET,
                socket_mod.SOCK_STREAM,
                socket_mod.IPPROTO_TCP,
                "",
                ("127.0.0.1", 8299),
            )
        ]

    real_select = select_mod.select

    def _fake_select(
        rlist: list[Any],
        wlist: list[Any],
        xlist: list[Any],
        timeout: float | None = None,
    ) -> tuple[list[Any], list[Any], list[Any]]:
        for sock in (*rlist, *wlist, *xlist):
            if isinstance(sock, _StalledConnectSocket):
                observed_select_timeouts.append(timeout)
                if sock.closed:
                    raise ValueError("file descriptor cannot be a negative integer (-1)")
                sock._closed_evt.wait(timeout=timeout)
                if sock.closed:
                    raise ValueError("file descriptor cannot be a negative integer (-1)")
                return [], [], []
        return real_select(rlist, wlist, xlist, timeout)

    monkeypatch.setattr(socket_mod, "getaddrinfo", _fake_getaddrinfo)
    monkeypatch.setattr(socket_mod, "socket", _StalledConnectSocket)
    monkeypatch.setattr(select_mod, "select", _fake_select)

    spec = _tiny_spec()
    norm = _tiny_norm()
    local_cfg = OnlineRuntimeConfig(batch=4, micro=4, updates=1, device="cpu", precision="fp32")
    local_runtime = build_learner("residual", spec, norm, local_cfg)
    assert isinstance(local_runtime, OnlineChunkRuntime)
    sync_client = RemoteWeightSyncClient(
        "127.0.0.1:8299",
        "tok",
        spec,
        local_runtime,
        timeout_s=10.0,
    )
    active_client = sync_client
    try:
        sync_client.start(interval_s=0.1)
        assert connect_started.wait(timeout=5.0), "client never started TCP connect"
        assert registered_before_connect is True

        started = time.monotonic()
        sync_client.stop()
        elapsed = time.monotonic() - started

        assert elapsed < 2.0, f"stop() blocked for {elapsed:.2f}s during stalled TCP connect"
        assert sync_client._thread is None or not sync_client._thread.is_alive()
        assert sync_client._sock is None
        assert sync_client._connecting_sock is None
        assert created_socks and all(s.closed for s in created_socks)
        assert observed_select_timeouts
        assert all(t is not None and t <= 0.15 for t in observed_select_timeouts)
        leaked_sync = [
            thr.name
            for thr in threading.enumerate()
            if thr.is_alive() and thr.name == "OnlineWeightSync"
        ]
        assert leaked_sync == [], f"leaked weight sync threads: {leaked_sync}"

        # Without stop(), stalled connect still honors timeout_s and closes the socket cleanly.
        timeout_client = RemoteWeightSyncClient(
            "127.0.0.1:8299",
            "tok",
            spec,
            local_runtime,
            timeout_s=0.15,
        )
        active_client = timeout_client
        t0 = time.monotonic()
        with pytest.raises(TimeoutError, match="connect timed out"):
            timeout_client.pull_once()
        assert time.monotonic() - t0 < 1.0
        assert timeout_client._connecting_sock is None
        assert created_socks[-1].closed is True
    finally:
        sync_client.stop()
        local_runtime.close()
