# Online Post-Training Runtime (`dimos/training/online/`)

Pluggable online training, GPU capability probing, and low-latency weight synchronization shared across DimOS post-training workflows (Live Imitation, frozen VLA + residual heads, online RL / HIL-SERL, and external user setups).

## Package Split

- **`dimos/models/policy/`** — Model definitions & checkpoints (`LiveDiffusionModel`, `FrozenBaseResidualModel`, future VLA/LeRobot adapters).
- **`dimos/inference/`** — Serving & wire primitives (`chunking.py` smoothing/safety/auto-prefetch, `wire.py` TCP protocol + RTT probe).
- **`dimos/training/online/`** — Online runtime, contracts, GPU probe, weight sync & backend registry (this package).

| Module | Role |
| :--- | :--- |
| `spec.py` | `OnlineModelSpec` (chunk policy contract), `OnlineLearnerSpec` (arbitrary loop e.g. HIL-SERL/graders), `WeightSyncSpec`, and `TakeoverSpec`/`TakeoverAuthority` (aligned with `PolicyTeleopTask`). |
| `device.py` | Empirical ~150 ms `probe_local_gpu()` on top of `dimos/hosted/tags.py` (`local_train_infer`, `local_infer_only`, `remote_required`) and `resolve_learner_endpoint()` (`local -> hosted_lan -> remote -> collect_only`). |
| `runtime.py` | `OnlineChunkRuntime` (1-GPU `InferenceGate`, multi-GPU `--infer-device`/`--train-device`, replay rollback, v1 checkpoint compat) and `RemoteWeightSyncClient` (atomic `bf16` trainable-weight pulls for high-RTT cloud trainers). |
| `registry.py` | Built-in (`live_diffusion`, `residual`) and external `pkg.mod:factory` backend loader (`build_learner`). |

## Plugging In a Custom Model or Learner

1. **New chunk policy (`OnlineModelSpec`):** implement `prepare_device()`, `make_optimizers()`, `clone_for_inference()`, `predict_chunks()`, `loss()`, and `trainable_state_dict()` / `load_trainable_state_dict()` (plus `train()` / `eval()` via `nn.Module`), then pass `--backend my_pkg.my_mod:make_model` — `OnlineChunkRuntime` handles 1-GPU gating, multi-GPU split, replay rollback, and `bf16` weight sync automatically.
2. **Custom training loop (`OnlineLearnerSpec`, e.g. online RL / graders):** return an `OnlineLearnerSpec` directly from `my_pkg.my_mod:make_learner` to bypass `OnlineChunkRuntime` while reusing the TCP wire server (`dimos/inference/wire.py`).

## Quick CLI Checks

```bash
dimos imitation live probe --json                                                  # classify local GPU for 20 Hz online learning
dimos imitation live learner --run runs/task --backend residual --auto-probe       # tiny residual head over a frozen base
dimos imitation live learner --run runs/task --infer-device cuda:0 --train-device cuda:1  # dedicated 2-GPU split
```
