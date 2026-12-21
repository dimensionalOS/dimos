# Modular 10 Hz Continuous G1 Skills (`examples/g1_skills`)

Single-pass privileged teachers, randomized multi-camera demo collection, 10 Hz continuous
multi-camera Action Chunking Transformer (ACT) visuomotor distillation, and SGS-guided
Intervention-DAgger executing strictly through the normal `unitree_g1_sonic_wbc` blueprint
(`SkillAction -> SkillChunkExecutor -> BodyTarget -> SonicDex1Task`) over frozen SONIC v1.1 + Dex1.

## Architecture

- **`visuomotor_codec.py`**: Strictly deployable 44D proprioception (grips, wrist 6D rotation,
  jaw openings, Dex1 shaft angles/efforts, waist/arm encoders, pelvis IMU gravity), 14D
  purely semantic goal conditioning (verb, hand, bottle family, tote slot), 25D+1 continuous
  10 Hz action codec with Gram-Schmidt 6D rotations, and nearest-neighbor uint16 depth resizing.
- **`harness.py`**: Stepped Sim2 harness with nominal MuJoCo parameter restoration across
  resets, solved contact auditing, genuine FIFO pose/jaw/image latency queues, lazy 10 Hz
  Filament rendering (head RGB-D + bilateral wrist RGB), RealSense depth noise/dropout,
  strict `hide_privileged=True` enforcement for camera-only evals, and portable `reset.json`
  scene/survey path resolution (`G1_SCENE_USD` / `G1_SURVEY_NPY` or sibling files).
- **`benchmarks.py`**: Deterministic, strictly disjoint splits (`train`: `100k/200k/300k`,
  `dev`: `10k/30k/50k`, `eval`: `20k/40k/60k`) and purely physical contact/pose graders
  for `Pick`, crowded `Place` (`occ0..5`), and 6-bottle bimanual `Carry`.
- **`collect_demos.py` / `demo_dataset.py`**: Parallel, resumable multi-camera teacher demo
  collector saving only physically verified passing episodes as per-frame chunked LZF HDF5
  files, plus `SkillChunkDataset` with geometry-preserving photometric/depth/proprio
  augmentation and optional RAM preloading.
- **`act_policy.py` / `train_act.py`**: Stride-16 ResNet-18 multi-camera CVAE ACT policy
  (head RGB-D + left/right wrist RGB) trained with CUDA BF16 AMP, TF32, EMA weights, cosine
  LR, differential pretrained backbone LR, and DAgger sample upweighting.
- **`dagger.py`**: Online `SuccessGuidedSampler` + `InterventionDAggerPolicy` focusing
  rollouts on borderline (~30–70% success) training seeds and saving only physically passing
  teacher-rescued trajectories.
- **`eval_skill.py`**: Unified single-pass evaluator grading `--policy privileged` and
  camera-only `--policy act` (including chained camera-only `Pick -> Place`) on the exact
  same held-out `eval` splits.
- **`pack_and_deliver.py`**: Composed end-to-end 6-bottle `Pack & Deliver` sequencer
  (`Pick -> Place × N -> Carry`) running strictly on deployable onboard observations
  (`ReadyStancePolicy` returning to SONIC `default_q`, Dex1 finger-shaft grasp confirmation
  with bounded retries, and `G1SkillModule` `ActionOffer` + ACT policy factory wiring for
  the live `unitree_g1_sonic_wbc` blueprint).

## Vast.ai RTX PRO 6000 GPU Runbook

### 1. Recommended Instance Specs
- **GPU:** 1× NVIDIA RTX PRO 6000 (96 GB VRAM, Blackwell / Ada)
- **CPU:** ≥ 16–32 vCPUs (parallel MuJoCo + Filament demo collection & DAgger workers)
- **RAM:** ≥ 64 GB (128 GB ideal for `--preload-ram`)
- **Disk:** ≥ 80 GB NVMe
- **Image:** Ubuntu 22.04/24.04 + CUDA 12.6+ + Python 3.12 (`libegl1`, `libgl1`, `libvulkan1`)

### 2. Sync Code & Local Assets (~3.8 GB)
From your Mac (replace `<HOST>` and `<PORT>` with Vast.ai SSH details):

```bash
# Sync dimos branch (or git clone + push/fetch codex/fix/observed-bottle-grasp)
rsync -azP --exclude '.git' --exclude '__pycache__' --exclude '.venv' \
  -e "ssh -p <PORT>" \
  ~/.codex/worktrees/reach19/dimos/ root@<HOST>:/workspace/dimos/

# Sync frozen SONIC weights, G1/Dex1 robot assets, DimOS data cache, and surveyed office scene
mkdir -p /tmp/g1_scene_bundle
cp ~/.codex/visualizations/2026/12/17/01a283aa-16a1-7741-904e-c717ed110c09/office20/capture/reset.json /tmp/g1_scene_bundle/
cp ~/.codex/visualizations/2026/12/17/01a283aa-16a1-7741-904e-c717ed110c09/reach-recovery/scene/Office.usdz /tmp/g1_scene_bundle/
cp ~/.codex/visualizations/2026/12/17/01a283aa-16a1-7741-904e-c717ed110c09/reach-recovery/scene/survey.npy /tmp/g1_scene_bundle/

rsync -azP -e "ssh -p <PORT>" /tmp/g1_scene_bundle/ root@<HOST>:/workspace/scene/
rsync -azP -e "ssh -p <PORT>" ~/.cache/dimos/sonic/ root@<HOST>:/root/.cache/dimos/sonic/
rsync -azP -e "ssh -p <PORT>" ~/.cache/dimos/robot_assets/ root@<HOST>:/root/.cache/dimos/robot_assets/
rsync -azP -e "ssh -p <PORT>" ~/.cache/dimos/data/ root@<HOST>:/root/.cache/dimos/data/
```

### 3. Environment Setup on the GPU Box

```bash
apt-get update && apt-get install -y libegl1 libgl1 libvulkan1 rsync
cd /workspace/dimos
uv pip install --python /venv/main/bin/python torch torchvision --index-url https://download.pytorch.org/whl/cu128
uv pip install --python /venv/main/bin/python -e ".[sim,learning,control,web,visualization]" \
  unitree-sdk2py-dimos gtsam-extended "onnxruntime-gpu>=1.21,<1.27"
source /venv/main/bin/activate
# Download SHA-256 verified NVIDIA SONIC v1.1 models directly on the GPU box (~15 s)
SONIC_MODEL_DIR="$HOME/.cache/dimos/sonic" python -m dimos.control.sonic.models --skip-motions

export DIMOS_SIMULATION=mujoco SIMULATION=mujoco LCM_DEFAULT_URL=memq:// DIMOS_TRANSPORT=lcm
export SONIC_MODEL_DIR="$HOME/.cache/dimos/sonic"
export SONIC_ROBOT_ASSETS_DIR="$HOME/.cache/dimos/robot_assets"
export DIMOS_DATA_CACHE="$HOME/.cache/dimos/data"
export DIMOS_DATA_MAX_DOWNLOAD_BYTES=1
export G1_SCENE_USD="/workspace/scene/Office.usdz"
export G1_SURVEY_NPY="/workspace/scene/survey.npy"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PXR_WORK_THREAD_LIMIT=2
export PYTHONPATH="/workspace/dimos"
REF="/workspace/scene/reset.json"

# Quick GPU + Filament sanity check (should print CUDA device name and True)
python -c "import torch; print(torch.cuda.get_device_name(0), torch.cuda.is_bf16_supported())"
```

### 4. Stage 1 — Collect Multi-Camera Teacher Datasets (Parallel CPU+GPU Rendering)

```bash
# Pick: 400 randomized training trials (~360 passing episodes, 25% with mid-approach bottle nudges)
python -m examples.g1_skills.collect_demos \
  --skill pick --reset-json "$REF" --output-dir /workspace/data/pick_bc \
  --split train --count 400 --workers 12 --recovery-fraction 0.25

# Crowded Place (occ0..5): 400 randomized Pick -> Place trials
python -m examples.g1_skills.collect_demos \
  --skill place --reset-json "$REF" --output-dir /workspace/data/place_bc \
  --split train --count 400 --workers 12

# 6-Bottle Carry: 300 randomized trials (~225 filtered 6/6 passing demos)
python -m examples.g1_skills.collect_demos \
  --skill carry --reset-json "$REF" --output-dir /workspace/data/carry_bc \
  --split train --count 300 --workers 12
```

### 5. Stage 2 — Train Camera-Only 10 Hz ACT Policies on RTX PRO 6000 (BF16)

```bash
# Pick ACT (~10-15 min on RTX PRO 6000)
python -m examples.g1_skills.train_act \
  --skill pick --data-dir /workspace/data/pick_bc --output-dir /workspace/runs/pick_act_v1 \
  --backbone resnet18 --pretrained --chunk-size 16 --d-model 512 --nhead 8 \
  --encoder-layers 4 --decoder-layers 6 --ffn-dim 2048 \
  --batch-size 96 --steps 25000 --lr 1e-4 --eval-every 1000 --preload-ram --device cuda

# Place ACT
python -m examples.g1_skills.train_act \
  --skill place --data-dir /workspace/data/place_bc --output-dir /workspace/runs/place_act_v1 \
  --backbone resnet18 --pretrained --chunk-size 16 --d-model 512 --nhead 8 \
  --encoder-layers 4 --decoder-layers 6 --ffn-dim 2048 \
  --batch-size 96 --steps 25000 --lr 1e-4 --eval-every 1000 --preload-ram --device cuda

# Carry ACT (longer horizon chunk_size=24)
python -m examples.g1_skills.train_act \
  --skill carry --data-dir /workspace/data/carry_bc --output-dir /workspace/runs/carry_act_v1 \
  --backbone resnet18 --pretrained --chunk-size 24 --d-model 512 --nhead 8 \
  --encoder-layers 4 --decoder-layers 6 --ffn-dim 2048 \
  --batch-size 96 --steps 35000 --lr 1e-4 --eval-every 1000 --preload-ram --device cuda
```

### 6. Stage 3 — Evaluate on `dev32`, Run SGS-DAgger Rounds, Then Freeze & Score Held-Out `eval32`

```bash
# Evaluate Pick ACT on dev32 (strictly camera-only, privileged=None, realistic camera noise/delay)
python -m examples.g1_skills.eval_skill \
  --skill pick --policy act --checkpoint /workspace/runs/pick_act_v1/best.pt \
  --reset-json "$REF" --split dev --count 32 --workers 8 --device cuda \
  --output /workspace/runs/pick_act_v1/dev32.json

# SGS-guided Intervention-DAgger Round 1 (mines borderline training seeds!)
python -m examples.g1_skills.dagger \
  --skill pick --reset-json "$REF" --checkpoint /workspace/runs/pick_act_v1/best.pt \
  --output-dir /workspace/data/pick_dagger --round 1 --pool-size 400 --batch-size 96 \
  --workers 8 --device cuda

# Fine-tune on BC + DAgger combined (2x upweighting on DAgger rescues)
python -m examples.g1_skills.train_act \
  --skill pick --data-dir /workspace/data/pick_bc --data-dir /workspace/data/pick_dagger \
  --resume-from /workspace/runs/pick_act_v1/best.pt \
  --output-dir /workspace/runs/pick_act_v2_dagger1 \
  --dagger-weight 2.5 --batch-size 96 --steps 10000 --lr 5e-5 --eval-every 500 \
  --preload-ram --device cuda

# Final Gate 3 evaluation on untouched held-out eval32 (target >= 90% camera-only!)
python -m examples.g1_skills.eval_skill \
  --skill pick --policy act --checkpoint /workspace/runs/pick_act_v2_dagger1/best.pt \
  --reset-json "$REF" --split eval --count 32 --workers 8 --device cuda \
  --output /workspace/runs/pick_act_v2_dagger1/eval32.json

# Full chained camera-only Pick -> Place on held-out eval32
python -m examples.g1_skills.eval_skill \
  --skill place --policy act \
  --pick-checkpoint /workspace/runs/pick_act_v2_dagger1/best.pt \
  --checkpoint /workspace/runs/place_act_v2_dagger1/best.pt \
  --reset-json "$REF" --split eval --count 32 --workers 8 --device cuda \
  --output /workspace/runs/place_act_v2_dagger1/eval32_chained.json
```

### 7. Stage 4 — Composed End-to-End `Pack & Deliver` (`Pick -> Place -> Carry`)

Runs all three frozen camera-only ACT checkpoints (or privileged teachers) in a single
continuous zero-reset Sim2 episode with closed-loop `default_q` stance transitions and
strictly onboard Dex1 finger-shaft grasp verification:

```bash
# Privileged teacher ceiling (0 -> 6 empty start, front_arc)
python -m examples.g1_skills.pack_and_deliver \
  --policy privileged --layout front_arc --split dev --count 8 --workers 4 \
  --reset-json "$REF" --output /tmp/priv_pack6.json

# Camera-only composed ACT (5 -> 6 -> Deliver single loose bottle + Carry, privileged=None)
python -m examples.g1_skills.pack_and_deliver \
  --policy act --layout one_loose --split eval --count 4 --workers 2 --device cpu \
  --pick-checkpoint /path/to/pick_act_v1_eval9688.pt \
  --place-checkpoint /path/to/place_act_v7_dev9062.pt \
  --carry-checkpoint /path/to/carry_act_v7_dev7500.pt \
  --pick-exec-horizon 4 --place-exec-horizon 1 --carry-exec-horizon 6 \
  --temporal-ensemble-k 0.0 --reset-json "$REF" --output /tmp/act_pack1_deliver.json

# Camera-only composed ACT (4 -> 6 -> Deliver in-distribution Amber + Carry, privileged=None)
python -m examples.g1_skills.pack_and_deliver \
  --policy act --layout two_loose --split eval --count 8 --workers 2 --device cpu \
  --pick-checkpoint /path/to/pick_act_v1_eval9688.pt \
  --place-checkpoint /path/to/place_act_v7_dev9062.pt \
  --carry-checkpoint /path/to/carry_act_v7_dev7500.pt \
  --pick-exec-horizon 4 --place-exec-horizon 1 --carry-exec-horizon 6 \
  --temporal-ensemble-k 0.0 --reset-json "$REF" --output /tmp/act_pack2_deliver.json

# Camera-only composed ACT (0 -> 6 -> Deliver full empty start, zero-shot across all 3 bottle families)
python -m examples.g1_skills.pack_and_deliver \
  --policy act --layout front_arc --split eval --count 8 --workers 2 --device cpu \
  --pick-checkpoint /path/to/pick_act_v1_eval9688.pt \
  --place-checkpoint /path/to/place_act_v7_dev9062.pt \
  --carry-checkpoint /path/to/carry_act_v7_dev7500.pt \
  --pick-exec-horizon 4 --place-exec-horizon 1 --carry-exec-horizon 6 \
  --temporal-ensemble-k 0.0 --canonical-bottle-family Amber \
  --reset-json "$REF" --output /tmp/act_pack6_deliver.json
```
