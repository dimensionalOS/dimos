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

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from dimos.imitation.live.episode import (
    EpisodeRecorder,
    ReplayBuffer,
    action_windows,
    bc_rows,
    clean_run,
    compute_normalization,
    load_episode,
    policy_rows,
    save_bytes_atomic,
)


def _sample(t: float, q: np.ndarray) -> dict[str, object]:
    return {
        "time": t,
        "qpos": q.astype(np.float32),
        "qvel": np.zeros_like(q, dtype=np.float32),
        "image": np.full((16, 16, 3), int((t * 20) % 255), dtype=np.uint8),
    }


def test_episode_roundtrip_and_segment_isolated_action_windows(tmp_path: Path) -> None:
    rec = EpisodeRecorder(number=1, rate=20.0)
    dt = 0.05
    for i in range(12):
        s = _sample(i * dt, np.array([i * 0.05, 0.02], dtype=np.float32))
        rec.finish(s)
        rec.begin(s, "human")
        if i == 5:
            rec.boundary(s, "takeover")
    rec.finish(_sample(12 * dt, np.array([0.6, 0.02], dtype=np.float32)))

    ep_path = tmp_path / "000000.hdf5"
    save_bytes_atomic(ep_path, rec.to_hdf5_bytes("success", replay_of=-1))
    ep = load_episode(ep_path)

    assert ep["attrs"]["outcome"] == "success"
    assert len(ep["qpos"]) == 12
    starts = np.arange(len(ep["qpos"]), dtype=np.int64)
    actions, valid = action_windows(ep, starts, horizon=5)
    assert actions.shape == (12, 5, 2)
    # Row 4 is right before the segment boundary at row 5: horizon indices past segment end are invalid.
    assert valid[4, 0] == 1.0
    assert valid[4, 2] == 0.0

    norm = compute_normalization([ep])
    rows = bc_rows(ep, norm, horizon=5)
    buf = ReplayBuffer(seed=0)
    buf.add(rows)
    assert len(buf) == 12
    batch = buf.sample(8)
    assert batch["actions"].shape == (8, 5, 2)


def test_clean_run_trims_boundary_pauses_preserves_interior_alignment_and_recomputes_norm(
    tmp_path: Path,
) -> None:
    src = tmp_path / "raw"
    dst = tmp_path / "clean"
    (src / "episodes").mkdir(parents=True)
    spec = {
        "rate": 20.0,
        "chunk": 5,
        "execute": 4,
        "dim": 3,
        "image_shape": [16, 16, 3],
    }
    (src / "spec.json").write_text(json.dumps(spec), encoding="utf-8")

    rec = EpisodeRecorder(number=1, rate=20.0)
    dt = 0.05
    # 8 head-pause ticks -> 12 active -> 8 interior fine-alignment ticks -> 12 active -> 8 tail-pause ticks
    qs: list[np.ndarray] = []
    start_q = np.array([0.0, 0.0, 0.01], dtype=np.float32)
    for _ in range(8):
        qs.append(start_q.copy())
    for i in range(1, 13):
        qs.append(np.array([i * 0.05, i * 0.02, 0.01], dtype=np.float32))
    for _ in range(8):
        qs.append(qs[-1].copy())
    for _ in range(1, 13):
        qs.append(qs[-1] + np.array([0.05, 0.02, 0.0], dtype=np.float32))
    for _ in range(8):
        qs.append(qs[-1].copy())

    for i, q in enumerate(qs):
        s = _sample(i * dt, q)
        rec.finish(s)
        rec.begin(s, "human")
    rec.finish(_sample(len(qs) * dt, qs[-1].copy()))

    ep_file = src / "episodes" / "000000.hdf5"
    save_bytes_atomic(ep_file, rec.to_hdf5_bytes("success", replay_of=-1))
    ledger = [
        {
            "file": "000000.hdf5",
            "outcome": "success",
            "replay_of": -1,
            "rows": len(qs),
            "human": 1.0,
        },
        {"file": "000001.hdf5", "outcome": "failure", "replay_of": -1, "rows": 5, "human": 1.0},
    ]
    (src / "episodes.jsonl").write_text(
        "".join(json.dumps(e) + "\n" for e in ledger), encoding="utf-8"
    )

    summary = clean_run(src, dst, autonorm=1)
    assert summary.episodes_in == 2
    assert summary.episodes_out == 1
    assert summary.rows_out < summary.rows_in
    assert (dst / "norm.json").is_file()

    cleaned = load_episode(dst / "episodes" / "000000.hdf5")
    # Head and tail pauses are trimmed, while the interior fine-alignment pause stays 1 contiguous segment.
    assert len(np.unique(cleaned["segment"])) == 1
    assert 28 <= len(cleaned["qpos"]) <= 34


def test_policy_rows_masks_pre_takeover_and_keeps_terminal_policy_segment(tmp_path: Path) -> None:
    rec = EpisodeRecorder(number=1, rate=20.0)
    dt = 0.05
    # 10 policy ticks -> takeover -> 6 human ticks -> hand_back -> 8 terminal policy ticks
    for i in range(10):
        q = np.array([i * 0.02, 0.05], dtype=np.float32)
        s = _sample(i * dt, q)
        rec.finish(s)
        rec.begin(s, "policy", command=q + np.array([0.02, 0.0], dtype=np.float32))
    s_to = _sample(10 * dt, np.array([0.2, 0.05], dtype=np.float32))
    rec.boundary(s_to, "takeover")
    for i in range(10, 16):
        q = np.array([i * 0.02, 0.05], dtype=np.float32)
        s = _sample(i * dt, q)
        rec.finish(s)
        rec.begin(s, "human")
    s_hb = _sample(16 * dt, np.array([0.32, 0.05], dtype=np.float32))
    rec.boundary(s_hb, "hand_back")
    for i in range(16, 24):
        q = np.array([i * 0.02, 0.05], dtype=np.float32)
        s = _sample(i * dt, q)
        rec.finish(s)
        rec.begin(s, "policy", command=q + np.array([0.02, 0.0], dtype=np.float32))
    rec.finish(_sample(24 * dt, np.array([0.48, 0.05], dtype=np.float32)))

    ep_path = tmp_path / "000000.hdf5"
    save_bytes_atomic(ep_path, rec.to_hdf5_bytes("success", replay_of=-1))
    ep = load_episode(ep_path)
    norm = compute_normalization([ep])

    p_rows = policy_rows(ep, norm, horizon=5, pre_takeover_ticks=4)
    assert p_rows is not None
    # First policy segment (10 rows) loses 4 pre-takeover rows -> 6 kept (indices 0..5).
    # Terminal policy segment (8 rows, no takeover after) keeps all 8 -> 6 + 8 = 14 rows total.
    assert len(p_rows["qpos"]) == 14
    # Row 5 (last kept before cutoff at 6) must NOT mark horizon steps >= 1 valid across the cutoff.
    assert p_rows["valid"][5, 0] == 1.0
    assert p_rows["valid"][5, 1] == 0.0
