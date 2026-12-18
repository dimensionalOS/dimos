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
import pytest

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


def _sample(ts: float, qpos: np.ndarray) -> dict[str, object]:
    return {
        "time": ts,
        "qpos": qpos.astype(np.float32),
        "qvel": np.zeros_like(qpos, dtype=np.float32),
        "image": np.full((16, 16, 3), int((ts * 20) % 255), dtype=np.uint8),
    }


def test_episode_roundtrip_and_segment_isolated_action_windows(tmp_path: Path) -> None:
    rec = EpisodeRecorder(number=1, rate=20.0)
    dt = 0.05
    for step in range(12):
        sample = _sample(step * dt, np.array([step * 0.05, 0.02], dtype=np.float32))
        rec.finish(sample)
        rec.begin(sample, "human")
        if step == 5:
            rec.boundary(sample, "takeover")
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
    assert buf.row_count == 12
    assert not hasattr(buf, "n")
    batch = buf.sample(8)
    assert batch["actions"].shape == (8, 5, 2)
    buf.pop(2)
    assert buf.row_count == 10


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
    for step in range(1, 13):
        qs.append(np.array([step * 0.05, step * 0.02, 0.01], dtype=np.float32))
    for _ in range(8):
        qs.append(qs[-1].copy())
    for _ in range(1, 13):
        qs.append(qs[-1] + np.array([0.05, 0.02, 0.0], dtype=np.float32))
    for _ in range(8):
        qs.append(qs[-1].copy())

    for step, qpos in enumerate(qs):
        sample = _sample(step * dt, qpos)
        rec.finish(sample)
        rec.begin(sample, "human")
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
        "".join(json.dumps(entry) + "\n" for entry in ledger), encoding="utf-8"
    )

    # Reject overlapping and pre-existing destinations without deleting raw runs.
    with pytest.raises(ValueError, match="overlap"):
        clean_run(src, src, autonorm=1)
    with pytest.raises(ValueError, match="overlap"):
        clean_run(src, tmp_path, autonorm=1)
    with pytest.raises(ValueError, match="overlap"):
        clean_run(src, src / "nested", autonorm=1)
    assert ep_file.is_file()

    existing_dst = tmp_path / "existing"
    existing_dst.mkdir()
    marker = existing_dst / "keep.txt"
    marker.write_text("keep", encoding="utf-8")
    with pytest.raises(FileExistsError):
        clean_run(src, existing_dst, autonorm=1)
    assert marker.is_file()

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
    for step in range(10):
        qpos = np.array([step * 0.02, 0.05], dtype=np.float32)
        sample = _sample(step * dt, qpos)
        rec.finish(sample)
        rec.begin(sample, "policy", command=qpos + np.array([0.02, 0.0], dtype=np.float32))
    s_to = _sample(10 * dt, np.array([0.2, 0.05], dtype=np.float32))
    rec.boundary(s_to, "takeover")
    for step in range(10, 16):
        qpos = np.array([step * 0.02, 0.05], dtype=np.float32)
        sample = _sample(step * dt, qpos)
        rec.finish(sample)
        rec.begin(sample, "human")
    s_hb = _sample(16 * dt, np.array([0.32, 0.05], dtype=np.float32))
    rec.boundary(s_hb, "hand_back")
    for step in range(16, 24):
        qpos = np.array([step * 0.02, 0.05], dtype=np.float32)
        sample = _sample(step * dt, qpos)
        rec.finish(sample)
        rec.begin(sample, "policy", command=qpos + np.array([0.02, 0.0], dtype=np.float32))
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


def test_action_windows_stops_at_incomplete_transition_gap(tmp_path: Path) -> None:
    rec = EpisodeRecorder(number=1, rate=20.0)
    timestamps = [
        0.00,
        0.05,
        0.10,
        0.15,
        0.20,
        # 250ms stall between row 4 and row 5 -> row 4 has complete=False within segment 0.
        0.45,
        0.50,
        0.55,
        0.60,
        0.65,
        0.70,
    ]
    for step in range(len(timestamps) - 1):
        sample = _sample(timestamps[step], np.array([step * 0.1, 0.02], dtype=np.float32))
        rec.finish(sample)
        rec.begin(sample, "human")
    rec.finish(_sample(timestamps[-1], np.array([1.0, 0.02], dtype=np.float32)))

    ep_path = tmp_path / "gap_episode.hdf5"
    save_bytes_atomic(ep_path, rec.to_hdf5_bytes("success", replay_of=-1))
    ep = load_episode(ep_path)

    assert len(ep["qpos"]) == 10
    assert bool(ep["complete"][4]) is False
    assert bool(np.all(ep["complete"][:4])) is True
    assert bool(np.all(ep["complete"][5:])) is True
    assert bool(np.all(ep["segment"] == 0)) is True

    starts = np.arange(len(ep["qpos"]), dtype=np.int64)
    actions, valid = action_windows(ep, starts, horizon=5)

    # Start at row 2: rows 2 and 3 are valid; window MUST stop before incomplete row 4
    # and never pull post-gap actions from row 5+ into offsets 2..4.
    assert np.array_equal(valid[2], np.array([1.0, 1.0, 0.0, 0.0, 0.0], dtype=np.float32))
    assert np.allclose(actions[2, 0], ep["action"][2])
    assert np.allclose(actions[2, 1], ep["action"][3])
    assert np.allclose(actions[2, 2], ep["action"][3])
    assert np.allclose(actions[2, 3], ep["action"][3])
    assert np.allclose(actions[2, 4], ep["action"][3])

    # Incomplete row 4 itself has zero valid horizon steps.
    assert np.array_equal(valid[4], np.zeros(5, dtype=np.float32))

    # Clean post-gap run starting at row 5 remains fully valid across horizon=5.
    assert np.array_equal(valid[5], np.ones(5, dtype=np.float32))
    assert np.allclose(actions[5, 0], ep["action"][5])
    assert np.allclose(actions[5, 4], ep["action"][9])


def test_load_episode_rejects_bomb_softlink_and_unexpected_keys(tmp_path: Path) -> None:
    import h5py

    rec = EpisodeRecorder(number=1, rate=20.0)
    for step in range(3):
        sample = _sample(step * 0.05, np.array([step * 0.05, 0.02], dtype=np.float32))
        rec.finish(sample)
        rec.begin(sample, "human")
    rec.finish(_sample(0.15, np.array([0.15, 0.02], dtype=np.float32)))
    base_bytes = rec.to_hdf5_bytes("success", replay_of=-1)

    # 1. Compressed dataset whose uncompressed size exceeds max_uncompressed_bytes is rejected pre-read.
    bomb_path = tmp_path / "bomb.hdf5"
    with h5py.File(bomb_path, "w") as handle:
        rows_group = handle.create_group("rows")
        rows_group.create_dataset(
            "image",
            data=np.zeros((64, 32, 32, 3), dtype=np.uint8),
            compression="gzip",
        )
        rows_group.create_dataset("qpos", data=np.zeros((64, 2), dtype=np.float32))
        rows_group.create_dataset("action", data=np.zeros((64, 2), dtype=np.float32))
        rows_group.create_dataset("source", data=np.ones(64, dtype=np.uint8))
        rows_group.create_dataset("segment", data=np.zeros(64, dtype=np.int64))
        rows_group.create_dataset("complete", data=np.ones(64, dtype=np.bool_))
        final_group = handle.create_group("final")
        final_group.create_dataset("image", data=np.zeros((32, 32, 3), dtype=np.uint8))
        final_group.create_dataset("qpos", data=np.zeros(2, dtype=np.float32))
    with pytest.raises(ValueError, match="uncompressed size"):
        load_episode(bomb_path, max_uncompressed_bytes=1024)

    # 2. Unexpected dataset key is rejected.
    extra_path = tmp_path / "extra.hdf5"
    extra_path.write_bytes(base_bytes)
    with h5py.File(extra_path, "r+") as handle:
        handle["rows"].create_dataset("extra_payload", data=np.zeros(3, dtype=np.float32))
    with pytest.raises(ValueError, match="unexpected keys"):
        load_episode(extra_path)

    # 3. SoftLink inside HDF5 group is rejected before reading.
    link_path = tmp_path / "softlink.hdf5"
    link_path.write_bytes(base_bytes)
    with h5py.File(link_path, "r+") as handle:
        del handle["rows/qvel"]
        handle["rows/qvel"] = h5py.SoftLink("/rows/qpos")
    with pytest.raises(ValueError, match="hard link"):
        load_episode(link_path)


def test_clean_episode_scales_pause_window_by_rate(tmp_path: Path) -> None:
    from dimos.imitation.live.episode import clean_episode_file

    def _make_ep(path: Path, *, rate: float, pause_ticks: int) -> None:
        rec = EpisodeRecorder(number=1, rate=rate)
        dt = 1.0 / rate
        q_start = np.array([0.0, 0.0], dtype=np.float32)
        qs = [q_start.copy() for _ in range(pause_ticks)] + [
            np.array([step * 0.05, 0.0], dtype=np.float32) for step in range(1, 13)
        ]
        for step, qpos in enumerate(qs):
            sample = _sample(step * dt, qpos)
            rec.finish(sample)
            rec.begin(sample, "human")
        rec.finish(_sample(len(qs) * dt, qs[-1].copy()))
        save_bytes_atomic(path, rec.to_hdf5_bytes("success", replay_of=-1))

    # At 40 Hz, human 0.25s pause window is 10 ticks: 6 motionless ticks stay, 12 get trimmed.
    src_short = tmp_path / "ep_40hz_short.hdf5"
    _make_ep(src_short, rate=40.0, pause_ticks=6)
    orig_s, kept_s = clean_episode_file(src_short, tmp_path / "out_short.hdf5", is_replay=False)
    assert kept_s == orig_s

    src_long = tmp_path / "ep_40hz_long.hdf5"
    _make_ep(src_long, rate=40.0, pause_ticks=12)
    orig_l, kept_l = clean_episode_file(src_long, tmp_path / "out_long.hdf5", is_replay=False)
    assert kept_l < orig_l - 8

    # At 10 Hz, human 0.25s pause window is round(2.5) = 2 ticks: 4 motionless ticks get trimmed.
    src_10hz = tmp_path / "ep_10hz.hdf5"
    _make_ep(src_10hz, rate=10.0, pause_ticks=4)
    orig_10, kept_10 = clean_episode_file(src_10hz, tmp_path / "out_10hz.hdf5", is_replay=False)
    assert kept_10 < orig_10 - 2
