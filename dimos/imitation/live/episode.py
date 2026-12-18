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

"""Episode HDF5 storage, segment-safe BC action windows, replay buffer, and dataset cleaning."""

from __future__ import annotations

from dataclasses import dataclass
import io
import json
import math
import os
from pathlib import Path
import shutil
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray

SourceName = Literal["policy", "human", "replay"]
SOURCES: tuple[SourceName, ...] = ("policy", "human", "replay")
MAX_EPISODE_UNCOMPRESSED_BYTES = 2 * 1024 * 1024 * 1024
_ALLOWED_ROW_KEYS = frozenset(
    {"time", "image", "qpos", "qvel", "action", "source", "segment", "plan", "complete"}
)
_REQUIRED_ROW_KEYS = frozenset({"image", "qpos", "action", "source", "segment", "complete"})
_ALLOWED_FINAL_KEYS = frozenset({"image", "qpos"})
_REQUIRED_EPISODE_KEYS = frozenset(
    {"image", "qpos", "action", "source", "segment", "complete", "final_image", "final_qpos"}
)
_OPTIONAL_ROW_KEYS = ("qvel", "time", "plan")


class EpisodeRecorder:
    """In-memory recorder for one Live Imitation episode (policy, human, and replay rows)."""

    def __init__(self, number: int, rate: float) -> None:
        self.number = number
        self.rate = rate
        self.rows: list[dict[str, Any]] = []
        self.events: list[tuple[float, str]] = []
        self.segment = 0
        self.pending: dict[str, Any] | None = None
        self.last: dict[str, Any] | None = None

    def begin(
        self,
        sample: dict[str, Any],
        source: SourceName,
        command: NDArray[np.float32] | None = None,
        plan: int = -1,
    ) -> None:
        self.pending = {"sample": sample, "source": source, "command": command, "plan": plan}

    def finish(self, sample: dict[str, Any], interrupted: bool = False) -> None:
        if self.pending is None:
            return
        pending = self.pending
        self.pending = None
        prev = pending["sample"]
        dt = float(sample["time"]) - float(prev["time"])
        action = sample["qpos"] if pending["source"] == "human" else pending["command"]
        self.rows.append(
            {
                "time": float(prev["time"]),
                "image": np.asarray(prev["image"], dtype=np.uint8),
                "qpos": np.asarray(prev["qpos"], dtype=np.float32),
                "qvel": np.asarray(prev["qvel"], dtype=np.float32),
                "action": np.asarray(action, dtype=np.float32),
                "source": SOURCES.index(pending["source"]),
                "segment": self.segment,
                "plan": int(pending["plan"]),
                "complete": (not interrupted) and (0.75 / self.rate <= dt <= 1.25 / self.rate),
            }
        )
        self.last = sample

    def boundary(self, sample: dict[str, Any], event: str) -> None:
        self.finish(sample, interrupted=True)
        self.events.append((float(sample["time"]), event))
        self.segment += 1

    def human_fraction(self) -> float:
        if not self.rows:
            return 0.0
        return float(np.mean([row["source"] != 0 for row in self.rows]))

    def to_hdf5_bytes(self, outcome: str, replay_of: int = -1) -> bytes:
        """Serialize the episode into an in-memory HDF5 payload."""
        import h5py

        if not self.rows or self.last is None:
            raise ValueError("cannot serialize an empty episode")
        buf = io.BytesIO()
        with h5py.File(buf, "w") as handle:
            handle.attrs.update(
                number=self.number,
                outcome=outcome,
                rate=self.rate,
                replay_of=replay_of,
            )
            for key in self.rows[0]:
                arr = np.asarray([row[key] for row in self.rows])
                kw: dict[str, Any] = {"compression": "lzf"} if key == "image" else {}
                handle.create_dataset(f"rows/{key}", data=arr, **kw)
            handle["final/image"] = np.asarray(self.last["image"], dtype=np.uint8)
            handle["final/qpos"] = np.asarray(self.last["qpos"], dtype=np.float32)
            handle["events"] = np.asarray([ts for ts, _ in self.events], dtype=np.float64)
            handle.attrs["event_names"] = [name for _, name in self.events]
        return buf.getvalue()


def save_bytes_atomic(path: Path, data: bytes) -> None:
    """Write ``data`` to ``path`` atomically via a temporary sibling file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


def segment_ends(segment: NDArray[np.int64]) -> NDArray[np.int64]:
    """Compute exclusive end index for each row's contiguous segment."""
    count = len(segment)
    end = np.empty(count, dtype=np.int64)
    for idx in range(count - 1, -1, -1):
        end[idx] = idx + 1 if idx == count - 1 or segment[idx] != segment[idx + 1] else end[idx + 1]
    return end


def _inspect_hdf5_group(
    handle: Any,
    group_name: str,
    allowed_keys: frozenset[str],
    required_keys: frozenset[str],
    h5py_mod: Any,
    *,
    prior_bytes: int,
    max_uncompressed_bytes: int,
) -> tuple[Any, list[str], int]:
    link = handle.get(group_name, getlink=True)
    if not isinstance(link, h5py_mod.HardLink):
        raise ValueError(f"episode HDF5 group {group_name!r} must be a hard link")
    group = handle[group_name]
    if not isinstance(group, h5py_mod.Group):
        raise ValueError(f"episode HDF5 member {group_name!r} must be a group")
    keys = list(group.keys())
    unknown = set(keys) - allowed_keys
    if unknown:
        raise ValueError(f"unexpected keys in episode HDF5 group {group_name!r}: {sorted(unknown)}")
    missing = required_keys - set(keys)
    if missing:
        raise ValueError(
            f"missing required keys in episode HDF5 group {group_name!r}: {sorted(missing)}"
        )
    total_bytes = prior_bytes
    for key in keys:
        member_link = group.get(key, getlink=True)
        if not isinstance(member_link, h5py_mod.HardLink):
            raise ValueError(f"episode HDF5 dataset '{group_name}/{key}' must be a hard link")
        member = group[key]
        if not isinstance(member, h5py_mod.Dataset):
            raise ValueError(f"episode HDF5 member '{group_name}/{key}' must be a dataset")
        if member.dtype.kind not in ("b", "i", "u", "f"):
            raise ValueError(
                f"episode HDF5 dataset '{group_name}/{key}' has unsupported dtype {member.dtype!r}"
            )
        total_bytes += math.prod(member.shape) * int(member.dtype.itemsize)
        if total_bytes > max_uncompressed_bytes:
            raise ValueError(
                f"episode uncompressed size {total_bytes} bytes exceeds "
                f"limit {max_uncompressed_bytes} bytes"
            )
    return group, keys, total_bytes


def load_episode(
    path: Path,
    *,
    max_uncompressed_bytes: int = MAX_EPISODE_UNCOMPRESSED_BYTES,
) -> dict[str, Any]:
    """Load an episode HDF5 file into NumPy arrays plus metadata."""
    import h5py

    if max_uncompressed_bytes <= 0:
        raise ValueError(f"max_uncompressed_bytes must be positive, got {max_uncompressed_bytes}")

    with h5py.File(path, "r") as handle:
        rows_group, row_keys, rows_bytes = _inspect_hdf5_group(
            handle,
            "rows",
            _ALLOWED_ROW_KEYS,
            _REQUIRED_ROW_KEYS,
            h5py,
            prior_bytes=0,
            max_uncompressed_bytes=max_uncompressed_bytes,
        )
        final_group, _, _ = _inspect_hdf5_group(
            handle,
            "final",
            _ALLOWED_FINAL_KEYS,
            _ALLOWED_FINAL_KEYS,
            h5py,
            prior_bytes=rows_bytes,
            max_uncompressed_bytes=max_uncompressed_bytes,
        )
        ep: dict[str, Any] = {key: rows_group[key][:] for key in row_keys}
        ep["final_image"] = final_group["image"][:]
        ep["final_qpos"] = final_group["qpos"][:]
        ep["attrs"] = dict(handle.attrs)
    if ep["segment"].ndim != 1:
        raise ValueError(f"episode rows/segment must be 1D, got shape {ep['segment'].shape}")
    ep["human"] = ep["source"] != SOURCES.index("policy")
    ep["segment_end"] = segment_ends(np.asarray(ep["segment"], dtype=np.int64))
    return ep


def validate_episode(ep: dict[str, Any], spec: dict[str, Any] | None = None) -> None:
    """Validate loaded episode keys, array ranks/dtypes, shapes, finiteness, and spec match."""
    missing = _REQUIRED_EPISODE_KEYS - set(ep.keys())
    if missing:
        raise ValueError(f"episode missing required keys: {sorted(missing)}")

    image = np.asarray(ep["image"])
    qpos = np.asarray(ep["qpos"])
    action = np.asarray(ep["action"])
    source = np.asarray(ep["source"])
    segment = np.asarray(ep["segment"])
    complete = np.asarray(ep["complete"])
    final_image = np.asarray(ep["final_image"])
    final_qpos = np.asarray(ep["final_qpos"])

    if image.ndim != 4 or image.dtype != np.uint8:
        raise ValueError(f"episode image must be 4D uint8, got {image.shape} {image.dtype}")
    if final_image.ndim != 3 or final_image.dtype != np.uint8:
        raise ValueError(
            f"episode final_image must be 3D uint8, got {final_image.shape} {final_image.dtype}"
        )
    if qpos.ndim != 2 or qpos.dtype.kind not in ("i", "u", "f"):
        raise ValueError(f"episode qpos must be 2D numeric, got {qpos.shape} {qpos.dtype}")
    if action.ndim != 2 or action.dtype.kind not in ("i", "u", "f"):
        raise ValueError(f"episode action must be 2D numeric, got {action.shape} {action.dtype}")
    if final_qpos.ndim != 1 or final_qpos.dtype.kind not in ("i", "u", "f"):
        raise ValueError(
            f"episode final_qpos must be 1D numeric, got {final_qpos.shape} {final_qpos.dtype}"
        )
    if source.ndim != 1 or source.dtype.kind not in ("i", "u"):
        raise ValueError(f"episode source must be 1D integer, got {source.shape} {source.dtype}")
    if segment.ndim != 1 or segment.dtype.kind not in ("i", "u"):
        raise ValueError(f"episode segment must be 1D integer, got {segment.shape} {segment.dtype}")
    if complete.ndim != 1 or complete.dtype.kind not in ("b", "i", "u"):
        raise ValueError(
            f"episode complete must be 1D bool/integer, got {complete.shape} {complete.dtype}"
        )

    num_rows = int(qpos.shape[0])
    if num_rows < 1:
        raise ValueError("episode must contain at least 1 row")

    for row_name, row_arr in (
        ("image", image),
        ("qpos", qpos),
        ("action", action),
        ("source", source),
        ("segment", segment),
        ("complete", complete),
    ):
        if row_arr.shape[0] != num_rows:
            raise ValueError(
                f"episode {row_name} row count {row_arr.shape[0]} does not match qpos rows {num_rows}"
            )

    finite_checks: list[tuple[str, NDArray[Any]]] = [
        ("qpos", qpos),
        ("action", action),
        ("final_qpos", final_qpos),
    ]
    for opt_key in _OPTIONAL_ROW_KEYS:
        if opt_key not in ep:
            continue
        opt_arr = np.asarray(ep[opt_key])
        if opt_arr.ndim < 1 or opt_arr.shape[0] != num_rows:
            raise ValueError(
                f"episode {opt_key} shape {opt_arr.shape} does not match qpos rows {num_rows}"
            )
        if opt_key in ("qvel", "time"):
            if opt_arr.dtype.kind not in ("i", "u", "f"):
                raise ValueError(f"episode {opt_key} must be numeric, got {opt_arr.dtype}")
            finite_checks.append((opt_key, opt_arr))

    dim = int(qpos.shape[1])
    if dim < 1:
        raise ValueError(f"episode qpos dim must be >= 1, got {dim}")
    if action.shape[1] != dim or final_qpos.shape[0] != dim:
        raise ValueError(
            f"episode joint dims mismatch: qpos={dim}, action={action.shape[1]}, "
            f"final_qpos={final_qpos.shape[0]}"
        )
    if image.shape[1:] != final_image.shape:
        raise ValueError(
            f"episode image shape {image.shape[1:]} does not match final_image {final_image.shape}"
        )
    if any(side <= 0 for side in final_image.shape):
        raise ValueError(f"episode image shape must be positive, got {final_image.shape}")

    for finite_name, finite_arr in finite_checks:
        if not bool(np.all(np.isfinite(finite_arr))):
            raise ValueError(f"episode {finite_name} contains non-finite values")

    if spec is not None:
        if "dim" in spec:
            expected_dim = int(spec["dim"])
            if dim != expected_dim:
                raise ValueError(f"episode qpos dim {dim} does not match spec dim {expected_dim}")
        if "image_shape" in spec:
            expected_image_shape = [int(val) for val in spec["image_shape"]]
            if list(image.shape[1:]) != expected_image_shape:
                raise ValueError(
                    f"episode image shape {list(image.shape[1:])} does not match "
                    f"spec image_shape {expected_image_shape}"
                )


def _complete_run_ends(
    segment_end: NDArray[np.int64], complete: NDArray[np.bool_]
) -> NDArray[np.int64]:
    """Compute exclusive end index stopping at both segment boundaries and incomplete rows."""
    count = len(complete)
    eff_end = np.empty(count, dtype=np.int64)
    next_end = count
    for idx in range(count - 1, -1, -1):
        if not bool(complete[idx]):
            eff_end[idx] = idx
            next_end = idx
        else:
            next_end = min(int(segment_end[idx]), next_end)
            eff_end[idx] = next_end
    return eff_end


def action_windows(
    ep: dict[str, Any], starts: NDArray[np.int64], horizon: int
) -> tuple[NDArray[np.float32], NDArray[np.float32]]:
    """Build ``(len(starts), horizon, D)`` action chunks that never cross segment or gap boundaries."""
    end = _complete_run_ends(
        np.asarray(ep["segment_end"], dtype=np.int64),
        np.asarray(ep["complete"], dtype=bool),
    )
    offsets = np.arange(horizon, dtype=np.int64)[None, :]
    clamp_hi = np.maximum(starts[:, None], end[starts, None] - 1)
    idx = np.minimum(starts[:, None] + offsets, clamp_hi)
    valid = starts[:, None] + offsets < end[starts, None]
    return np.asarray(ep["action"][idx], dtype=np.float32), valid.astype(np.float32)


def normalize_array(values: NDArray[Any], stats: dict[str, list[float]]) -> NDArray[np.float32]:
    mean = np.asarray(stats["mean"], dtype=np.float64)
    std = np.asarray(stats["std"], dtype=np.float64)
    return ((np.asarray(values, dtype=np.float64) - mean) / std).astype(np.float32)


def bc_rows(ep: dict[str, Any], norm: dict[str, Any], horizon: int) -> dict[str, NDArray[Any]]:
    """Extract normalized BC training rows for every human/replay row in ``ep``."""
    starts = np.flatnonzero(ep["human"]).astype(np.int64)
    actions, valid = action_windows(ep, starts, horizon)
    return {
        "images": np.asarray(ep["image"][starts], dtype=np.uint8),
        "qpos": normalize_array(ep["qpos"][starts], norm["qpos"]),
        "actions": normalize_array(actions, norm["action"]),
        "valid": valid,
    }


def policy_rows(
    ep: dict[str, Any],
    norm: dict[str, Any],
    horizon: int,
    *,
    pre_takeover_ticks: int = 30,
) -> dict[str, NDArray[Any]] | None:
    """Extract normalized IWR/Sirius rows from un-intervened policy segments in ``ep``.

    For every policy segment followed by a human takeover, the trailing
    ``pre_takeover_ticks`` rows are masked out and ``segment_end`` is clamped to
    the mask cutoff so ``horizon``-step action chunks never peek into the
    mistake window leading into the intervention. Terminal policy segments that
    finish a successful episode without takeover are kept in full.
    """
    src = np.asarray(ep["source"], dtype=np.int64)
    seg = np.asarray(ep["segment"], dtype=np.int64)
    count = len(src)
    policy_idx = SOURCES.index("policy")
    mask_n = max(0, int(pre_takeover_ticks))

    eff_end = np.asarray(ep["segment_end"], dtype=np.int64).copy()
    keep_starts: list[NDArray[np.int64]] = []
    start_idx = 0
    while start_idx < count:
        if src[start_idx] != policy_idx:
            start_idx += 1
            continue
        end_idx = start_idx
        while end_idx < count and src[end_idx] == policy_idx and seg[end_idx] == seg[start_idx]:
            end_idx += 1
        followed_by_takeover = end_idx < count
        cutoff = max(start_idx, end_idx - mask_n) if followed_by_takeover else end_idx
        if cutoff > start_idx:
            eff_end[start_idx:cutoff] = np.minimum(eff_end[start_idx:cutoff], cutoff)
            keep_starts.append(np.arange(start_idx, cutoff, dtype=np.int64))
        start_idx = end_idx

    if not keep_starts:
        return None
    starts = np.concatenate(keep_starts)
    ep_masked = {**ep, "segment_end": eff_end}
    actions, valid = action_windows(ep_masked, starts, horizon)
    return {
        "images": np.asarray(ep["image"][starts], dtype=np.uint8),
        "qpos": normalize_array(ep["qpos"][starts], norm["qpos"]),
        "actions": normalize_array(actions, norm["action"]),
        "valid": valid,
    }


def compute_normalization(
    episodes: list[dict[str, Any]],
    bounds: list[list[float]] | NDArray[Any] | None = None,
) -> dict[str, dict[str, list[float]]]:
    """Compute per-dimension mean/std over complete human rows (matching Stanford ``server.statistics``).

    Floors ``std`` at ``0.1`` for revolute/large-span joints (span > 0.5) and ``0.005`` for
    small-span gripper joints (span <= 0.5) so quiet joints do not blow up ``±8`` std clipping.
    """
    q_parts: list[NDArray[Any]] = []
    a_parts: list[NDArray[Any]] = []
    for ep in episodes:
        mask = np.asarray(ep["human"], dtype=bool)
        if "complete" in ep:
            complete_mask = mask & np.asarray(ep["complete"], dtype=bool)
            if np.any(complete_mask):
                mask = complete_mask
        if np.any(mask):
            q_parts.append(ep["qpos"][mask])
            a_parts.append(ep["action"][mask])
    qpos_all = np.concatenate(q_parts, axis=0).astype(np.float64)
    act_all = np.concatenate(a_parts, axis=0).astype(np.float64)

    dim = qpos_all.shape[1]
    if bounds is not None and len(bounds) == dim:
        bounds_arr = np.asarray(bounds, dtype=np.float64)
        floor = np.where((bounds_arr[:, 1] - bounds_arr[:, 0]) > 0.5, 0.1, 0.005)
    else:
        floor = np.full(dim, 0.1, dtype=np.float64)

    def _stats(arr: NDArray[Any]) -> dict[str, list[float]]:
        mean = np.mean(arr, axis=0, dtype=np.float64)
        std = np.maximum(np.std(arr, axis=0, dtype=np.float64), floor)
        return {"mean": mean.tolist(), "std": std.tolist()}

    return {"qpos": _stats(qpos_all), "action": _stats(act_all)}


class ReplayBuffer:
    """Host-RAM table of equal-keyed BC rows with doubling growth and uniform sampling."""

    def __init__(self, seed: int = 0) -> None:
        self.data: dict[str, NDArray[Any]] | None = None
        self.row_count = 0
        self.rng = np.random.default_rng(seed)

    def add(self, rows: dict[str, NDArray[Any]]) -> None:
        count = len(next(iter(rows.values())))
        if count == 0:
            return
        if self.data is None:
            cap = max(1024, 2 * count)
            self.data = {
                key: np.empty((cap, *arr.shape[1:]), dtype=arr.dtype) for key, arr in rows.items()
            }
        cap = len(next(iter(self.data.values())))
        if self.row_count + count > cap:
            new_cap = max(2 * cap, self.row_count + count)
            self.data = {
                key: np.concatenate(
                    [
                        arr[: self.row_count],
                        np.empty((new_cap - self.row_count, *arr.shape[1:]), dtype=arr.dtype),
                    ]
                )
                for key, arr in self.data.items()
            }
        for key, value in rows.items():
            self.data[key][self.row_count : self.row_count + count] = value
        self.row_count += count

    def pop(self, count: int) -> None:
        """Remove up to ``count`` most recently appended rows."""
        if count > 0:
            self.row_count = max(0, self.row_count - int(count))

    def __len__(self) -> int:
        return self.row_count

    def sample(self, batch_size: int) -> dict[str, NDArray[Any]]:
        if self.data is None or self.row_count == 0:
            raise RuntimeError("cannot sample from an empty ReplayBuffer")
        idx = np.sort(self.rng.integers(0, self.row_count, size=batch_size))
        return {key: arr[idx] for key, arr in self.data.items()}


@dataclass(frozen=True)
class CleanSummary:
    """Counts produced by :func:`clean_run`."""

    episodes_in: int
    episodes_out: int
    demos: int
    replays: int
    interventions: int
    rows_in: int
    rows_out: int


def _dead_pause_mask(
    source: NDArray[Any],
    segment: NDArray[Any],
    qpos: NDArray[Any],
    *,
    is_replay: bool,
    rate: float = 20.0,
    dim_thresh: NDArray[np.float64] | None = None,
) -> NDArray[np.bool_]:
    """Return a boolean mask trimming motionless reaction pauses at human segment boundaries.

    Only trims motionless runs at the head (after pressing start, before the hand moves the arm)
    and tail (after finishing the motion, before pressing save) of each human segment so slow
    interior fine-alignment motions are preserved intact.
    """
    count = len(source)
    eff_rate = float(rate) if math.isfinite(rate) and rate > 0.0 else 20.0
    win = max(1, round((0.5 if is_replay else 0.25) * eff_rate))
    dim = int(qpos.shape[1])
    base_thr = (
        np.asarray(dim_thresh, dtype=np.float64).reshape(dim)
        if dim_thresh is not None
        else np.full(dim, 0.015, dtype=np.float64)
    )
    thr = base_thr * (0.8 if is_replay else 1.0)

    trim = np.zeros(count, dtype=bool)
    seg_start = 0
    while seg_start < count:
        seg_end = seg_start + 1
        while (
            seg_end < count
            and segment[seg_end] == segment[seg_start]
            and source[seg_end] == source[seg_start]
        ):
            seg_end += 1
        if source[seg_start] != 0:
            head = seg_start
            while head + 1 < seg_end and bool(
                np.all(np.abs(qpos[head + 1] - qpos[seg_start]) < thr)
            ):
                head += 1
            if head == seg_end - 1:
                if seg_end - seg_start >= win:
                    trim[seg_start:seg_end] = True
            else:
                if head - seg_start >= win:
                    trim[seg_start:head] = True
                tail = seg_end - 1
                while tail - 1 > head and bool(
                    np.all(np.abs(qpos[tail - 1] - qpos[seg_end - 1]) < thr)
                ):
                    tail -= 1
                if (seg_end - 1) - tail >= win:
                    trim[tail + 1 : seg_end] = True
        seg_start = seg_end
    return trim


def clean_episode_file(
    src_path: Path,
    dst_path: Path,
    *,
    is_replay: bool,
    min_segment_len: int = 8,
    dim_thresh: NDArray[np.float64] | None = None,
    rate: float | None = None,
) -> tuple[int, int]:
    """Clean one HDF5 episode, trimming motionless pauses and re-indexing segments."""
    import h5py

    with h5py.File(src_path, "r") as fin:
        row_keys = list(fin["rows"].keys())
        rows = {key: fin[f"rows/{key}"][:] for key in row_keys}
        attrs = dict(fin.attrs)
        final_img = fin["final/image"][:]
        final_q = fin["final/qpos"][:]
        events = fin["events"][:]

    src = rows["source"]
    seg = rows["segment"]
    qpos = rows["qpos"]
    orig_human = int((src != 0).sum())
    if orig_human < min_segment_len:
        return orig_human, 0

    fallback_rate = (
        float(rate) if (rate is not None and math.isfinite(rate) and rate > 0.0) else 20.0
    )
    try:
        ep_rate = float(attrs.get("rate", fallback_rate))
    except (TypeError, ValueError):
        ep_rate = fallback_rate
    if not math.isfinite(ep_rate) or ep_rate <= 0.0:
        ep_rate = fallback_rate

    trim = _dead_pause_mask(
        src, seg, qpos, is_replay=is_replay, rate=ep_rate, dim_thresh=dim_thresh
    )
    keep = (src != 0) & (~trim)
    if int(keep.sum()) < min_segment_len:
        return orig_human, 0

    idx = np.flatnonzero(keep)
    new_seg = np.zeros(len(idx), dtype=seg.dtype)
    cur_seg = 0
    for pos in range(1, len(idx)):
        if (
            idx[pos] != idx[pos - 1] + 1
            or seg[idx[pos]] != seg[idx[pos - 1]]
            or src[idx[pos]] != src[idx[pos - 1]]
        ):
            cur_seg += 1
        new_seg[pos] = cur_seg

    valid_seg = np.ones(len(idx), dtype=bool)
    for seg_id in np.unique(new_seg):
        mask = new_seg == seg_id
        if int(mask.sum()) < min_segment_len:
            valid_seg[mask] = False
    idx = idx[valid_seg]
    new_seg = new_seg[valid_seg]
    if len(idx) < min_segment_len:
        return orig_human, 0

    _, remapped = np.unique(new_seg, return_inverse=True)
    new_seg = remapped.astype(seg.dtype)

    dst_path.parent.mkdir(parents=True, exist_ok=True)
    with h5py.File(dst_path, "w") as fout:
        for attr_key, attr_val in attrs.items():
            fout.attrs[attr_key] = 0 if attr_key == "decisions" else attr_val
        for row_key in row_keys:
            data = new_seg if row_key == "segment" else rows[row_key][idx]
            kw: dict[str, Any] = {"compression": "lzf"} if row_key == "image" else {}
            fout.create_dataset(f"rows/{row_key}", data=data, **kw)
        fout["final/image"] = final_img
        fout["final/qpos"] = final_q
        fout["events"] = events
    return orig_human, len(idx)


def clean_run(src_dir: Path, dst_dir: Path, *, autonorm: int = 10) -> CleanSummary:
    """Clean a Live Imitation run directory into ``dst_dir`` without mutating ``src_dir``."""
    src_resolved = src_dir.expanduser().resolve()
    dst_resolved = dst_dir.expanduser().resolve()
    if not src_resolved.is_dir():
        raise FileNotFoundError(f"source run directory does not exist: {src_resolved}")
    if not (src_resolved / "spec.json").is_file():
        raise FileNotFoundError(f"missing spec.json in source run directory: {src_resolved}")
    if not (src_resolved / "episodes.jsonl").is_file():
        raise FileNotFoundError(f"missing episodes.jsonl in source run directory: {src_resolved}")
    if (
        dst_resolved == src_resolved
        or src_resolved.is_relative_to(dst_resolved)
        or dst_resolved.is_relative_to(src_resolved)
    ):
        raise ValueError(
            f"dst_dir ({dst_resolved}) must not equal or overlap src_dir ({src_resolved})"
        )
    if dst_resolved.exists():
        raise FileExistsError(
            f"dst_dir already exists ({dst_resolved}); choose a new destination directory"
        )
    (dst_resolved / "episodes").mkdir(parents=True, exist_ok=False)
    shutil.copy2(src_resolved / "spec.json", dst_resolved / "spec.json")
    spec = json.loads((src_resolved / "spec.json").read_text(encoding="utf-8"))
    dim_thresh = 0.1 * np.asarray(spec["step"], dtype=np.float64) if "step" in spec else None
    spec_rate = float(spec["rate"]) if "rate" in spec else 20.0

    ledger = [
        json.loads(line)
        for line in (src_resolved / "episodes.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    new_ledger: list[dict[str, Any]] = []
    tot_in = 0
    tot_out = 0
    demos = 0
    replays = 0
    interventions = 0

    for entry in ledger:
        if entry.get("outcome") != "success":
            continue
        is_replay = int(entry.get("replay_of", -1)) >= 0
        out_name = f"{len(new_ledger):06d}.hdf5"
        orig_h, kept_h = clean_episode_file(
            src_resolved / "episodes" / entry["file"],
            dst_resolved / "episodes" / out_name,
            is_replay=is_replay,
            dim_thresh=dim_thresh,
            rate=spec_rate,
        )
        tot_in += orig_h
        if kept_h == 0:
            continue
        tot_out += kept_h
        if is_replay:
            replays += 1
        elif float(entry.get("human", 0.0)) >= 0.99:
            demos += 1
        else:
            interventions += 1
        new_ledger.append(
            {
                "file": out_name,
                "outcome": "success",
                "replay_of": int(entry.get("replay_of", -1)),
                "rows": kept_h,
                "human": 1.0,
            }
        )

    (dst_resolved / "episodes.jsonl").write_text(
        "".join(json.dumps(item) + "\n" for item in new_ledger), encoding="utf-8"
    )

    non_replays = [
        load_episode(dst_resolved / "episodes" / item["file"])
        for item in new_ledger
        if item["replay_of"] < 0
    ]
    norm_eps = (
        non_replays[:autonorm]
        if non_replays
        else [
            load_episode(dst_resolved / "episodes" / item["file"]) for item in new_ledger[:autonorm]
        ]
    )
    if norm_eps:
        norm = compute_normalization(norm_eps, bounds=spec.get("bounds"))
        (dst_resolved / "norm.json").write_text(json.dumps(norm, indent=1) + "\n", encoding="utf-8")

    return CleanSummary(
        episodes_in=len(ledger),
        episodes_out=len(new_ledger),
        demos=demos,
        replays=replays,
        interventions=interventions,
        rows_in=tot_in,
        rows_out=tot_out,
    )
