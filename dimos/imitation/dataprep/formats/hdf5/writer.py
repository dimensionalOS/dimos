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

"""HDF5 dataset writer.

Single ``.hdf5`` file with one group per episode plus a stats group.
Layout::

    <output.path>.hdf5            (or output.path.<format> if a dir was given)
        /                         attrs: codebase_version, robot, fps,
                                         num_episodes, num_frames, num_tasks
        /tasks                    attrs: task_<i> = "<description>"
        /stats/<feature>          attrs: count + datasets mean/std/min/max[/q01/q99]
        /episodes/episode_NNNNNN
            timestamp             (T,)            float32
            <obs_key>             (T, ...)        as recorded
            <action_key>          (T, ...)        as recorded
            complementary_info/<key> (T, ...)    conversion metadata
                                  attrs: length, start_ts, task_index

This is the ACT-original style adapted to one file with multiple episodes.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
import os
from pathlib import Path
import stat
from tempfile import TemporaryDirectory
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

from dimos.imitation.dataprep.formats._stats import stats_from_metadata
from dimos.imitation.dataprep.schema import (
    DEFAULT_FPS,
    OutputConfig,
    Sample,
)

if TYPE_CHECKING:
    import h5py

if os.name == "posix":
    import fcntl


class _Hdf5Writer:
    """Streaming writer for the single-file multi-episode HDF5 layout.

    Append each sample, flush at episode boundaries and at the end, then
    finalize the metadata before the caller closes the file.
    """

    def __init__(self, output: OutputConfig, h5: h5py.File) -> None:
        self.output = output
        self.stats = stats_from_metadata(output.metadata)
        self.fps = float(output.metadata.get("fps", DEFAULT_FPS))

        self.tasks_index: dict[str, int] = {}
        self.total_frames = 0

        # Per-episode buffers — flushed at episode boundary.
        self.cur_id: str | None = None
        self.cur_idx = 0
        self.cur_task: str | None = None
        self.cur_start_ts: float | None = None
        self.buf_ts: list[float] = []
        self.buf_obs: dict[str, list[NDArray[Any]]] = {}
        self.buf_act: dict[str, list[NDArray[Any]]] = {}
        self.buf_info: dict[str, list[NDArray[Any]]] = {}

        self._h5 = h5
        self._episodes_g = self._h5.create_group("episodes")

    def append(self, sample: Sample) -> None:
        """Ingest one sample: roll over the episode if needed, then buffer the
        timestamp + obs/action frames and update stats."""
        if sample.episode_id != self.cur_id:
            if self.flush_episode():
                self.cur_idx += 1
            self.cur_id = sample.episode_id
            self.cur_start_ts = float(sample.ts)
            task_label = sample.task_label or self.output.metadata.get("default_task_label", "task")
            if not isinstance(task_label, str) or not task_label.strip():
                raise ValueError("every HDF5 frame requires an episode task label")
            self.cur_task = task_label
            if self.cur_task not in self.tasks_index:
                self.tasks_index[self.cur_task] = len(self.tasks_index)

        self.buf_ts.append(float(sample.ts) - (self.cur_start_ts or 0.0))
        for k, v in sample.observation.items():
            a = np.asarray(v)
            self.buf_obs.setdefault(k, []).append(a)
            self.stats.update(f"observation.{k}", a)
        for k, v in sample.action.items():
            a = np.asarray(v)
            self.buf_act.setdefault(k, []).append(a)
            self.stats.update(f"action.{k}", a)
        for k, v in sample.complementary_info.items():
            self.buf_info.setdefault(k, []).append(np.asarray(v))
        self.total_frames += 1

    def flush_episode(self) -> bool:
        """Write the buffered episode as an ``episodes/episode_NNNNNN`` group.
        Returns False (and does nothing) when the buffer is empty."""
        if not self.buf_ts:
            return False
        ep = self._episodes_g.create_group(f"episode_{self.cur_idx:06d}")
        ep.attrs["length"] = len(self.buf_ts)
        ep.attrs["start_ts"] = float(self.cur_start_ts or 0.0)
        if self.cur_task is None:
            raise RuntimeError("buffered episode has no task")
        ep.attrs["task_index"] = self.tasks_index[self.cur_task]
        ep.create_dataset("timestamp", data=np.asarray(self.buf_ts, dtype=np.float32))
        for k, frames in self.buf_obs.items():
            arr = np.stack(frames, axis=0)
            # arr is time-stacked (T, …); an image is therefore ndim >= 3
            # here (2D grayscale → (T, H, W)), low-dim → (T, D).
            is_image = arr.ndim >= 3
            ep.create_dataset(
                f"observation/{k}",
                data=arr,
                compression="gzip" if is_image else None,
                compression_opts=4 if is_image else None,
            )
        for k, frames in self.buf_act.items():
            ep.create_dataset(f"action/{k}", data=np.stack(frames, axis=0))
        for k, frames in self.buf_info.items():
            ep.create_dataset(f"complementary_info/{k}", data=np.stack(frames, axis=0))
        self.buf_ts.clear()
        self.buf_obs.clear()
        self.buf_act.clear()
        self.buf_info.clear()
        return True

    def finalize(self) -> None:
        """Write the root attrs and tasks/stats groups."""
        h5 = self._h5
        h5.attrs["codebase_version"] = "dimos-v1"
        h5.attrs["robot"] = self.output.metadata.get("robot", "unknown")
        h5.attrs["fps"] = self.fps
        h5.attrs["num_episodes"] = len(self._episodes_g)
        h5.attrs["num_frames"] = self.total_frames
        h5.attrs["num_tasks"] = len(self.tasks_index)

        tasks_g = h5.create_group("tasks")
        for task, idx in self.tasks_index.items():
            tasks_g.attrs[f"task_{idx}"] = task

        stats_g = h5.create_group("stats")
        for name, entry in self.stats.finalize().items():
            g = stats_g.create_group(name)
            g.attrs["count"] = entry["count"]
            for k in ("mean", "std", "min", "max", "q01", "q99"):
                if k in entry and entry[k] is not None:
                    g.create_dataset(k, data=np.asarray(entry[k], dtype=np.float64))


def _is_open_in_hdf5(fd: int) -> bool:
    """Check live handles even when HDF5 file locking is disabled."""
    # Keep h5py optional for other formats.
    from h5py import h5f, h5fd, h5i, h5t

    # A dataset can outlive its File. Transient datatypes have no owning file.
    for obj in h5f.get_obj_ids():
        if isinstance(obj, h5t.TypeID) and not obj.committed():
            continue
        file_id = h5i.get_file_id(obj)
        # SEC2 returns a POSIX descriptor. Other drivers may return pointers.
        if file_id.get_access_plist().get_driver() != h5fd.SEC2:
            continue
        if os.path.sameopenfile(fd, file_id.get_vfd_handle()):
            return True
    return False


def _check_destination(destination: Path) -> int | None:
    """Return the mode of a writable regular file, or None for a new output."""
    try:
        mode = destination.lstat().st_mode
    except FileNotFoundError:
        return None
    if not stat.S_ISREG(mode):
        raise FileExistsError(f"Refusing to replace {destination}: expected a regular file")
    if not mode & 0o222:
        raise PermissionError(f"Refusing to replace read-only file {destination}")
    # Check access and locks without parsing a potentially damaged export.
    with destination.open("r+b") as existing:
        if _is_open_in_hdf5(existing.fileno()):
            raise OSError(f"Refusing to replace {destination}: file is already open")
        if os.name == "posix":
            fcntl.flock(existing, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return stat.S_IMODE(mode)


def prepare_replacement(staged: Path, destination: Path) -> None:
    """Recheck after streaming and preserve the destination's current permissions."""
    mode = _check_destination(destination)
    if mode is not None:
        staged.chmod(mode)


@contextmanager
def staged_write(
    samples: Iterator[Sample], output: OutputConfig, *, sidecar_suffix: str | None = None
) -> Iterator[tuple[Path, Path, Path]]:
    """Yield the closed file, its fixed destination and the caller's logical path."""
    # h5py is optional for recording inspection and other formats.
    try:
        import h5py
    except ImportError as e:
        raise RuntimeError("HDF5 writer requires h5py. Install with `pip install h5py`") from e

    requested = Path(output.path)
    if requested.suffix not in (".h5", ".hdf5"):
        requested = requested.with_suffix(".hdf5")
    # Iteration can change cwd. Resolve the parent once but never follow a final symlink.
    destination = requested.parent.resolve() / requested.name
    # The stream may close its input on exhaustion. Check before consuming it.
    _check_destination(destination)
    if sidecar_suffix is not None:
        _check_destination(destination.with_suffix(sidecar_suffix))

    requested.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".hdf5-", dir=destination.parent) as temporary:
        staged = Path(temporary) / destination.name
        with h5py.File(staged, "w") as h5:
            writer = _Hdf5Writer(output, h5)
            for sample in samples:
                writer.append(sample)
            writer.flush_episode()
            writer.finalize()
        prepare_replacement(staged, destination)
        yield staged, destination, requested


def write(samples: Iterator[Sample], output: OutputConfig) -> Path:
    """Drain `samples` into a single .hdf5 file. Returns the file path."""
    with staged_write(samples, output) as (staged, destination, requested):
        staged.replace(destination)
        return requested
