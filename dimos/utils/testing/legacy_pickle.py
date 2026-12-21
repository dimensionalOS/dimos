# Copyright 2025-2026 Dimensional Inc.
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
"""Legacy pickle directory backend for TimeSeriesStore.

Compatible with TimedSensorReplay/TimedSensorStorage file format.
"""

from collections.abc import Callable, Iterator
from functools import partial
import glob
import io
import os
from pathlib import Path
import pickle
import re
from typing import Any, cast

import reactivex as rx
from reactivex.observable import Observable

from dimos.utils.data import (
    get_data,
    get_generated_data_dir,
    is_reference,
    writable_data_path,
)
from dimos.utils.timeseries.base import T, TimeSeriesStore


class _LegacyUnpickler(pickle.Unpickler):
    """Loads old recordings that name classes by the deleted dimos.robot.unitree_webrtc path."""

    def find_class(self, module: str, name: str) -> Any:
        if module.startswith("dimos.robot.unitree_webrtc."):
            module = "dimos.robot.unitree." + module.removeprefix("dimos.robot.unitree_webrtc.")
        return super().find_class(module, name)


class LegacyPickleStore(TimeSeriesStore[T]):
    """Legacy pickle backend compatible with TimedSensorReplay/TimedSensorStorage.

    File format:
        {name}/
            000.pickle  # contains (timestamp, data) tuple
            001.pickle
            ...

    Files are assumed to be in chronological order (timestamps increase with file number).
    No index is built - iteration is lazy and memory-efficient for large datasets.

    Usage:
        # Load a published recording (downloaded on first use)
        store = LegacyPickleStore("3a009674153f7ee1f98219af69dc7a92/unitree_go2_bigoffice/lidar")
        data = store.find_closest_seek(10.0)

        # Create new recording (directory created on first save)
        store = LegacyPickleStore("my_recording/images")
        store.save_ts(image)  # uses image.ts for timestamp

    Backward compatibility:
        This class also supports the old TimedSensorReplay/SensorReplay API:
        - iterate_ts() - iterate returning (timestamp, data) tuples
        - files - property returning list of file paths
        - load_one() - load a single pickle file
    """

    def __init__(self, name: str | Path, autocast: Callable[[Any], T] | None = None) -> None:
        """
        Args:
            name: A reference with the stream folder, a name below the data directory, or an absolute path.
            autocast: Optional function to transform data after loading (for replay).
                      E.g., `Odometry.from_msg`. Saving stores frames unchanged.
        """
        self._name = str(name)
        self._counter: int = 0
        self._autocast = autocast

    def _get_root_dir(self, for_write: bool = False) -> Path:
        """Get root directory, creating on first write if needed."""
        path = Path(self._name)
        if not path.is_absolute():
            # A published dataset is not generated here, and reading it needs no checkout.
            if is_reference(path):
                if for_write:
                    raise PermissionError(f"Published recording {self._name} is read-only")
                return get_data(self._name)
            path = get_generated_data_dir(self._name)
            if not for_write and not path.is_dir():
                return get_data(self._name)
        if for_write:
            writable_data_path(path).mkdir(parents=True, exist_ok=True)
        return path

    def _iter_files(self) -> Iterator[Path]:
        """Iterate pickle files in sorted order (by number in filename)."""

        def extract_number(filepath: str) -> int:
            basename = os.path.basename(filepath)
            match = re.search(r"(\d+)\.pickle$", basename)
            return int(match.group(1)) if match else 0

        root_dir = self._get_root_dir()
        files = sorted(
            glob.glob(os.path.join(root_dir, "*.pickle")),
            key=extract_number,
        )
        for f in files:
            yield Path(f)

    def _save(self, timestamp: float, data: T) -> None:
        root_dir = self._get_root_dir(for_write=True)

        # Initialize counter from existing files if needed
        if self._counter == 0:
            existing = list(root_dir.glob("*.pickle"))
            if existing:
                # Find highest existing counter
                max_num = 0
                for filepath in existing:
                    match = re.search(r"(\d+)\.pickle$", filepath.name)
                    if match:
                        max_num = max(max_num, int(match.group(1)))
                self._counter = max_num + 1

        full_path = root_dir / f"{self._counter:03d}.pickle"

        if full_path.exists():
            raise RuntimeError(f"File {full_path} already exists")

        # Save as (timestamp, data) tuple for legacy compatibility
        with writable_data_path(full_path).open("xb") as f:
            pickle.dump((timestamp, data), f)

        self._counter += 1

    def _load(self, timestamp: float) -> T | None:
        """Load data at exact timestamp (linear scan)."""
        for ts, data in self._iter_items():
            if ts == timestamp:
                return data
        return None

    def _delete(self, timestamp: float) -> T | None:
        """Delete not supported for legacy pickle format."""
        raise NotImplementedError("LegacyPickleStore does not support deletion")

    def _decode_pickle_bytes(self, blob: bytes) -> T:
        raw = _LegacyUnpickler(io.BytesIO(blob)).load()
        data = raw[1] if isinstance(raw, tuple) and len(raw) == 2 else raw
        if self._autocast is not None:
            data = self._autocast(data)
        return cast("T", data)

    def _iter_entries(
        self, start: float | None = None, end: float | None = None
    ) -> Iterator[tuple[float, T, Callable[[], T] | None]]:
        for idx, filepath in enumerate(self._iter_files()):
            try:
                with open(filepath, "rb") as f:
                    blob = f.read()
                raw = _LegacyUnpickler(io.BytesIO(blob)).load()

                # Handle both timed (timestamp, data) and non-timed (just data) formats
                if isinstance(raw, tuple) and len(raw) == 2:
                    ts, data = raw
                    ts = float(ts)
                else:
                    # Non-timed format: use index as synthetic timestamp
                    ts = float(idx)
                    data = raw
            except Exception:
                continue

            if start is not None and ts < start:
                continue
            if end is not None and ts >= end:
                break

            if self._autocast is not None:
                data = self._autocast(data)
            yield (ts, cast("T", data), partial(self._decode_pickle_bytes, blob))

    def _iter_items(
        self, start: float | None = None, end: float | None = None
    ) -> Iterator[tuple[float, T]]:
        """Lazy iteration - loads one file at a time.

        Handles both timed format (timestamp, data) and non-timed format (just data).
        For non-timed data, uses file index as synthetic timestamp.
        """
        for ts, data, _ in self._iter_entries(start=start, end=end):
            yield ts, data

    def _closest_item(
        self, timestamp: float, tolerance: float | None = None
    ) -> tuple[float, T] | None:
        """Numbered files preserve arrival order, which can differ from timestamp order."""
        best: tuple[float, T] | None = None
        best_key: tuple[float, float] | None = None
        for ts, data in self._iter_items():
            diff = abs(ts - timestamp)
            # A NaN distance or tolerance cannot satisfy an inclusive window.
            if not (diff < float("inf") and (tolerance is None or diff <= tolerance)):
                continue
            if ts == timestamp:
                return (ts, data)
            key = (diff, ts)
            if best_key is None or key < best_key:
                best_key = key
                best = (ts, data)
        return best

    def _find_closest_timestamp(
        self, timestamp: float, tolerance: float | None = None
    ) -> float | None:
        found = self._closest_item(timestamp, tolerance)
        return found[0] if found is not None else None

    def find_closest(self, timestamp: float, tolerance: float | None = None) -> T | None:
        found = self._closest_item(timestamp, tolerance)
        return found[1] if found is not None else None

    def _count(self) -> int:
        return sum(1 for _ in self._iter_files())

    def _last_timestamp(self) -> float | None:
        last_ts: float | None = None
        for ts, _ in self._iter_items():
            last_ts = ts
        return last_ts

    def _find_before(self, timestamp: float) -> tuple[float, T] | None:
        result: tuple[float, T] | None = None
        for ts, data in self._iter_items():
            if ts < timestamp:
                result = (ts, data)
            else:
                break
        return result

    def _find_after(self, timestamp: float) -> tuple[float, T] | None:
        for ts, data in self._iter_items():
            if ts > timestamp:
                return (ts, data)
        return None

    @property
    def files(self) -> list[Path]:
        """Return list of pickle files (backward compatibility with SensorReplay)."""
        return list(self._iter_files())

    def load_one(self, name: int | str | Path) -> T | Any:
        """Load a single pickle file (backward compatibility with SensorReplay).

        Args:
            name: File index (int), filename without extension (str), or full path (Path)

        Returns:
            For TimedSensorReplay: (timestamp, data) tuple
            For SensorReplay: just the data
        """
        root_dir = self._get_root_dir()

        if isinstance(name, int):
            full_path = root_dir / f"{name:03d}.pickle"
        elif isinstance(name, Path):
            full_path = name
        else:
            full_path = root_dir / Path(f"{name}.pickle")

        with open(full_path, "rb") as f:
            data = _LegacyUnpickler(f).load()

        # Legacy format: (timestamp, data) tuple
        if isinstance(data, tuple) and len(data) == 2:
            ts, payload = data
            if self._autocast is not None:
                payload = self._autocast(payload)
            return (ts, payload)

        # Non-timed format: just data
        if self._autocast is not None:
            data = self._autocast(data)
        return data

    def iterate_ts(
        self,
        seek: float | None = None,
        duration: float | None = None,
        from_timestamp: float | None = None,
        loop: bool = False,
    ) -> Iterator[tuple[float, T]]:
        """Iterate with timestamps (backward compatibility with TimedSensorReplay).

        Args:
            seek: Relative seconds from start
            duration: Duration window in seconds
            from_timestamp: Absolute timestamp to start from
            loop: Whether to loop the data

        Yields:
            (timestamp, data) tuples
        """
        yield from self.iterate_items(
            seek=seek, duration=duration, from_timestamp=from_timestamp, loop=loop
        )

    def stream(
        self,
        speed: float = 1.0,
        seek: float | None = None,
        duration: float | None = None,
        from_timestamp: float | None = None,
        loop: bool = False,
    ) -> Observable[T]:
        """Stream data as Observable with timing control.

        Uses stored timestamps from pickle files for timing (not data.ts).
        """
        from dimos.utils.testing.replay import _timed_playback_entries

        return rx.defer(
            lambda _: _timed_playback_entries(
                self._clip_entries(seek, duration, from_timestamp), speed=speed, loop=loop
            )
        )
