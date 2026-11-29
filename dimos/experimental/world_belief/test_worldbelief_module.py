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

from collections.abc import Iterator
from contextlib import closing, contextmanager
from pathlib import Path
import sqlite3
import threading
from typing import Any

import numpy as np
import pytest

from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.experimental.world_belief.recall import index_stream_name
from dimos.experimental.world_belief.scene_scan import ScanIncompleteError, SceneScanner
from dimos.experimental.world_belief.world_belief import WorldBelief
from dimos.experimental.world_belief.worldbelief_module import WorldBeliefModule
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.test_embedding import _MockEmbeddingModel
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.detection.detectors.base import Detector
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D


class _EmptyDetector(Detector):
    def process_image(self, image: Image) -> ImageDetections2D[Any]:
        return ImageDetections2D(image)


class _FixedRecorder:
    def __init__(self, path: Path) -> None:
        self._path = str(path)

    @rpc
    def recording_path(self) -> str:
        return self._path


def _delete_mode_bytes(path: Path) -> bytes:
    with closing(sqlite3.connect(path)) as conn:
        assert conn.execute("PRAGMA journal_mode=DELETE").fetchone() == ("delete",)
    return path.read_bytes()


@contextmanager
def _world_belief_module(**kwargs: Any) -> Iterator[WorldBeliefModule]:
    module = WorldBeliefModule(scan_prompts=["chair"], **kwargs)
    try:
        module._engine_lock = threading.Lock()
        module._belief = WorldBelief()
        module._live_scanner = SceneScanner(detector=_EmptyDetector(), embed=False)
        yield module
    finally:
        module.stop()


def test_scan_preserves_incomplete_recording(tmp_path: Path) -> None:
    path = tmp_path / "recording.db"
    with SqliteStore(path=path) as store:
        store.stream("sample", int).append(17, ts=1.0)
    original = _delete_mode_bytes(path)

    with (
        _world_belief_module(db_path=path, g=GlobalConfig(replay=True)) as module,
        pytest.raises(ScanIncompleteError, match="no color frames"),
    ):
        module.scan()

    assert list(tmp_path.iterdir()) == [path]
    assert path.read_bytes() == original


def test_recall_skips_invalid_session_and_preserves_inputs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    current = pkg / "memory_20261124_120000_000001.db"
    invalid = pkg / "memory_20261125_120000_000001.db"
    uncheckpointed = pkg / "memory_20261126_120000_000001.db"
    later = pkg / "memory_20261127_120000_000001.db"
    history = tmp_path / "history.db"

    with SqliteStore(path=current) as store:
        rgb = Image(data=np.full((12, 16, 3), 140, dtype=np.uint8), format=ImageFormat.RGB, ts=1.0)
        info = CameraInfo(
            width=16, height=12, K=[10.0, 0.0, 8.0, 0.0, 10.0, 6.0, 0.0, 0.0, 1.0], ts=1.0
        )
        store.stream("color_image", Image).append(rgb, ts=1.0)
        store.stream("camera_info", CameraInfo).append(info, ts=1.0)
    invalid.touch()
    for idx, session in enumerate((uncheckpointed, later), start=2):
        with SqliteStore(path=session) as store:
            frame = Image(
                data=np.full((12, 16, 3), 140 + idx * 5, dtype=np.uint8),
                format=ImageFormat.RGB,
                ts=float(idx),
            )
            store.stream("color_image", Image).append(frame, ts=float(idx))

    before = {path: _delete_mode_bytes(path) for path in (current, later)}
    before[invalid] = invalid.read_bytes()

    with _world_belief_module(
        db_path=pkg / "memory.db",
        history_path=history,
        clip_model_name="local-fixture",
    ) as module:
        module.recorder = _FixedRecorder(current)
        module._recall_clip = _MockEmbeddingModel()
        stream_name = index_stream_name(module.config.clip_model_name)

        with closing(sqlite3.connect(uncheckpointed)) as wal_conn:
            assert wal_conn.execute("PRAGMA journal_mode=WAL").fetchone() == ("wal",)
            wal_conn.execute("CREATE TABLE pending (n INTEGER)")
            wal_conn.commit()
            wal_sidecar = Path(f"{uncheckpointed}-wal")
            monkeypatch.setenv("DIMOS_DATA_DIR", str(pkg))
            wal_snapshot = {
                **before,
                uncheckpointed: uncheckpointed.read_bytes(),
                wal_sidecar: wal_sidecar.read_bytes(),
            }

            hit = module.recall("chair")
            assert hit is not None
            with SqliteStore(path=history, read_only=True) as hist_store:
                indexed = {
                    Path(obs.tags["rec"]).name for obs in hist_store.stream(stream_name, Image)
                }
            assert indexed == {current.name, later.name}
            assert {path: path.read_bytes() for path in wal_snapshot} == wal_snapshot

            module.recorder = _FixedRecorder(uncheckpointed)
            with pytest.raises(sqlite3.OperationalError, match="Checkpoint"):
                module.recall("chair")
            module.recorder = _FixedRecorder(current)

        recovered_hit = module.recall("chair")
        assert recovered_hit is not None
        with SqliteStore(path=history, read_only=True) as hist_store:
            indexed_after = {
                Path(obs.tags["rec"]).name for obs in hist_store.stream(stream_name, Image)
            }
        assert indexed_after == {current.name, uncheckpointed.name, later.name}

        monkeypatch.delenv("DIMOS_DATA_DIR")
        with closing(sqlite3.connect(later)) as conn:
            conn.execute("DROP TABLE _streams")
        before[later] = _delete_mode_bytes(later)
        before[uncheckpointed] = _delete_mode_bytes(uncheckpointed)
        monkeypatch.setenv("DIMOS_DATA_DIR", str(pkg))
        second_hit = module.recall("chair")

    assert second_hit is not None
    assert {path: path.read_bytes() for path in (current, invalid, uncheckpointed, later)} == before
