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

from pathlib import Path
import pickle
from typing import Any

import pytest

from dimos.types.timestamped import Timestamped
from dimos.utils import data
from dimos.utils.testing.legacy_pickle import LegacyPickleStore


def test_load_legacy_lcm_frame(tmp_path: Path) -> None:
    fixture = Path(__file__).parents[2] / "memory" / "codecs" / "fixtures" / "legacy_pose.pkl"
    (tmp_path / "000.pickle").write_bytes(fixture.read_bytes())
    store = LegacyPickleStore[Any](tmp_path)

    assert store.load_one(0)["pose"].header.stamp.sec == 42
    ((ts, frame),) = store.iterate_ts()
    assert ts == 0.0
    assert frame["pose"].header.stamp.sec == 42


def test_save_after_read_keeps_packaged_frames_intact(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    packaged = tmp_path / "data"
    recording = packaged / "trial"
    recording.mkdir(parents=True)
    frame = recording / "000.pickle"
    original = pickle.dumps((1.0, "packaged"))
    frame.write_bytes(original)
    monkeypatch.setenv("DIMOS_DATA_DIR", str(packaged))
    monkeypatch.setattr(data, "STATE_DIR", tmp_path / "state")
    store = LegacyPickleStore[Timestamped]("trial")
    assert store.load_one(0) == (1.0, "packaged")

    store.save(Timestamped(ts=2.0))
    ts, saved = LegacyPickleStore[Timestamped]("trial").load_one(0)
    assert ts == saved.ts == 2.0
    assert list(recording.iterdir()) == [frame]
    assert frame.read_bytes() == original

    with pytest.raises(PermissionError, match="DIMOS_DATA_DIR"):
        LegacyPickleStore[Timestamped](recording).save(Timestamped(ts=3.0))


def test_published_recording_is_read_without_the_repository(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def no_repository() -> Path:
        raise AssertionError("an installed package would clone the repository here")

    reference = "0" * 32 + "/walk"
    (tmp_path / reference).mkdir(parents=True)
    (tmp_path / reference / "000.pickle").write_bytes(pickle.dumps((1.0, "published")))
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    monkeypatch.setenv("DIMOS_DATA_CACHE", str(tmp_path))
    monkeypatch.setattr(data, "get_project_root", no_repository)

    assert LegacyPickleStore[Timestamped](reference).load_one(0) == (1.0, "published")


def test_save_to_reference_fails_before_creating_frames(tmp_path, monkeypatch):
    reference = "0" * 32 + "/walk"
    monkeypatch.setenv("DIMOS_DATA_DIR", str(tmp_path / "published"))
    monkeypatch.setattr(data, "STATE_DIR", tmp_path / "state")

    with pytest.raises(PermissionError, match="read-only"):
        LegacyPickleStore[Timestamped](reference).save(Timestamped(ts=1.0))
    assert list(tmp_path.iterdir()) == []
