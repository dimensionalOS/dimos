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

"""Roundtrip + browser-payload tests for VideoStats."""

import json
from pathlib import Path

import pytest

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.raw.sensor_msgs.Joy import Joy as LCMJoy
from dimos.teleop.utils.report import generate_report
from dimos.teleop.utils.video_stats import VideoStats
from dimos.utils import data


def _sample() -> VideoStats:
    return VideoStats(
        ts=1700_000_000.5,
        frame_id="video",
        fps=28.0,
        kbps=2100.5,
        width=1280,
        height=720,
        loss_pct=2.1,
        jitter_buffer_ms=28.0,
        decode_ms=6.0,
        frames_dropped=2,
        freezes=14,
        e2e_latency_ms=87.5,
    )


def test_lcm_roundtrip_preserves_all_fields() -> None:
    original = _sample()
    decoded = VideoStats.lcm_decode(original.lcm_encode())
    assert decoded == original
    # ts is float; round-trips through LCM int sec + int nsec, so allow small slack.
    assert abs(decoded.ts - original.ts) < 1e-6


def test_from_dict_matches_browser_payload_shape() -> None:
    """Browser ships exactly this JSON shape over state_reliable."""
    payload = {
        "type": "video_stats",  # extra key ignored
        "fps": 28.0,
        "kbps": 2100.5,
        "width": 1280,
        "height": 720,
        "loss_pct": 2.1,
        "jitter_ms": 5.5,  # extra unused key in current payload
        "frames_dropped": 2,
        "freezes": 14,
        "jitter_buffer_ms": 28.0,
        "decode_ms": 6.0,
        "e2e_latency_ms": 87.5,
    }
    stats = VideoStats.from_dict(payload)
    assert stats.fps == 28.0
    assert stats.kbps == 2100.5
    assert stats.width == 1280
    assert stats.height == 720
    assert stats.frames_dropped == 2
    assert stats.freezes == 14
    assert stats.e2e_latency_ms == 87.5


def test_decode_pads_short_axes_for_forward_compat() -> None:
    """An older recording with fewer metrics should still decode (zero-fill)."""
    short = LCMJoy()
    short.header.frame_id = "video"
    short.header.stamp.sec = 100
    short.header.stamp.nsec = 0
    short.axes_length = 3
    short.axes = [25.0, 1500.0, 640.0]  # only fps, kbps, width
    short.buttons_length = 0
    short.buttons = []

    decoded = VideoStats.lcm_decode(short.lcm_encode())
    assert decoded.fps == 25.0
    assert decoded.kbps == 1500.0
    assert decoded.width == 640
    # Missing fields zero-filled.
    assert decoded.height == 0
    assert decoded.freezes == 0


def test_carrier_is_lcm_joy() -> None:
    """Encoded bytes are a valid LCMJoy — proves we ride on the existing type."""
    blob = _sample().lcm_encode()
    j = LCMJoy.lcm_decode(blob)
    expected = [28.0, 2100.5, 1280.0, 720.0, 2.1, 28.0, 6.0, 2.0, 14.0, 87.5]
    # Joy.axes is float32[], so compare with tolerance.
    assert len(j.axes) == len(expected)
    for got, want in zip(j.axes, expected, strict=True):
        assert abs(got - want) < 1e-5, f"axis mismatch: {got} vs {want}"
    assert j.header.frame_id == "video"


def test_report_keeps_packaged_recordings_read_only(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    packaged = tmp_path / "packaged"
    db = packaged / "teleop" / "recording_teleop_123.db"
    sample = _sample()
    with SqliteStore(path=db) as store:
        store.stream("video_stats", VideoStats).append(sample, ts=sample.ts)
    monkeypatch.setenv("DIMOS_DATA_DIR", str(packaged))
    monkeypatch.setattr(data, "STATE_DIR", tmp_path / "state")

    report = generate_report(db)
    assert report == data.STATE_DIR / "teleop" / "report_123.json"
    assert json.loads(report.read_text())["video"]["resolution"] == "1280x720"
    with pytest.raises(PermissionError, match="DIMOS_DATA_DIR"):
        generate_report(db, out_dir=db.parent / "exports")
    assert list(db.parent.iterdir()) == [db]
