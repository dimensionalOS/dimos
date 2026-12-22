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

"""A small synthetic CTL1 fixture keeps the city reader tests independent of downloads."""

import json
import math
from pathlib import Path
import struct

import numpy as np
import pytest

from examples.valdrada.valdrada_tiles import City


def _write(root: Path, tx: int = 0, tz: int = 0, **sections: bytes) -> Path:
    metadata = []
    raw = bytearray()
    for name, payload in sections.items():
        binary = name in {"furn", "bldg"}
        metadata.append(
            dict(
                name=name,
                type="Uint8Array" if binary else "Float32Array",
                offset=len(raw),
                bytes=len(payload),
                length=len(payload) // (1 if binary else 4),
            )
        )
        raw.extend(payload)
    header = json.dumps({"origin": [512 * tx, 512 * tz], "sections": metadata}).encode()
    file = root / "tiles" / f"t_{tx}_{tz}.bin"
    file.parent.mkdir(exist_ok=True)
    file.write_bytes(
        struct.pack("<II", 0x43544C31, len(header)) + header + bytes(-len(header) % 4) + raw
    )
    return file


def test_grade_seam_and_cache_eviction(tmp_path: Path) -> None:
    # A sidewalk from the tile on the left supports a robot in the tile
    # to its right. Its final vertex crosses the seam by two metres.
    slope = struct.pack("<9f", 510, 5, 0, 514, 7, 0, 510, 5, 4)
    gutter = struct.pack("<9f", 0, 3, 0, 5, 3, 0, 0, 3, 5)
    _write(tmp_path, -1, -1, sidewalk=bytes(36) + slope)
    _write(tmp_path, 0, -1, gutter=gutter)
    city = City(tmp_path, capacity=1)
    expected = "-1_-1/sidewalk/1"
    before = dict(city.query(-3, 508, 2, 512))
    assert set(before) == {expected, "0_-1/gutter/0"}
    after = dict(city.query(0.4, 511, 0.6, 511.25))
    np.testing.assert_array_equal(before[expected], after[expected])
    assert not after[expected].flags.writeable
    assert city.height_at(0.5, 511) == pytest.approx(6.25)
    np.testing.assert_allclose(city.route((-0.5, 511), (0.5, 511), 2)[:, 2], [5.75, 6, 6.25])
    # Inside a triangle AABB but outside the triangle. No fill or zero-height guess.
    with pytest.raises(ValueError, match="No terrain"):
        city.height_at(1.9, 508.1)


def test_facade_does_not_close_a_recess(tmp_path: Path) -> None:
    ring = np.array([[0, 0], [4, 0], [4, 4], [3, 4], [3, 1], [1, 1], [1, 4], [0, 4]], dtype="<f4")
    _write(tmp_path, bldgXZ=ring.tobytes(), bldg=struct.pack("<IHhff28x", 0, len(ring), -1, 2, 10))
    city = City(tmp_path)
    assert not dict(city.query(1.5, -3, 2.5, -2))
    (wall,) = dict(city.query(0.95, -3, 1.05, -2)).values()
    assert wall.shape == (8, 3)
    assert wall[:, 0].max() == pytest.approx(1)
    assert wall[:, 2].max() == pytest.approx(12)


def test_rotated_furniture_market_and_vertical_curb(tmp_path: Path) -> None:
    _write(
        tmp_path,
        1,
        1,
        furn=struct.pack("<B3xffff", 17, 5, 7, 4, math.pi / 2),
        market=struct.pack("<10f", 520, 520, 522, 520, 522, 522, 520, 522, 7, 9),
        curb=struct.pack("<9f", 1, 2, 1, 2, 2, 1, 1, 2.1, 1),
    )
    city = City(tmp_path)
    r = dict(city.query(512, -523, 523, -512))
    assert set(r) == {"1_1/rack/0", "1_1/market/0", "1_1/curb/0"}
    np.testing.assert_allclose(np.ptp(r["1_1/rack/0"], axis=0), [0.1, 0.76, 0.95], atol=1e-6)
    np.testing.assert_array_equal(r["1_1/market/0"].min(axis=0), [520, -522, 7])
    with pytest.raises(ValueError):
        city.height_at(513.5, -513)


def test_reject_missing_and_corrupt_data(tmp_path: Path) -> None:
    file = _write(tmp_path, sidewalk=struct.pack("<9f", 0, 1, 0, 1, 1, 0, 1, 1, 1))
    with pytest.raises(FileNotFoundError, match="1_0"):
        list(City(tmp_path).query(511, -5, 513, -4))
    with pytest.raises(ValueError):
        list(City(tmp_path).query(0, 0, math.nan, 0))
    file.write_bytes(file.read_bytes()[:-1])
    with pytest.raises(ValueError, match="section"):
        list(City(tmp_path).query(1, -5, 13, -4))


def test_simmodule_crosses_tile_seam_and_records_active_surfaces(tmp_path: Path) -> None:
    pytest.importorskip("mujoco")
    pytest.importorskip("pxr")
    from examples.valdrada.demo_manhattan import run

    # Two independent sidewalk quads meet at ENU (512, -100).
    for tile, x in [(0, 480), (1, 0)]:
        vertices = np.array(
            [
                [x, 6, 90],
                [x, 6, 110],
                [x + 32, 6, 90],
                [x + 32, 6, 90],
                [x, 6, 110],
                [x + 32, 6, 110],
            ],
            dtype="<f4",
        )
        _write(tmp_path, tile, sidewalk=vertices.tobytes())
    points = City(tmp_path).route((501.0, -100.0), (523.0, -100.0))
    out = tmp_path / "run"
    run(tmp_path, points, out, speed=1.5, realtime=False, live=True)
    report = json.loads((out / "report.json").read_text())
    windows = json.loads((out / "windows.json").read_text())
    recording = json.loads((out / "travel.json").read_text())
    latest = json.loads((out / "latest.json").read_text())
    support = json.loads((out / "support.json").read_text())
    assert latest["frames"] == recording["frames"][-1:]
    assert support["swap"] == len(windows) - 1
    assert support["colliders"] == windows[-1]["colliders"]
    assert len(windows) == report["swaps"] + 1 > 2
    assert report["rejected"] == 0
    assert report["status"]["accepted_commands"] > 0
    assert {key.split("/")[1] for key in report["touched"]} == {"0_0", "1_0"}
    for sample in recording["frames"]:
        active = windows[sample["swaps"]]
        assert sample["center"] == active["center"]
        assert sample["colliders"] == len(active["colliders"])
