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

import numpy as np
import pytest

pytest.importorskip("dimos.registry.perception", reason="dimos-perception is not installed")

pytest.importorskip("av")
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.video import sha256
from dimos.simulation.scenes.inspection import DepthSet, inspect_view


def test_overlay_preserves_unknowns_and_distinguishes_signed_error_from_no_hit():
    depth = np.ones((40, 60), np.float32)
    reference = depth.copy()
    reference[:, 0:10] = 0
    reference[:, 10:20] = 2
    reference[:, 20:30] = 0.5
    depth[:, 30:40] = 0
    photo = np.zeros((40, 60, 3), np.uint8)
    rgb = photo.copy()
    rgb[12:18, 12:18] = 255
    valid = np.ones_like(depth, bool)
    overlay, result = inspect_view(photo, rgb, depth, valid, reference, 0.1)
    assert result["depth"]["only_observed"] == 400
    assert result["depth"]["only_rendered"] == 400
    assert result["depth"]["too_near"] == 400
    assert result["depth"]["too_far"] == 400
    assert result["paired_fraction"] == pytest.approx(2 / 3)
    assert result["region"] == {"rgb_mae": 255, "xywh": [12, 12, 6, 6]}
    assert overlay[20, 5].tolist() == [0, 0, 0]
    assert overlay[20, 15, 0] > overlay[20, 15, 2]
    assert overlay[20, 25, 2] > overlay[20, 25, 0]
    assert overlay[20, 30].tolist() == [0, 245, 242]
    _, missing = inspect_view(photo, rgb, depth, valid, np.zeros_like(depth), 0.1)
    assert missing["depth_status"] == "no jointly valid rays"
    assert "depth" not in missing


def test_reference_must_match_hash_raster_and_axial_units(tmp_path):
    path = tmp_path / "a.reference.npy"
    camera = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        width=8,
        height=8,
        intrinsics=(8, 4, 4, 0),
    )

    def manifest():
        return DepthSet(
            calibration_sha256="a" * 64,
            split="fit",
            kind="prediction",
            source="fixture",
            axial_metres={"a": sha256(path)},
        )

    np.save(path, np.ones((8, 8), np.float32))
    data = manifest()
    assert data.read(tmp_path, "a", camera).sum() == 64
    np.save(path, np.ones((8, 8), np.uint16))
    with pytest.raises(ValueError, match="changed"):
        data.read(tmp_path, "a", camera)
    with pytest.raises(ValueError, match="axial"):
        manifest().read(tmp_path, "a", camera)
    np.save(path, np.ones((9, 8), np.float32))
    with pytest.raises(ValueError, match="axial"):
        manifest().read(tmp_path, "a", camera)
