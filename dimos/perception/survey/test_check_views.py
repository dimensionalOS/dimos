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

"""Run the installed optional feature extractor, PnP and metric transformation."""

import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("av")
pytest.importorskip("pycolmap")

from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.survey.alignment import Alignment
from dimos.perception.survey.calibration import Anchors, PhotoSet, measure_markers
from dimos.perception.survey.check_views import check_views
from dimos.perception.survey.demo_tagged import fixture
from dimos.perception.survey.prepare import Calibration, prepare
from dimos.perception.survey.video import sha256


@pytest.mark.self_hosted
def test_exclude_and_localize_without_updating_the_fit(tmp_path: Path) -> None:
    folder = tmp_path / "inputs"
    fixture(folder, tmp_path / "truth.json", seed=62015)
    movie = folder / "walk.mp4"
    fit = tmp_path / "fit"
    # Known rigid tag registration. Use no range information to locate held-out views.
    scan = folder / "points.npy"
    np.save(scan, np.array([[0, 0, 0], [1, 0, 0]], dtype=np.float32))
    lens = CameraIntrinsics(width=1152, height=768, fx=1010, fy=1010, cx=575.5, cy=383.5)
    plan = Calibration(
        intrinsics=lens,
        anchors=Anchors.model_validate_json((folder / "anchors.json").read_bytes()),
        lidar_from_tag=Alignment(rotation_xyzw=(0, 0, 0, 1), translation_m=(0, 0, 0)),
    )
    photos = prepare(movie, scan, fit, hz=4, calibration=plan, exclude=((9, 10),))
    assert {v.intrinsics for v in photos.views.values()} == {(1010.0, 576.0, 384.0, 0.0)}
    assert plan.anchors is not None
    square = measure_markers(fit / "capture", photos, plan.anchors.family, (plan.anchors.verify,))
    assert np.mean(square[plan.anchors.verify].sides_m) == pytest.approx(0.14, abs=0.003)
    other = plan.model_copy(update={"intrinsics": lens.model_copy(update={"cx": 600.0})})
    with pytest.raises(ValueError, match="Different intrinsics"):
        prepare(fit / "capture", scan, tmp_path / "repeat", calibration=other)
    query = tmp_path / "review"
    frozen = {p: sha256(p) for p in fit.rglob("*") if p.is_file()}
    result = check_views(movie, fit, query)
    assert result["registered"] == result["requested"] == 2
    assert all(sha256(path) == digest for path, digest in frozen.items())
    name = query / "photos.json"
    reviewed = PhotoSet.load(query / "capture", name)
    reviewed.frames(query / "capture")
    assert {v.intrinsics for v in reviewed.views.values()} == {(1010.0, 576.0, 384.0, 0.0)}
    assert reviewed.check == ("frame_00000009.jpg", "frame_00000010.jpg")
    assert set(reviewed.check).isdisjoint(photos.views)
    assert {k: reviewed.views[k] for k in photos.fit} == photos.views
    for index, key in enumerate(reviewed.check, 9):
        t = np.linspace(-1, 1, 20)[index]
        expected = [0.5 + 1.12 * t, -0.9 + 0.38 * t * t, 1.85 + 0.22 * np.cos(5 * t)]
        np.testing.assert_allclose(reviewed.views[key].center, expected, atol=0.03)
    assert json.loads((query / "registration.json").read_bytes())["photos_sha256"] == sha256(name)
    with (fit / "capture" / "features.db").open("ab") as output:
        output.write(b"change")
    with pytest.raises(ValueError, match="triangulation changed"):
        check_views(movie, fit, tmp_path / "stale")
