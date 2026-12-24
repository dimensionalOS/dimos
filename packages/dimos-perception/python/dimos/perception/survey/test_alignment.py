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
from scipy.spatial.transform import Rotation

from dimos.perception.survey.alignment import (
    Alignment,
    fit_alignment,
    fit_on_support,
    propose_alignment,
)
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.prepare import CameraArc, Tie, align_arc, arc_camera


def test_similarity_changes_units_and_coordinates_but_keeps_identical_pixels() -> None:
    world = np.array([[0, 0, 0], [2, 0, 0], [2, 1, 0], [1, 1, 0.1]], dtype=float)
    transform = Alignment(rotation_xyzw=(1, 2, 3, 4), translation_m=(3, 4, 7), scale=2.1)
    fitted = fit_alignment(world, transform.apply(world))
    assert fitted.scale == pytest.approx(2.1)
    np.testing.assert_allclose(fitted.apply(world), transform.apply(world))
    view = CameraView(
        center=(0, 0, -3),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(200, 128, 96, 0.09),
        width=256,
        height=192,
    )
    for point in world:
        np.testing.assert_allclose(
            fitted.camera(view).project(fitted.apply(point)), view.project(point)
        )
    assert fit_alignment(world, transform.apply(world), scale=1.0).scale == 1.0
    with pytest.raises(ValueError, match="non-collinear"):
        fit_alignment(world[:2], world[:2])


def test_recover_separate_upright_visits_from_shared_levels() -> None:
    rng = np.random.default_rng(52)

    def capture() -> np.ndarray:
        planes = []
        for x, y, z, w, h in [
            (0, 0, 0, 5, 3),
            (-0.4, -0.7, 0.76, 1.8, 0.45),
            (1.1, 0.25, 1.2, 0.45, 0.6),
        ]:
            plane = rng.uniform(-0.5, 0.5, (1800, 3)) * [w, h, 0.002] + (x, y, z)
            planes.append(plane)
        return np.vstack(planes)

    scan = capture()
    expected = capture()
    rot = Rotation.from_euler("xyz", [0.43, -0.14, 2.3])
    tracks = rot.inv().apply(expected - np.array([2, 1, 3])) / 0.43
    fitted, ranks = propose_alignment(tracks, scan, rot.inv().apply([0, 0, 1]))
    assert fitted.scale == pytest.approx(0.43, abs=0.002)
    assert np.percentile(np.linalg.norm(fitted.apply(tracks) - expected, axis=1), 95) < 0.02
    assert ranks[0]["bidirectional_m"] <= ranks[-1]["bidirectional_m"]


def test_one_level_with_no_scale_asks_for_pairs() -> None:
    points = np.random.default_rng(39).normal(size=(500, 3)) * (1, 1, 0)
    with pytest.raises(ValueError, match="static fit pairs"):
        propose_alignment(points, points, np.array([0.0, 0.0, 1.0]))


def test_supported_fit_cannot_lift_or_tilt_towards_noisy_surface() -> None:
    points = np.array([[0, 0, 0.5], [1, 0, 0.5], [1, 0.5, 0.5], [0, 0.5, 0.5]], float)
    rotation = Rotation.from_euler("z", 0.13)
    shifted = rotation.apply(points) + np.array([0.02, 0.01, 0.03])
    result = fit_on_support(points, shifted, noise_m=0.04)
    np.testing.assert_allclose(result.apply(points)[:, :2], shifted[:, :2], atol=1e-5)
    np.testing.assert_allclose(
        result.apply(points)[:, 2], points[:, 2], rtol=0, atol=np.finfo(float).eps
    )
    assert result.scale == 1


def test_wall_disambiguates_half_turn_of_symmetric_levels() -> None:
    rng = np.random.default_rng(51)

    def capture() -> np.ndarray:
        return np.vstack(
            [
                rng.uniform(-0.5, 0.5, (2200, 3)) * [3.8, 2.6, 0.001],
                rng.uniform(-0.5, 0.5, (2200, 3)) * [1.2, 0.65, 0.001] + [0, 0, 0.77],
                rng.uniform(-0.5, 0.5, (1800, 3)) * [3.8, 0.001, 2.2] + [0, 1.3, 1.1],
            ]
        )

    rotation = Rotation.from_euler("xyz", [0.23, -0.32, 2.93])
    expected = capture()
    source = rotation.inv().apply(expected - np.array([0.4, -0.2, 0.6])) / 0.24
    recovered, _ = propose_alignment(source, capture(), rotation.inv().apply([0, 0, 1]))
    np.testing.assert_allclose(recovered.apply(source), expected, atol=0.02)


def test_one_optical_correction_for_a_drifting_arc_including_an_unseen_view() -> None:
    correction = Alignment(
        rotation_xyzw=(0.04, 0, 0.02, 1), translation_m=(0.01, 0.16, -0.02), scale=1.09
    )
    # The two middle and two end views are fit data. Index 14 is withheld.
    indices = {"first": 10, "a": 12, "b": 16, "last": 18}

    def view(index: int) -> CameraView:
        return CameraView(
            center=((index - 14) / 20, 0, 1.3),
            camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
            intrinsics=(800, 512, 384, 0.07),
            width=1024,
            height=768,
        )

    views = {k: view(i) for k, i in indices.items()}
    landmarks = {"p": (0.25, 0.21, 0.0), "q": (-0.25, 0.21, 0.0), "r": (0.25, -0.15, 0.0)}
    fit = {
        k: Tie(
            lidar_m=xyz,
            pixels={
                name: tuple(correction.camera(camera).project(np.array(xyz)))
                for name, camera in views.items()
            },
        )
        for k, xyz in landmarks.items()
    }
    arc = CameraArc(first=10, last=18, fit=fit)
    measured = align_arc(arc, views, indices)
    assert len(measured["observations"]) == 12
    assert max(row["after_px"] for row in measured["observations"]) < 1e-6
    for i in [9, 10, 14, 18, 19]:
        original = view(i)
        target = correction.camera(original) if 10 <= i <= 18 else original
        actual = arc_camera(original, i, [measured])
        np.testing.assert_allclose(actual.center, target.center, atol=1e-7)
        np.testing.assert_allclose(actual.camera_from_world, target.camera_from_world, atol=1e-7)
        assert actual.intrinsics == original.intrinsics
    with pytest.raises(ValueError, match="registered fit view"):
        align_arc(arc.model_copy(update={"first": 11}), views, indices)
