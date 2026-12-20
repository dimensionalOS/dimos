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

"""Geometry of optical labels and use of the selected hand."""

from __future__ import annotations

from dataclasses import replace

from delivery_motion import Segment
from delivery_vision import rim
import numpy as np
from render_vision import exposures, lip, locations, schedule
from scipy.spatial.transform import Rotation


def test_training_uses_the_physical_frame_of_each_reach_after_pauses_and_retries() -> None:
    e = dict(over=300, lower=550, move=1220, set=1430, release=1630, done=2010)
    s = Segment(0, 0, 2020, 0, e, np.empty((0, 2, 3)), np.empty((0, 3)))
    ref = np.array([314, 315, 315, 315, 450, 1208, 449, 450, 1208])
    assert list(exposures(s, ref)) == [
        (3, 315, "head"),
        (4, 450, "head"),
        (7, 450, "head"),
        (5, 1208, "left"),
        (8, 1208, "left"),
    ]


def test_layout_uses_interior_and_leaves_airborne_or_unseen_bases_unlabelled() -> None:
    size = np.array([0.3, 0.2, 0.12])
    local = np.array([[0, 0, 0.009], [0.16, 0, 0], [0, 0, 0.20], [0, -0.08, 0.009]])
    pixels = np.array([[100, 100], [110, 90], [20, 20], [219, 255]], dtype=float)
    np.testing.assert_array_equal(locations(local, local[:, 2], pixels, size), [1, 0, 2, 2])


def test_training_lip_matches_inference_frame_at_a_new_heading() -> None:
    center = np.array([0.243, 0.808])
    rot = Rotation.from_euler("z", -1.26).as_matrix()
    dimensions = np.array([0.36, 0.27, 0.15])
    corners = lip(center, rot, dimensions)
    np.testing.assert_allclose(
        np.linalg.norm(np.diff(corners, axis=0), axis=-1), [0.36, 0.27, 0.36]
    )
    xy, heading = rim(corners)
    np.testing.assert_allclose(xy, center)
    np.testing.assert_allclose(heading, rot, atol=1.0e-12)


def test_all_wrist_samples_follow_the_active_pick_and_precede_opening() -> None:
    e = dict(over=300, lower=550, move=1220, set=1430, release=1630, done=2010)
    s = Segment(0, 0, 2020, 0, e, np.empty((0, 2, 3)), np.empty((0, 3)))
    for hand, source in enumerate(("left", "right")):
        frames = list(schedule(replace(s, hand=hand)))
        assert {k for t, k in frames} == {"head", source}
        exposure = [t for t, k in frames if k == source]
        assert min(exposure) < e["move"] < e["set"] < max(exposure) < e["release"]
