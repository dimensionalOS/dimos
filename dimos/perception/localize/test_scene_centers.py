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


"""Metric sensor projections and learned center decoding."""

import numpy as np

from dimos.perception.localize.scene_centers import centers, surface_image


def test_registered_column_keeps_all_returns_and_ignores_outside_samples() -> None:
    origin = np.array([3, 5, 1], np.float32)
    points = np.array([[3.2, 5.5, 1.25], [3.6, 5.5, 1.5], [2.99, 5.5, 8]], np.float32)
    color = np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255]], np.uint8)
    image = surface_image(points, color, origin, (2, 2), 1.0)
    np.testing.assert_allclose(image[:, 0, 0], [0.5, 0.375, np.log(3), 0.5, 0.5, 0])
    assert np.count_nonzero(image[:, 1]) == 0


def test_distinct_classes_keep_their_own_offsets_and_attributes() -> None:
    origin = np.array([1.0, 2.0, 3.0], np.float32)
    logits = np.zeros((3, 8, 8), np.float32)
    votes = np.zeros((3, 8, 8), np.float32)
    logits[1, 2, 2:4] = [5.0, 4.0]
    logits[2, 5, 6] = 3.0
    votes[:, 2, 2] = [0.5, 0.4, 10.0]
    votes[:, 2, 3] = [0.5, -0.4, 12.0]
    first, second = centers(logits, votes, origin, 0.01)
    assert (first.label, second.label) == (1, 2)
    assert first.attributes == (11.0,)
    np.testing.assert_allclose(first.xy, [1.03, 2.03])
    np.testing.assert_allclose(second.xy, [1.055, 2.065])


def test_background_creates_no_objects() -> None:
    logits = np.zeros((3, 8, 8), np.float32)
    assert centers(logits, np.zeros_like(logits), np.zeros(2, dtype=np.float32), 0.01) == ()


def test_underside_and_floor_cannot_color_an_empty_column() -> None:
    origin = np.array([0, 0, 0.72], np.float32)
    points = np.array([[0, 0, 0.72], [0, 0, 0.65], [1, 0, 0]], np.float32)
    color = np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255]], np.uint8)
    image = surface_image(points, color, origin, (2, 1), 1.0)
    np.testing.assert_allclose(image[:, 0, 0], [0, 0, np.log(2), 1, 0, 0])
    assert not image[:, 1, 0].any()
