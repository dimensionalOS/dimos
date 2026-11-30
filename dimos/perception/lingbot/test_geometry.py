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

from dataclasses import replace

import numpy as np
import pytest

from dimos.perception.lingbot.geometry import (
    DepthGeometryConfig,
    FrameGeometry,
    MetricDepth,
    processed_intrinsics,
    scale_ratios,
)


@pytest.fixture
def frame():
    k = np.array([[8.0, 0, 8], [0, 8, 8], [0, 0, 1]])
    xy = np.array([[x, y] for x in (-1.0, 0.0, 1.0) for y in (-1.0, 0.0, 1.0)])
    anchors = np.column_stack((xy, np.full(len(xy), 2.0)))
    return FrameGeometry(12.3, "camera", k, (16, 16), np.eye(4), anchors)


@pytest.fixture
def config():
    return DepthGeometryConfig(
        calibration_frames=8, min_scale_anchors=3, max_height_m=3, decimation=4
    )


def test_known_intrinsics_follow_cover_crop():
    k = np.array([[250.0, 0, 240], [0, 250, 192], [0, 0, 1]])
    actual = processed_intrinsics(k, (480, 384), (512, 288))
    np.testing.assert_allclose(
        actual, [[250 * 512 / 480, 0, 256], [0, 250 * 410 / 384, 144], [0, 0, 1]]
    )


def test_scale_is_prefix_only_and_preserves_depth(frame, config):
    geometry = MetricDepth(config)
    depth, confidence = np.ones((16, 16)), np.full((16, 16), 5.0)
    for _ in range(8):
        assert geometry.cloud(depth, confidence, frame) is None
    assert geometry.scale == pytest.approx(2)
    # Later measurements cannot alter scale or leak into earlier map points.
    future = replace(frame, anchors=frame.anchors * 1.5)
    cloud, scores = geometry.cloud(depth, confidence, future)
    assert geometry.scale == pytest.approx(2)
    np.testing.assert_allclose(cloud[:, 2], 2)
    np.testing.assert_allclose(scores, 5)


def test_low_confidence_and_ambiguous_scales_do_not_initialize(frame, config):
    depth = np.ones((16, 16))
    assert (
        len(scale_ratios(depth, np.zeros_like(depth), frame.intrinsics, frame.anchors, config)) == 0
    )
    geometry = MetricDepth(config)
    for index in range(16):
        varied = replace(frame, anchors=frame.anchors * (1 if index % 2 else 2))
        assert geometry.cloud(depth, depth * 5, varied) is None
    assert geometry.scale is None
    assert geometry.spread > config.max_scale_spread


def test_negative_heights_are_preserved_and_invalid_depths_removed(frame, config):
    geometry = MetricDepth(config)
    geometry.scale = 2.0
    transform = np.eye(4)
    transform[2, 3] = -2.5
    depth, confidence = np.ones((16, 16)), np.full((16, 16), 5.0)
    depth[0, 0] = np.nan
    confidence[0, 4] = 0
    cloud, scores = geometry.cloud(depth, confidence, replace(frame, height_from_camera=transform))
    assert len(cloud) == 14
    assert np.isfinite(cloud).all()
    np.testing.assert_allclose(cloud[:, 2] - 2.5, -0.5)
    assert np.all(scores >= config.min_depth_confidence)
