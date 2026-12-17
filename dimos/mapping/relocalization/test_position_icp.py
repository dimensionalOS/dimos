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

"""Known-place registration tests in a synthetic corner, without ICP pose inputs."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization.position_icp import Array, PositionICP


def corner() -> Array:
    rng = np.random.default_rng(42)
    # Three finite, off-center planes with different surface extents.
    points = rng.uniform(-1.6, 1.8, (30000, 3))
    points[:10000, 0] = 1.7
    points[10000:20000, 1] = -1.3
    points[20000:, 2] = 0
    return points


@pytest.mark.parametrize("heading", [-0.043, 0.0, 0.036])
def test_marked_stance_and_tracking_reject_moving_objects(heading: float) -> None:
    points = corner()
    tracker = PositionICP(points)
    rng = np.random.default_rng(7129)
    sensor = np.array([0.11, 0.07, 1.2])
    approximate = sensor + np.array([-0.012, 0.007, -0.009])
    # Different pixels, noise and foreground returns from an unseen load.
    rays = points[rng.choice(len(points), size=4500, replace=False)] - sensor
    rays += rng.normal(0, 0.003, size=rays.shape)
    rays[:700] = rng.normal([0.85, 0.02, -0.6], 0.09, (700, 3))
    skewed = Rotation.from_euler("z", -heading).apply(rays)
    yaw = tracker.align_heading(skewed, approximate)
    assert abs(yaw - heading) < 0.0015
    registered = Rotation.from_euler("z", yaw).apply(skewed)
    fix = tracker.locate(registered, approximate)
    np.testing.assert_allclose(fix.position, sensor, atol=0.002)
    assert fix.residual_m < 0.005 and fix.support > 40


def test_a_floor_cannot_resolve_translation_or_yaw() -> None:
    points = corner()[20000:]
    tracker = PositionICP(points)
    seed = np.array([0.0, 0.0, 1.15])
    with pytest.raises(ValueError, match="fitted axes"):
        tracker.locate(points - seed, seed)
    with pytest.raises(ValueError, match="fitted axes"):
        tracker.align_heading(points - seed, seed)


def test_wrong_place_and_conflicting_headings_do_not_publish_a_fix() -> None:
    points = corner()
    tracker = PositionICP(points)
    sensor = np.array([0.1, -0.12, 1.15])
    rays = points[::4] - sensor
    with pytest.raises(ValueError, match="overlap"):
        tracker.locate(rays, sensor + 10)
    mixed = rays.copy()
    mixed[::2] = Rotation.from_euler("z", 0.025).apply(rays[::2])
    with pytest.raises(ValueError, match="Inconsistent"):
        tracker.align_heading(mixed, sensor)
    rays[0, 0] = np.inf
    with pytest.raises(ValueError, match="finite"):
        tracker.locate(rays, sensor)


def test_degenerate_survey_fails_early() -> None:
    with pytest.raises(ValueError, match="independent"):
        PositionICP(np.zeros((500, 3)))
    with pytest.raises(ValueError, match="finite"):
        PositionICP(np.full((4, 3), np.nan))


def test_walking_survey_recovers_normal_constraints_from_noisy_planes() -> None:
    points = corner()
    rng = np.random.default_rng(128)
    # A fused map has significantly more scatter than one static scan.
    tracker = PositionICP(points + rng.normal(0.0, 0.016, points.shape))
    sensor = np.array([0.11, 0.07, 1.2])
    rays = points[::5] - sensor
    fix = tracker.locate(rays, sensor + np.array([-0.015, 0.011, -0.009]))
    np.testing.assert_allclose(fix.position, sensor, atol=0.005)
