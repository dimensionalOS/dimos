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


"""Select insertions from visible pump centers in the measured tote frame."""

import numpy as np
import pytest

from dimos.robot.unitree.g1.packing import Stock, _vacancy


@pytest.mark.parametrize("side", [-1, 1])
def test_last_bottle_uses_the_wider_end_when_two_pumps_share_the_middle(side: int) -> None:
    stock = Stock(
        tote=np.array([-0.58, 0.52, 0.725]),
        bottle=np.array([-0.71, 0.52 + side * 0.22, 0.725]),
        yaw_rad=0.16,
        loose_count=1,
    )
    # Both front pumps project into the middle row. The wrist's preferred end
    # passes the old 45 mm point check but has no room for a bottle body.
    centers = [(-41, 78), (-45, -79), (-30, -16), (57, -34), (54, 16)]
    packed = np.array(
        [stock.in_survey(np.array([x, -side * y, 0.0]) / 1000)[:2] for x, y in centers]
    )

    for points in (packed, packed[::-1]):
        result = _vacancy(stock, points)

        assert result.pocket == pytest.approx((0.0387, -side * 0.084, 0.007))
        assert result.pocket_center == pytest.approx((0.0387, -side * 0.092, 0.007))
        target = result.in_survey(result.pocket_center)[:2]
        assert np.min(np.linalg.norm(points - target, axis=1)) >= 0.076


@pytest.mark.parametrize("side", [-1, 1])
def test_paired_reaches_keep_the_near_end_for_each_wrist(side: int) -> None:
    stock = Stock(np.zeros(3), np.array([-0.12, side * 0.22, 0.0]), loose_count=3)
    packed = np.array([(-0.033, side * 0.084), (-0.047, -side * 0.084), (-0.030, 0.0)])

    assert _vacancy(stock, packed).pocket == (0.0387, side * 0.084, 0.007)


def test_end_shift_keeps_the_bottle_inside_the_wall() -> None:
    stock = Stock(np.zeros(3), np.array([-0.12, -0.22, 0.0]), loose_count=1)
    packed = np.array(
        [(-0.0387, -0.084), (-0.0387, 0), (-0.0387, 0.084), (0.0387, -0.040), (0.0387, 0.026)]
    )

    result = _vacancy(stock, packed)

    assert result.pocket == (0.0387, 0.084, 0.007)
    assert result.pocket_center[1] + 0.076 / 2 == pytest.approx(0.261 / 2)
