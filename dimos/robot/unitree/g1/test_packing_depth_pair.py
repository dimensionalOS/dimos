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

"""Capture-time pairing for the packing head camera."""

from collections import deque

import numpy as np
import pytest

from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.robot.unitree.g1.packing_sensors import _latest_rgbd


@pytest.mark.parametrize("skew", [0.0, -0.000044, 0.000044])
def test_pack_camera_matches_sim_and_realsense_without_retiming(skew: float) -> None:
    depth = Image.from_numpy(np.ones((2, 2), dtype=np.float32), ImageFormat.DEPTH, "head", 1.0)
    color = Image.from_numpy(
        np.zeros((2, 2, 3), dtype=np.uint8), ImageFormat.RGB, "head", 1.0 + skew
    )
    further = Image.from_numpy(color.data, ImageFormat.RGB, "head", 1.0008)
    next_depth = Image.from_numpy(depth.data, ImageFormat.DEPTH, "head", 1.033)
    next_color = Image.from_numpy(color.data, ImageFormat.RGB, "head", 1.033)
    colors, depths = deque([color, further, next_color]), deque([depth, next_depth])
    assert _latest_rgbd(colors, depths, after=0.9, through=1.0) == (color, depth)
    assert (color.ts, depth.ts) == (1.0 + skew, 1.0)
    assert _latest_rgbd(colors, depths, after=1.0, through=1.025) is None
    assert _latest_rgbd(colors, depths, after=1.0, through=1.033) == (next_color, next_depth)


def test_pack_camera_skips_color_gaps_outside_existing_rim_tolerance() -> None:
    depth = Image.from_numpy(np.ones((2, 2), dtype=np.uint16), ImageFormat.DEPTH16, "head", 2.0)
    color = Image.from_numpy(np.zeros((2, 2, 3), dtype=np.uint8), ImageFormat.RGB, "head", 2.0011)
    assert _latest_rgbd(deque([color]), deque([depth]), after=1.9, through=2.1) is None
