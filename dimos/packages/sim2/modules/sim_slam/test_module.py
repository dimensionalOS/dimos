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

from types import SimpleNamespace
from typing import Any

from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.packages.sim2.modules.sim_slam.module import SimSlam


def test_its_tf_is_dimslams_from_the_same_frame_ids() -> None:
    slam = SimSlam(odom_frame_id="main/map", output_frame_id="main/base_link")
    try:
        assert slam.tf_edge_ids == {("main/map", "main/base_link")}
    finally:
        slam.stop()
    quiet = SimSlam(odom_frame_id="main/map", output_frame_id="main/base_link", publish_tf=False)
    try:
        assert quiet.tf_edge_ids == set()
    finally:
        quiet.stop()


async def test_the_true_odom_passes_through_unchanged_onto_odometry() -> None:
    slam = SimSlam(odom_frame_id="main/map", output_frame_id="main/base_link")
    try:
        sent: list[Odometry] = []
        slam.odometry.publish = sent.append  # type: ignore[method-assign]
        placed: list[Any] = []
        slam._tf = SimpleNamespace(publish=lambda *t: placed.extend(t), dispose=lambda: None)  # type: ignore[assignment]
        odom = Odometry(ts=3.0, frame_id="main/map", child_frame_id="main/base_link")
        await slam.handle_odom(odom)
        assert sent == [odom]
        assert [(t.frame_id, t.child_frame_id) for t in placed] == [("main/map", "main/base_link")]
    finally:
        slam.stop()
