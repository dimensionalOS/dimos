# Copyright 2026-2027 Dimensional Inc.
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

from collections.abc import Iterator

import numpy as np
import pytest

from dimos.agents.graph.modules.body_cloud_depth import BodyCloudDepth
from dimos.agents.graph.observation import camera_info_from_intrinsic
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

_K = np.array(
    [[8.0, 0.0, 4.0], [0.0, 8.0, 4.0], [0.0, 0.0, 1.0]],
    dtype=np.float64,
)


class _IdentityTf:
    def get(
        self,
        parent_frame: str,
        child_frame: str,
        time_point: float | None = None,
        time_tolerance: float | None = None,
        *,
        forward_tolerance: float = 0.0,
        warn: bool = True,
    ) -> Transform:
        del time_point, time_tolerance, forward_tolerance, warn
        # Only the optical-from-body lookup is identity. A reversed lookup
        # shifts the point so a swapped TF call cannot keep the same pixel.
        if parent_frame == "front_camera_optical" and child_frame == "body":
            return Transform(frame_id=parent_frame, child_frame_id=child_frame)
        return Transform(
            translation=Vector3(10.0, 0.0, 0.0),
            frame_id=parent_frame,
            child_frame_id=child_frame,
        )


def _color(ts: float) -> Image:
    rgb = np.zeros((8, 8, 3), dtype=np.uint8)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


class _Clock:
    def __init__(self) -> None:
        self.now = 10.0

    def __call__(self) -> float:
        return self.now


def _odom(x: float, ts: float = 1.0) -> Odometry:
    return Odometry(ts=ts, frame_id="map", child_frame_id="body", pose=Pose(x, 0.0, 0.0))


@pytest.fixture
def projector() -> Iterator[BodyCloudDepth]:
    module = BodyCloudDepth()
    module.set_tf_lookup(_IdentityTf())
    module.set_clock(_Clock())
    module._on_info(camera_info_from_intrinsic(_K, width=8, height=8, ts=1.0))
    yield module
    module.stop()


def test_projects_body_point_and_stamps_depth_with_color_time(
    projector: BodyCloudDepth,
) -> None:
    cloud = PointCloud2.from_numpy(
        np.array([[0.0, 0.0, 1.2]], dtype=np.float64),
        frame_id="body",
        timestamp=1.0,
    )
    projector._on_cloud(cloud)
    published: list[Image] = []
    projector.sparse_depth.subscribe(published.append)
    projector._on_color(_color(9.5))
    assert len(published) == 1
    depth = published[0]
    assert depth.format == ImageFormat.DEPTH16
    assert int(depth.data[4, 4]) == 1200
    assert int(depth.data[0, 0]) == 0
    assert depth.ts == pytest.approx(9.5)
    assert depth.frame_id == "front_camera_optical"


def test_skips_depth_when_cloud_is_older_than_half_a_second(
    projector: BodyCloudDepth,
) -> None:
    clock = _Clock()
    projector.set_clock(clock)
    cloud = PointCloud2.from_numpy(
        np.array([[0.0, 0.0, 1.2]], dtype=np.float64),
        frame_id="body",
        timestamp=1.0,
    )
    projector._on_cloud(cloud)
    clock.now = 10.6
    assert projector.project_for_color(_color(2.0)) is None


def test_motion_aligns_body_cloud_to_the_color_pose(projector: BodyCloudDepth) -> None:
    clock = _Clock()
    projector.set_clock(clock)
    projector._on_odom(_odom(0.0, ts=1.0))
    cloud = PointCloud2.from_numpy(
        np.array([[0.0, 0.0, 1.2]], dtype=np.float64),
        frame_id="body",
        timestamp=1.0,
    )
    projector._on_cloud(cloud)
    clock.now = 10.2
    projector._on_odom(_odom(0.5, ts=1.2))
    depth = projector.project_for_color(_color(2.0))
    assert depth is not None
    assert int(depth.data[4, 4]) == 0
    assert int(depth.data[4, 1]) == 1200


def test_delayed_cloud_keeps_a_stationary_point_while_the_robot_moves(
    projector: BodyCloudDepth,
) -> None:
    clock = _Clock()
    projector.set_clock(clock)
    projector._on_odom(_odom(0.0, ts=1.0))
    clock.now = 10.2
    projector._on_odom(_odom(0.5, ts=1.2))
    cloud = PointCloud2.from_numpy(
        np.array([[0.0, 0.0, 1.2]], dtype=np.float64),
        frame_id="body",
        timestamp=1.0,
    )
    projector._on_cloud(cloud)
    depth = projector.project_for_color(_color(1_700_000_000.0))
    assert depth is not None
    assert int(depth.data[4, 4]) == 0
    assert int(depth.data[4, 1]) == 1200
    assert depth.ts == pytest.approx(1_700_000_000.0)


def test_color_publishes_the_pose_used_for_projection(
    projector: BodyCloudDepth,
) -> None:
    clock = _Clock()
    projector.set_clock(clock)
    projector._on_odom(_odom(0.0, ts=1.0))
    cloud = PointCloud2.from_numpy(
        np.array([[0.0, 0.0, 1.2]], dtype=np.float64),
        frame_id="body",
        timestamp=1.0,
    )
    projector._on_cloud(cloud)
    clock.now = 10.2
    projector._on_odom(_odom(0.5, ts=1.2))
    poses: list[PoseStamped] = []
    projector.projection_pose.subscribe(poses.append)
    projector._on_color(_color(2.0))
    assert len(poses) == 1
    assert poses[0].ts == pytest.approx(2.0)
    assert poses[0].x == pytest.approx(0.5)
