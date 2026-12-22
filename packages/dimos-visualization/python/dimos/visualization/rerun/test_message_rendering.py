# Copyright 2025-2026 Dimensional Inc.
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
import open3d as o3d
import pytest
import rerun as rr

from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


def test_to_rerun_video_stream() -> None:
    packet = b"\x00\x00\x00\x01\x65payload"
    stream = CompressedVideo(data=packet, format="h264").to_rerun()
    assert isinstance(stream, rr.VideoStream)
    assert bytes(stream.sample.as_arrow_array().to_pylist()[0]) == packet  # type: ignore[union-attr]


def test_to_rerun_unknown_codec() -> None:
    with pytest.raises(ValueError, match="mjpeg"):
        CompressedVideo(data=b"", format="mjpeg").to_rerun()


def test_compressed_image_renders_as_encoded_image() -> None:
    image = Image.from_numpy(np.zeros((8, 8, 3), dtype=np.uint8))
    assert isinstance(CompressedImage.from_image(image).to_rerun(), rr.EncodedImage)


def test_pose_array_renders_an_arrow_for_each_pose() -> None:
    empty = PoseArray().to_rerun()
    single = PoseArray(poses=[Pose(1.0, 2.0, 3.0)]).to_rerun()

    assert isinstance(empty, rr.Arrows3D)
    assert empty.origins.as_arrow_array().to_pylist() == []
    assert isinstance(single, rr.Arrows3D)
    assert single.origins.as_arrow_array().to_pylist() == [[1.0, 2.0, 3.0]]


@pytest.mark.parametrize(
    ("orientation", "expected_rotation"),
    [
        ((0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        ((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0)),
        ((0.5, 0.5, 0.5, 0.5), (0.5, 0.5, 0.5, 0.5)),
    ],
    ids=["no-heading", "identity", "heading"],
)
def test_to_rerun_renders_rotation_without_changing_pose(
    orientation: tuple[float, float, float, float],
    expected_rotation: tuple[float, float, float, float],
) -> None:
    pose = PoseStamped(position=(1.0, 2.0, 3.0), orientation=orientation)
    encoded = pose.lcm_encode()

    transform = pose.to_rerun()

    assert isinstance(transform, rr.Transform3D)
    assert transform.translation.as_arrow_array().to_pylist() == [[1.0, 2.0, 3.0]]
    assert transform.quaternion.as_arrow_array().to_pylist() == [list(expected_rotation)]
    assert pose.lcm_encode() == encoded


def test_to_rerun_points_mode_is_screen_space() -> None:
    cloud = PointCloud2.from_numpy(np.array([[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]]))

    points = cloud.to_rerun(mode="points", voxel_size=0.05, ui_radius=1.5)
    spheres = cloud.to_rerun(mode="spheres", voxel_size=0.05)

    # Rerun encodes screen-space radii as negative values.
    assert points.radii.as_arrow_array().to_pylist() == pytest.approx([-1.5])
    assert spheres.radii.as_arrow_array().to_pylist() == pytest.approx([0.025])


def test_to_rerun_keeps_the_clouds_own_rgb() -> None:
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(np.array([[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]]))
    pcd.colors = o3d.utility.Vector3dVector(np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]))
    cloud = PointCloud2(pointcloud=pcd)

    colored = cloud.to_rerun(mode="points")
    assert colored.colors is not None
    assert colored.class_ids is None

    ramp = cloud.to_rerun(mode="points", rgb=False)
    assert ramp.colors is None
    assert ramp.class_ids is not None
