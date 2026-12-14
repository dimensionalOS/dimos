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

import math
from pathlib import Path

import numpy as np
import trimesh

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.perception.camera_view import CameraView
from dimos.perception.localize.self_mask import LinkHulls, SelfMaskConfig
from dimos.protocol.tf.tf import MultiTBuffer

# A camera 1 m above the origin looking straight down (x right, y down in the image).
DOWN = np.diag([1.0, -1.0, -1.0, 1.0])
DOWN[2, 3] = 1.0
CAMERA = CameraView(CameraInfo.from_intrinsics(100.0, 100.0, 50.0, 50.0, 100, 100), DOWN)
CUBE = np.array([[x, y, z] for x in (-0.1, 0.1) for y in (-0.1, 0.1) for z in (-0.1, 0.1)])


def at(x: float, y: float, z: float) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, 3] = (x, y, z)
    return pose


def test_a_link_covers_its_projection_padded() -> None:
    links = LinkHulls({"link": CUBE}, pad_px=2)
    mask = links.mask(CAMERA, {"link": at(0.0, 0.0, 0.5)})
    rows, cols = np.nonzero(mask)
    # The near face, 0.4 m away, spans +-0.25 of the focal length: pixels 25..75, plus 2.
    assert (cols.min(), cols.max()) == (23, 77)
    assert (rows.min(), rows.max()) == (23, 77)
    assert mask[50, 50]


def test_links_without_a_pose_or_behind_the_camera_are_left_out() -> None:
    links = LinkHulls({"link": CUBE, "other": CUBE}, pad_px=0)
    assert not links.mask(CAMERA, {}).any()
    assert not links.mask(CAMERA, {"link": at(0.0, 0.0, 2.0)}).any()


def test_links_load_from_a_urdf_with_their_visual_origins(tmp_path: Path) -> None:
    trimesh.creation.box(extents=(0.2, 0.2, 0.2)).export(tmp_path / "cube.stl")
    (tmp_path / "robot.urdf").write_text(
        """<robot name="r">
  <link name="base"/>
  <link name="hand">
    <visual>
      <origin xyz="0 0 0.3" rpy="0 0 0"/>
      <geometry><mesh filename="cube.stl"/></geometry>
    </visual>
  </link>
  <joint name="j" type="fixed"><parent link="base"/><child link="hand"/></joint>
</robot>"""
    )

    links = LinkHulls.from_urdf(tmp_path / "robot.urdf", prefixes=("left_", "right_"))

    assert set(links.hulls) == {"left_hand", "right_hand"}
    np.testing.assert_allclose(links.hulls["left_hand"].mean(axis=0), [0, 0, 0.3], atol=1e-9)
    assert links.mask(CAMERA, {"left_hand": at(0.0, 0.0, 0.2)})[50, 50]


def test_links_load_package_meshes_at_their_scale(tmp_path: Path) -> None:
    (tmp_path / "meshes").mkdir()
    trimesh.creation.box(extents=(0.2, 0.2, 0.2)).export(tmp_path / "meshes" / "cube.stl")
    (tmp_path / "robot.urdf").write_text(
        """<robot name="r">
  <link name="hand">
    <visual>
      <origin xyz="0.1 0 0" rpy="0 0 1.5707963267948966"/>
      <geometry><mesh filename="package://bot/meshes/cube.stl" scale="2 1 1"/></geometry>
    </visual>
  </link>
</robot>"""
    )

    links = LinkHulls.from_urdf(tmp_path / "robot.urdf", package_paths={"bot": tmp_path})

    hull = links.hulls["hand"]
    # Scaled along the mesh's x, then turned a quarter about z and moved 0.1 along x.
    np.testing.assert_allclose(hull.min(axis=0), [0.0, -0.2, -0.1], atol=1e-6)
    np.testing.assert_allclose(hull.max(axis=0), [0.2, 0.2, 0.1], atol=1e-6)


def test_links_are_drawn_where_tf_puts_them_at_the_picture_s_stamp() -> None:
    links = LinkHulls({"left_link": CUBE, "right_link": CUBE}, pad_px=0)
    tf = MultiTBuffer(buffer_size=math.inf)
    # The left link moves between two readings; the right one is on tf at neither.
    for ts, x in ((1.0, 0.0), (1.04, 0.3)):
        tf.receive_transform(
            Transform.from_matrix(
                at(x, 0.0, 0.5), frame_id="world", child_frame_id="left_link", ts=ts
            )
        )

    def drawn(ts: float) -> np.ndarray:
        return links.tf_mask(CAMERA, tf, ts, world_frame="world", tolerance=0.02)

    np.testing.assert_array_equal(drawn(1.0), links.mask(CAMERA, {"left_link": at(0, 0, 0.5)}))
    np.testing.assert_array_equal(drawn(1.04), links.mask(CAMERA, {"left_link": at(0.3, 0, 0.5)}))
    # No reading within the tolerance: nothing is drawn rather than another step's pose.
    assert not drawn(1.5).any()


def test_a_self_mask_config_draws_one_copy_of_the_robot_per_prefix(tmp_path: Path) -> None:
    trimesh.creation.box(extents=(0.2, 0.2, 0.2)).export(tmp_path / "cube.stl")
    (tmp_path / "robot.urdf").write_text(
        """<robot name="r">
  <link name="hand"><visual><geometry><mesh filename="cube.stl"/></geometry></visual></link>
</robot>"""
    )
    config = SelfMaskConfig(urdf=tmp_path / "robot.urdf", prefixes=["a/", "b/"], pad_px=1)

    links = config.hulls()

    assert set(links.hulls) == {"a/hand", "b/hand"} and links.pad_px == 1
