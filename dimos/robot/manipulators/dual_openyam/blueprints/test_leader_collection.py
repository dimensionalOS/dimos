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

from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.robot.manipulators.dual_openyam.blueprints.leader_collection import (
    learning_collect_leader_dual_openyam,
)


def test_leader_collection_cameras_send_colour_only() -> None:
    blueprint = learning_collect_leader_dual_openyam.solidify()
    cameras = [atom for atom in blueprint.blueprints if atom.module is RealSenseCamera]

    assert [camera.name for camera in cameras] == [
        "overhead_camera",
        "left_wrist_camera",
        "right_wrist_camera",
    ]
    for camera in cameras:
        name = camera.name.removesuffix("_camera")
        assert camera.kwargs == {
            "instance_name": camera.name,
            "frame_id_prefix": name,
            "width": 640,
            "fps": 30,
            "enable_depth": False,
            "align_depth_to_color": False,
        }
        assert {
            port: stream
            for (instance, port), stream in blueprint.remapping_map.items()
            if instance == camera.name
        } == {stream: f"{name}_{stream}" for stream in ("color_image", "camera_info", "tf")}
