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

import json

from dimos.hardware.sensors.camera.realsense.camera import RealSenseCameraConfig
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.manipulators.dual_openyam.blueprints.leader_collection import (
    dual_openyam_collection_camera,
)
from dimos.robot.manipulators.dual_openyam.model import DUAL_OPENYAM_CALIBRATION_PATH
from dimos.robot.manipulators.dual_openyam.overhead_camera_tf import (
    OVERHEAD_CAMERA_FRAME,
    OverheadCameraTf,
)


def test_overhead_camera_is_published_on_tf_where_the_calibration_put_it(wait_until) -> None:
    pose = json.loads(DUAL_OPENYAM_CALIBRATION_PATH.read_text())["overhead_camera"]["camera_in_rig"]
    module = OverheadCameraTf()
    received: list[TFMessage] = []
    module.tf.subscribe(received.append)
    try:
        module.start()
        wait_until(lambda: len(received) >= 2, timeout=2.0)
    finally:
        module.stop()

    assert module.config.publish_hz == 10.0
    for message in received[:2]:
        [transform] = message.transforms
        assert transform.frame_id == "world"
        assert transform.child_frame_id == OVERHEAD_CAMERA_FRAME
        assert transform.translation.to_tuple() == tuple(pose["xyz_m"])
        assert transform.rotation.to_tuple() == tuple(pose["quat_xyzw"])


def test_the_published_frame_is_the_one_the_overhead_cloud_is_in() -> None:
    [camera] = dual_openyam_collection_camera("overhead", pointcloud=True).blueprints
    stem = RealSenseCameraConfig().frame_id.removesuffix("_link")
    assert camera.kwargs["frame_id_prefix"] == "overhead"
    assert camera.kwargs["align_depth_to_color"] is True
    assert OVERHEAD_CAMERA_FRAME == f"overhead/{stem}_color_optical_frame"
