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

from dimos.core.coordination.blueprints import Blueprint
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.vision_msgs.Detection2DArray import Detection2DArray
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.perception.fiducial.marker_detection_stream_module import MarkerDetectionStreamModule
from dimos.perception.fiducial.marker_tf_module import MarkerTfModule
from dimos.robot.unitree.go2.blueprints.smart.unitree_go2 import unitree_go2_markers
from dimos.robot.unitree.go2.blueprints.smart.unitree_go2_detection import unitree_go2_detection


def test_unitree_go2_markers_uses_detector_backed_tf_stack() -> None:
    assert isinstance(unitree_go2_markers.solidify(), Blueprint)

    modules = [bp.module for bp in unitree_go2_markers.solidify().blueprints]
    assert MarkerDetectionStreamModule in modules
    assert MarkerTfModule in modules

    detector = next(
        bp
        for bp in unitree_go2_markers.solidify().blueprints
        if bp.module is MarkerDetectionStreamModule
    )
    assert detector.kwargs["marker_length_m"] == 0.1
    assert detector.kwargs["camera_info"].frame_id == "camera_optical"
    assert (
        unitree_go2_markers.solidify().transport_map[("detections", Detection3DArray)].topic.topic
        == "/marker_detection/detections"
    )


def test_unitree_go2_detection_topics() -> None:
    transports = unitree_go2_detection.solidify().transport_map
    assert transports["detections", Detection2DArray].topic.topic == "/detector3d/detections"
    for i in range(3):
        assert (
            transports[f"detected_pointcloud_{i}", PointCloud2].topic.topic
            == f"/detector3d/pointcloud/{i}"
        )
        assert transports[f"detected_image_{i}", Image].topic.topic == f"/detector3d/image/{i}"
