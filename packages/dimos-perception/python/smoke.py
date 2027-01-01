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

"""Smoke test of an installed dimos-perception.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

import cv2
import numpy as np

from dimos.core.packages import MissingPackageError
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.detection.module2D import Detection2DModule
from dimos.perception.fiducial.marker_detect import detect_markers_in_image

MARKER = 7
SIDE_PX = 200
SIDE_M = 0.1
FOCAL_PX = 600.0


def marker_on_white() -> Image:
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    picture = np.full((480, 640), 255, np.uint8)
    picture[140 : 140 + SIDE_PX, 220 : 220 + SIDE_PX] = cv2.aruco.generateImageMarker(
        dictionary, MARKER, SIDE_PX
    )
    return Image.from_numpy(cv2.cvtColor(picture, cv2.COLOR_GRAY2BGR), frame_id="camera_optical")


if __name__ == "__main__":
    camera = CameraInfo.from_intrinsics(
        fx=FOCAL_PX,
        fy=FOCAL_PX,
        cx=320.0,
        cy=240.0,
        width=640,
        height=480,
        frame_id="camera_optical",
    )
    (marker,) = detect_markers_in_image(
        marker_on_white(),
        camera_info=camera,
        world_T_optical=Transform.identity(),
        marker_length_m=SIDE_M,
        aruco_dictionary="DICT_4X4_50",
    )
    print(f"marker {marker.marker_id} at {marker.center}")
    assert marker.marker_id == MARKER
    assert abs(marker.center.z - SIDE_M * FOCAL_PX / SIDE_PX) < 0.01

    try:
        Detection2DModule(camera_info=camera)
    except MissingPackageError as error:
        print(error)
        assert "pip install dimos-models" in str(error)
    else:
        raise AssertionError("Detection2DModule found a detector without dimos-models")
