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

"""AprilTag detections from the M20 front camera.

On a recording: ``dimos --replay-db <recording> run replay m20-fiducials``.
"""

from dimos.perception.fiducial.detector import FiducialDetector

M20_TAG_SIZE_M = 0.16

m20_fiducials = FiducialDetector.blueprint(tag_size_m=M20_TAG_SIZE_M).remappings(
    [
        (FiducialDetector, "video", "front_camera"),
        (FiducialDetector, "camera_info", "front_camera_info"),
    ]
)
