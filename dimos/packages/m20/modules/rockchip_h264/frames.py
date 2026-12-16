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
"""The camera pair's USD and the names of its optical frames, which its sim twin carries and the M20's real camera driver hard-codes."""

from pathlib import Path

CAMERAS_USD_PATH = Path(__file__).parent / "assets" / "rockchip_h264_cameras.usda"
# Each optical frame (z forward, x right, y down) by the name the real driver stamps its video and CameraInfo with.
CAMERAS_FRAMES = {
    "front_camera_optical": "rockchip_h264_cameras/cameras_link/front_optical",
    "rear_camera_optical": "rockchip_h264_cameras/cameras_link/rear_optical",
}
