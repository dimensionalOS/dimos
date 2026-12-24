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
"""The camera's USD and the name of its optical frame, which its sim twin and its real driver both stamp with."""

from pathlib import Path

CAMERA_USD_PATH = Path(__file__).parent / "assets" / "rockchip_h264_camera.usda"
# The optical frame (z forward, x right, y down) by the name the real driver stamps its video and CameraInfo with.
CAMERA_FRAMES = {"camera_optical": "rockchip_h264_camera/camera_link/camera_optical"}
