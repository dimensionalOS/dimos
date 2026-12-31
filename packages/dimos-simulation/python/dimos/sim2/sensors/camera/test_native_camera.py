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

"""The config the native camera's binary is sent."""

from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.native_camera import NativeCameraConfig


def test_the_stamped_frame_reaches_the_binary():
    camera = CameraConfig("camera_optical")
    config = NativeCameraConfig(frame_id=camera.frame_id, width=camera.width, height=camera.height)
    sent = config.to_config_dict()
    # frame_id is a module base field, dropped from the stdin JSON unless opted in.
    assert sent["frame_id"] == "camera_optical"
    assert "usd_frame_id" not in sent and "bake" not in sent
