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

import threading

import pytest

from dimos.sim2.camera import SimCamera
from dimos.sim2.sensors.camera.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer


def test_shared_device_retains_its_optical_calibration_and_rejects_a_second_owner():
    pytest.importorskip("pxr")
    device = SimCamera(instance_name="main/left/simcamera", shared_renderer=True)
    try:
        config = device.camera_config("main/camerarendermodule")
        lens = device.lens()
        assert config.frame_id == "main/left/camera_optical"
        assert (config.width, config.height, config.fx, config.fy, config.cx, config.cy) == (
            lens.width,
            lens.height,
            lens.K[0],
            lens.K[4],
            lens.K[2],
            lens.K[5],
        )
        assert device.camera_config("main/camerarendermodule") == config
        with pytest.raises(ValueError, match="another renderer"):
            device.camera_config("second")
    finally:
        device.stop()


def test_stopping_during_capture_drains_the_native_call_before_freeing_shared_pixels(mocker):
    module = CameraRenderModule(cameras=("left/simcamera",), renderer=MujocoRenderer)
    started, release, completed = threading.Event(), threading.Event(), threading.Event()
    module.renderer = mocker.Mock(spec=MujocoRenderer)
    module.renderer.cancel.side_effect = release.set

    def capture():
        started.set()
        assert release.wait(5)
        completed.set()

    module._thread = threading.Thread(target=capture)
    module._thread.start()
    try:
        assert started.wait(5)
        module.stop()
        assert completed.is_set()
        assert not module._thread.is_alive()
    finally:
        release.set()
        module._thread.join(timeout=5)
