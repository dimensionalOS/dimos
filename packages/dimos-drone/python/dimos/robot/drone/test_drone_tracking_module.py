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

from collections.abc import Callable

import cv2
import pytest

from dimos.core.packages import MissingPackageError
from dimos.robot.drone.drone_tracking_module import DroneTrackingModule


def test_a_missing_model_is_named_before_the_module_is_deployed(
    uninstall: Callable[..., None],
) -> None:
    uninstall("dimos-models", "dimos.models.qwen.video_query")

    with pytest.raises(MissingPackageError) as error:
        DroneTrackingModule.check_dependencies()

    assert str(error.value) == (
        "DroneTrackingModule needs dimos-models: pip install dimos-models==1.2.3"
    )


def test_a_plain_opencv_build_is_named_before_the_module_is_deployed(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # What opencv-python leaves when it is installed over the contrib build.
    monkeypatch.delattr(cv2.legacy, "TrackerCSRT_create")

    with pytest.raises(ImportError, match="--force-reinstall --no-deps 'opencv-contrib-python"):
        DroneTrackingModule.check_dependencies()
