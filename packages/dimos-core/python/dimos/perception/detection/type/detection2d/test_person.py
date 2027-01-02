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
import pytest


def test_person_from_ros_raises() -> None:
    """Test that Detection2DPerson.from_ros_detection2d() raises NotImplementedError."""
    from dimos.perception.detection.type.detection2d.person import Detection2DPerson

    with pytest.raises(NotImplementedError) as exc_info:
        Detection2DPerson.from_ros_detection2d()

    # Verify the error message is informative
    error_msg = str(exc_info.value)
    assert "keypoint data" in error_msg.lower()
    assert "Detection2DBBox" in error_msg
