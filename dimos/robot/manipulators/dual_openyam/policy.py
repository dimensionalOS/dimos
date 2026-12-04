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

"""Host contract for a LeRobot policy that watches the three dual OpenYAM cameras."""

from dimos.core.stream import In
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModule
from dimos.msgs.sensor_msgs.Image import Image

DUAL_OPENYAM_POLICY_CAMERAS = ("overhead", "left_wrist", "right_wrist")


class DualOpenYamLeRobotPolicyModule(LeRobotPolicyModule):
    """One checkpoint over both arms, both jaws and the three collection cameras.

    Each camera feeds the policy feature ``observation.images.<camera>``, the
    names the dual OpenYAM collection profiles record. The inherited
    ``color_image`` input stays unconnected.
    """

    implementation = "dimos_lerobot.multicamera_runtime:DualOpenYamLeRobotPolicyRuntime"

    overhead_color_image: In[Image]
    left_wrist_color_image: In[Image]
    right_wrist_color_image: In[Image]
