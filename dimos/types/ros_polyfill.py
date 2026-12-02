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

try:
    from geometry_msgs.msg import Vector3 as Vector3
except ImportError:
    from dimos.msgs.geometry_msgs.Vector3 import Vector3 as Vector3

try:
    from geometry_msgs.msg import (
        Point as Point,
        Pose as Pose,
        Quaternion as Quaternion,
        Twist as Twist,
    )
    from nav_msgs.msg import OccupancyGrid as OccupancyGrid, Odometry as Odometry
    from std_msgs.msg import Header as Header
except ImportError:
    from dimos.messages.python.geometry_msgs import (
        Point as Point,
        Pose as Pose,
        Quaternion as Quaternion,
        Twist as Twist,
    )
    from dimos.messages.python.nav_msgs import OccupancyGrid as OccupancyGrid, Odometry as Odometry
    from dimos.messages.python.std_msgs import Header as Header
