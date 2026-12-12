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
    from dimos.msgs.raw.geometry_msgs.Point import Point as Point
    from dimos.msgs.raw.geometry_msgs.Pose import Pose as Pose
    from dimos.msgs.raw.geometry_msgs.Quaternion import Quaternion as Quaternion
    from dimos.msgs.raw.geometry_msgs.Twist import Twist as Twist
    from dimos.msgs.raw.nav_msgs.OccupancyGrid import OccupancyGrid as OccupancyGrid
    from dimos.msgs.raw.nav_msgs.Odometry import Odometry as Odometry
    from dimos.msgs.raw.std_msgs.Header import Header as Header
