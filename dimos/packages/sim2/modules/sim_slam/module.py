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
"""SLAM for a simulated robot: its true pose from the world, on tf and as odometry where a real SLAM module puts them, and its lidar clouds passed on as deskewed (a cast cloud has no motion skew)."""

from dimos.core.stream import In, Out
from dimos.core.tf_module import TfModule, TfModuleConfig
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


class SimSlamConfig(TfModuleConfig):
    """DimSlam's tf roles: odom (the true odometry's frame) and body (the body it places), odom -> body published when declared."""

    tf_frames_global: dict[str, str] = {"odom": "odom", "body": "base_link"}
    tf_edges: list[tuple[str, str]] = [("odom", "body")]


class SimSlam(TfModule):
    """DimSlam's outputs from a simulated body's true odom passed straight through (no estimate): odometry and odom -> output frame on tf, each lidar cloud on deskewed_cloud (a cast cloud has no motion skew)."""

    config: SimSlamConfig
    odom: In[Odometry]
    lidar: In[PointCloud2]
    odometry: Out[Odometry]
    # DimSlam's camera depth cloud, which a camera-less SLAM never publishes
    depth_cloud: Out[PointCloud2]
    deskewed_cloud: Out[PointCloud2]

    async def handle_odom(self, odom: Odometry) -> None:
        if ("odom", "body") in {tuple(edge) for edge in self.config.tf_edges}:
            self.tfbuffer.publish(Transform.from_pose(self.frame.body, odom.to_pose_stamped()))
        self.odometry.publish(odom)

    async def handle_lidar(self, cloud: PointCloud2) -> None:
        self.deskewed_cloud.publish(cloud)
