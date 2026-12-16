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

from pydantic import model_validator

from dimos.core.stream import In, Out
from dimos.core.tf_module import TfModule, TfModuleConfig
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


class SimSlamConfig(TfModuleConfig):
    """DimSlam's frame settings, its tf derived from them as DimSlam's is: odom_frame_id -> output_frame_id (never namespaced) unless publish_tf is off."""

    odom_frame_id: str = "odom"
    # The body the true odometry on odom places.
    output_frame_id: str = "base_link"
    publish_tf: bool = True

    @model_validator(mode="after")
    def _tf_from_frame_ids(self) -> "SimSlamConfig":
        self.tf_frames_local = {}
        self.tf_frames_global = {"odom": self.odom_frame_id, "body": self.output_frame_id}
        self.tf_edges = [("odom", "body")] if self.publish_tf else []
        return self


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
        if self.config.publish_tf:
            self.tfbuffer.publish(Transform.from_pose(self.frame.body, odom.to_pose_stamped()))
        self.odometry.publish(odom)

    async def handle_lidar(self, cloud: PointCloud2) -> None:
        self.deskewed_cloud.publish(cloud)
