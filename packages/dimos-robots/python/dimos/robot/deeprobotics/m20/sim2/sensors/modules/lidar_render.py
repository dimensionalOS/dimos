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

"""The M20's lidar renderer: sim2's LidarRenderModule casting both Airy twins' sweeps on one copy of the scene, on the GPU where this machine has one with ray queries, else on Embree."""

from typing import Literal

from dimos.sim2.sensors.lidar.modules.render_module import LidarRenderConfig, LidarRenderModule


class M20LidarRenderConfig(LidarRenderConfig):
    # The Airys need a native ray scene: auto picks the GPU, then Embree, then MuJoCo.
    lidar_backend: Literal["auto", "mujoco", "embree", "gpu"] = "auto"
    # The scene AicLoop serves by default builds only colliders, with no optical surfaces to cast on instead.
    collider_cast: bool = True


class M20LidarRenderModule(LidarRenderModule):
    """Every Airy twin's sweeps (``lidars``: their instance names), cast on one scene and published on each twin's own ``lidar``."""

    config: M20LidarRenderConfig
