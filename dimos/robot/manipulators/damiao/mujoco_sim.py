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

"""The MuJoCo sim a Damiao robot runs in under ``--simulation``."""

from typing import ClassVar

from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule


class DamiaoMujocoSim(MujocoSimModule):
    """MujocoSimModule in a worker process of its own.

    Importing mujoco while another thread of the same process imports open3d
    (as the planner's start-up does) can deadlock that process.
    """

    dedicated_worker: ClassVar[bool] = True
