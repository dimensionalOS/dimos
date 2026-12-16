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

"""MuJoCo contact settings for the Sim2 G1 Hiking configuration."""

import mujoco

from dimos.sim2.physics.mujoco import MujocoBackend


class HikingMujocoBackend(MujocoBackend):
    def reset(self) -> None:
        # MuJoCo's soft pyramidal contacts let the soles creep under load.
        # Apply the profile before the initial forward pass and on every reset.
        # Keep the authored ground friction, contact geometry and forces.
        self.model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        self.model.opt.impratio = 25.0
        super().reset()
