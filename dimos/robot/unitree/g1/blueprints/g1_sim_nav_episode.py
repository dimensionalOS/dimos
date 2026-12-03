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

"""One benchmark case driven against the G1 navigation stack in the simulated world."""

from __future__ import annotations

from dimos.core.coordination.blueprints import autoconnect
from dimos.navigation.bench.driver import EpisodeDriver
from dimos.robot.unitree.g1.blueprints.g1_sim_nav import g1_sim_nav
from dimos.simulation.g1_sim.world import SimG1World

g1_sim_nav_episode = autoconnect(
    g1_sim_nav, SimG1World.blueprint(wait_for_scene=True), EpisodeDriver.blueprint()
).global_config(n_workers=10)
