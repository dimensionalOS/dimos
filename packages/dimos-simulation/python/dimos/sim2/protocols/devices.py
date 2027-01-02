# Copyright 2026-2027 Dimensional Inc.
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

"""Hardware, robot and world services discovered by the simulation."""

from typing import Protocol

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.devices import SimulatedRobot
from dimos.spec.utils import Spec


class HardwareSpec(Spec, Protocol):
    """Hardware that contributes a namespaced USD (served by its hardware file service) at a named mount."""

    # A module can have a namespace without being mounted; this tells them apart.
    def attached_to(self) -> str | None: ...


class SimulatedWorldSpec(Spec, Protocol):
    """What a simulated sensor or robot asks the world for: the one composed USD everything is in."""

    def get_world_usd(self) -> str: ...
    def snapshot(self) -> WorldState: ...


class SimulatedRobotSpec(HardwareSpec, Protocol):
    """Hardware the world moves: its body is an entity of the world, its joints the world's to drive."""

    def simulated_robot(self) -> SimulatedRobot: ...


class SimulatedSensorSpec(Spec, Protocol):
    """A sensor that loads the composed world itself: the world neither steps nor publishes until every one has loaded it and says it is ready."""

    def has_loaded_world(self) -> bool: ...
