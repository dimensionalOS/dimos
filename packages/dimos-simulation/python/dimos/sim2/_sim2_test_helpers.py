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

"""Test-only reads of a DeviceState, and the small scene file tests load."""

from pathlib import Path

from dimos.sim2.projection import DeviceState, Entity

TOY = Path(__file__).parent / "assets" / "toy.usda"


def device_entity(world: DeviceState, path: str) -> Entity | None:
    with world.lock:
        return world.entities.get(world.ids.get(path, -1))
