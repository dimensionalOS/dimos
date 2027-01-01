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

"""Scene hardware: a room and the spawn points hardware mounts on."""

from collections.abc import Mapping
from functools import cached_property

from pydantic import model_validator

from dimos.hardware.hardware_module import HardwareModuleConfig
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.sim2.modules.sensor import SimSensor
from dimos.sim2.scene import scene_spawn_points


class SimSceneConfig(HardwareModuleConfig):
    """A scene's mounts have no reading to ride on: they go out on tf at static_tf_rate_hz."""

    @model_validator(mode="after")
    def _check_spawn_points(self) -> "SimSceneConfig":
        # Refuses a scene with no spawn points, or one whose spawn point has no volume.
        scene_spawn_points(self.usd.usd, self.usd.asset_root)
        return self


class SimScene(SimSensor):
    """Static hardware: a room whose spawn points are where robots, sensors and objects start. Its tf goes out stamped with wall time."""

    config: SimSceneConfig

    @classmethod
    def hardware_edge_ids(
        cls, config: HardwareModuleConfig, frames: Mapping[str, str], namespace: str
    ) -> set[tuple[str, str]]:
        """Only the edges from the room's root to each mount: a real room publishes no furniture, and the world USD places it."""
        edges = super().hardware_edge_ids(config, frames, namespace)
        parent_of = {child: parent for parent, child in edges}
        needed: set[str] = set()
        for mount in cls.mounts:
            frame = frames[mount]
            while frame in parent_of and frame not in needed:
                needed.add(frame)
                frame = parent_of[frame]
        return {edge for edge in edges if edge[1] in needed}

    @cached_property
    def _static_edges(self) -> list[Transform]:
        """The edges hardware_edge_ids declares, so tf carries exactly what the blueprint's tf check is told."""
        declared = self.tf_edge_ids
        return [t for t in super()._static_edges if (t.frame_id, t.child_frame_id) in declared]
