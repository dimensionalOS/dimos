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

"""Common lifecycle of simulated sensors."""

from typing import Any

from reactivex.disposable import Disposable

from dimos.core.coordination.blueprints import Blueprint
from dimos.core.core import rpc
from dimos.core.stream import In
from dimos.hardware.hardware_module import HardwareModule, Mount
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.devices import on_mount
from dimos.sim2.projection import DeviceState
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.utils.usd_utils.lfs import pull_model_assets


class SimSensor(HardwareModule):
    """Hardware on a mount that reads the one simulated world."""

    # Only what reads the world needs one in its blueprint (a scene without viewer poses does not).
    world: SimulatedWorldSpec | None = None
    observations: In[WorldState]
    # Each message is the simulator starting a run, which numbers its packets again.
    epoch: In[Int32]

    @classmethod
    def attach(cls, mount: Mount, **kwargs: Any) -> Blueprint:
        """This sensor on ``mount``, as HardwareModule.attach puts it, still reaching the one simulated world."""
        return on_mount(cls.blueprint(**kwargs, attached_to=mount.name), mount)

    @rpc
    def start(self) -> None:
        # Before anything opens its stage, which opens every mesh layer it references.
        pull_model_assets(self.config.usd)
        super().start()

    @property
    def frame_id(self) -> str:
        """The sensor's frame: its USD's root link, under its namespace."""
        return self.tf_frames[self.config.usd.root_link]

    def mirror_world(self) -> DeviceState:
        if self.world is None:
            raise ValueError(
                f"{type(self).__name__} reads the world, so its blueprint needs a simulated world"
            )
        world = DeviceState()
        self.register_disposable(
            Disposable(world.subscribe(self.observations, self.world.snapshot))
        )
        self.register_disposable(Disposable(self.epoch.subscribe(lambda _: world.restart())))
        return world
