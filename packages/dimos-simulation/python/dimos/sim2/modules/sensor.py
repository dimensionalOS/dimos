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

"""Common lifecycle and acquisition timing for simulated sensors."""

from pathlib import Path
import time
from typing import Any

from reactivex.disposable import Disposable

from dimos.core.coordination.blueprints import Blueprint
from dimos.core.core import rpc
from dimos.core.stream import In
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mount
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.sim2.devices import on_mount
from dimos.sim2.projection import DeviceState
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.sim2.scene import layer_file
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.lfs import pull_model_assets

logger = setup_logger()


class SimSensorConfig(HardwareModuleConfig):
    # Seconds a reading's stamp (the world time it read) may be behind the graph clock and still go out; None is one sample period.
    stamp_tolerance: float | None = None


class SimSensor(HardwareModule):
    """Stamp readings at acquisition and drop stale samples in the selected clock."""

    world: SimulatedWorldSpec
    observations: In[WorldState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # The streams whose last reading was too far behind the graph clock, warned about once until one is not.
        self._late: set[str] = set()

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

    def publish_moving_tf(self, ts: float) -> None:
        """Publish its USD's moving edges (at zero: a sensor drives no joint) stamped ``ts``, so a sensor USD with a joint keeps it on tf."""
        transforms = self.moving_transforms(ts=ts)
        if transforms:
            self.tf.publish(TFMessage(*transforms))

    def on_time(self, stream: str, stamp: float, period: float, tolerance: float | None) -> bool:
        """Drop stale readings in their own time domain. A tick may arrive after a frame."""
        off = max(0.0, self.time() - stamp) if self.clock.simulated else time.time() - stamp
        if abs(off) <= (period if tolerance is None else tolerance):
            self._late.discard(stream)
            return True
        if stream not in self._late:
            self._late.add(stream)
            logger.warning(
                f"{self.frame_id} {stream}: the world is {off:.3f} s behind the graph clock, so its readings are dropped until it is back"
            )
        return False

    def mirror_world(self) -> DeviceState:
        world = DeviceState(use_sim_time=self.clock.simulated)
        self.register_disposable(
            Disposable(world.subscribe(self.observations, self.world.snapshot))
        )
        return world

    def world_layer(self) -> Path:
        """The composed world, as a layer file a view can open."""
        return layer_file(self.world.get_world_usd(), "world")
