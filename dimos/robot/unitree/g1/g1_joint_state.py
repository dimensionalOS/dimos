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

"""The G1's measured joint angles, read off rt/lowstate. It only reads, so it runs beside any controller."""

from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Any

from pydantic import Field

if TYPE_CHECKING:
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def joint_state(low_state: LowState_, ts: float) -> JointState:
    """The motor angles under G1_JOINT_NAMES, which are in motor order."""
    return JointState(
        ts=ts,
        name=G1_JOINT_NAMES,
        position=[float(low_state.motor_state[i].q) for i in range(len(G1_JOINT_NAMES))],
    )


class G1JointStateConfig(ModuleConfig):
    network_interface: str = "eth0"
    publish_hz: float = Field(default=50.0, gt=0.0)


class G1JointState(Module):
    """Publishes the joint angles the G1 reports as the joint state."""

    config: G1JointStateConfig
    # The Unitree DDS channel factory is one per process, and the locomotion module opens its own.
    dedicated_worker = True

    coordinator_joint_state: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._subscriber: ChannelSubscriber | None = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    @rpc
    def start(self) -> None:
        super().start()
        # Lazy SDK imports - file must import cleanly outside the [unitree-dds] extra.
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

        ChannelFactoryInitialize(0, self.config.network_interface)
        self._subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        # No callback: rt/lowstate arrives at 500 Hz, and the loop reads the newest sample at its own rate.
        self._subscriber.Init(None, 0)
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._publish, name="g1-joint-state", daemon=True)
        self._thread.start()

    def _publish(self) -> None:
        assert self._subscriber is not None
        period = 1.0 / self.config.publish_hz
        received = False
        while not self._stop_event.is_set():
            low_state = self._subscriber.Read(period)
            if low_state is not None:
                self.coordinator_joint_state.publish(joint_state(low_state, time.time()))
                if not received:
                    received = True
                    logger.info("First LowState received, the G1's joint state is live")
            self._stop_event.wait(period)

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
            self._thread = None
        if self._subscriber is not None:
            self._subscriber.Close()
            self._subscriber = None
        super().stop()
