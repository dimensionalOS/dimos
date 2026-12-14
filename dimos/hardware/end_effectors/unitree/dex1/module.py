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

"""Unitree DDS transport for the Dex1 hardware module."""

from typing import Any

from unitree_sdk2py.core.channel import (
    ChannelFactoryInitialize,
    ChannelPublisher,
    ChannelSubscriber,
)
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmd_, MotorCmds_, MotorStates_

from dimos.core.core import rpc
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Base


class Dex1(Dex1Base):
    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._publisher: ChannelPublisher | None = None
        self._subscriber: ChannelSubscriber | None = None

    def connect(self) -> None:
        if self._publisher is not None or self._subscriber is not None:
            raise RuntimeError("Dex1 transport is already connected")
        ChannelFactoryInitialize(self.config.domain_id, self.config.network_interface)
        prefix = f"rt/dex1/{self.config.side}"
        try:
            self._publisher = ChannelPublisher(f"{prefix}/cmd", MotorCmds_)
            self._publisher.Init()
            self._subscriber = ChannelSubscriber(f"{prefix}/state", MotorStates_)
            self._subscriber.Init(self._receive, 1)
        except Exception:
            self._close_channels()
            raise

    def _close_channels(self) -> None:
        subscriber, publisher = self._subscriber, self._publisher
        self._subscriber = self._publisher = None
        try:
            if subscriber is not None:
                subscriber.Close()
        finally:
            if publisher is not None:
                publisher.Close()

    def _receive(self, message: MotorStates_) -> None:
        if len(message.states) == 1:
            motor = message.states[0]
            self.receive_motor(float(motor.q), float(motor.dq), float(motor.tau_est))

    def _send(self, q: float, kp: float, kd: float) -> None:
        if self._publisher is None:
            if kp or kd:
                raise RuntimeError("Dex1 transport is not connected")
            return
        message = MotorCmds_(
            cmds=[MotorCmd_(mode=1, q=q, dq=0.0, tau=0.0, kp=kp, kd=kd, reserve=[0, 0, 0])]
        )
        if not self._publisher.Write(message):
            raise RuntimeError("Dex1 DDS command write failed")

    @rpc
    def stop(self) -> None:
        try:
            super().stop()
        finally:
            self._close_channels()
