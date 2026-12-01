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

import json
from unittest.mock import MagicMock

from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.unitree.g1.connection import G1Connection, LocoState


class FakeLocoClient:
    """Takes every FSM request at once, like a robot that never lags."""

    def __init__(self, state: LocoState) -> None:
        self.state = int(state)
        self.SetVelocity = MagicMock(return_value=0)

    def SetFsmId(self, fsm_id: int) -> int:
        self.state = fsm_id
        return 0

    def _Call(self, api_id: int, parameter: str) -> tuple[int, str]:
        return 0, json.dumps({"data": self.state})


def test_gantry_start_then_velocity_expires_on_the_robot() -> None:
    conn = G1Connection(command_ttl_s=0.3, state_poll_hz=100.0)
    loco = FakeLocoClient(LocoState.ZERO_TORQUE)
    conn._loco = loco
    conn.loco_state = MagicMock()
    forward = Twist(linear=Vector3(0.4, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.1))
    try:
        assert not conn.walk()
        assert conn.damp()
        conn._on_cmd_vel(forward)
        assert conn.ready()
        conn._on_cmd_vel(forward)
        assert all(c.args[:3] == (0.0, 0.0, 0.0) for c in loco.SetVelocity.call_args_list)
        loco.SetVelocity.reset_mock()

        assert conn.walk()
        conn._on_cmd_vel(forward)
        loco.SetVelocity.assert_called_once_with(0.4, 0.0, 0.1, 0.3)
        assert conn.get_state() == "WALKING"
    finally:
        conn.stop()
