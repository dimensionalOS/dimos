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

"""RoboLab's DROID robot as a connection module, over the RoboLab bridge.

RoboLab runs the robot in Isaac Sim; its runner sends the joint state on ``state`` and
takes joint and gripper targets on ``cmd`` (see dimos.simulation.robolab.protocol). The
joints are RoboLab's seven Panda joints, then the Robotiq ``finger_joint`` in radians:
0 open, pi/4 closed.
"""

from __future__ import annotations

import threading
import time
from typing import Any

import numpy as np
from pydantic import model_validator
from reactivex.disposable import Disposable
from typing_extensions import Self
import zenoh

from dimos.control.connection.connection_module import (
    ConnectionConfig,
    ConnectionModule,
    Values,
)
from dimos.control.contract.convert import joint_state_to_values
from dimos.control.contract.keys import SEPARATOR, Interface
from dimos.control.contract.limits import movable_joints
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.droid.config import (
    DROID_ARM_JOINTS,
    DROID_GRIPPER_JOINT,
    droid_model,
)
from dimos.simulation.robolab.protocol import (
    ARM_DOF,
    DEFAULT_ENDPOINT,
    DEFAULT_PREFIX,
    GRIPPER_CLOSED_RAD,
    RobotState,
    open_session,
    pack_command,
    unpack,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# RoboLab starts Isaac and loads the task before its first state: minutes on a cold cache.
_FIRST_STATE_TIMEOUT_S = 600.0


class RoboLabConnectionConfig(ConnectionConfig):
    """Where RoboLab's runner is, and the robot it simulates.

    Attributes:
        address: The runner's zenoh endpoint, e.g. "tcp/127.0.0.1:7448".
        prefix: The key prefix the runner's messages are under.
        source: The robot's name, in front of each joint's name, e.g. "arm"
            gives "arm/panda_joint1".
        deadman_timeout_s: Longer than a real arm's: Isaac can hold the machine
            for a while, and a halt here only aims the arm at where it is.
    """

    address: str = DEFAULT_ENDPOINT
    prefix: str = DEFAULT_PREFIX
    source: str = "arm"
    joint_commands: dict[str, tuple[Interface, ...]] = {}
    deadman_timeout_s: float = 1.0

    @model_validator(mode="after")
    def _droid_joints(self) -> Self:
        if self.model is None:
            self.model = droid_model()
        if not self.joint_commands:
            # Every joint, finger_joint included, takes positions only.
            self.joint_commands = {
                joint.name: (Interface.POSITION,) for joint in movable_joints(self.model)
            }
        return self


class RoboLabConnection(ConnectionModule):
    """RoboLab's DROID robot, driven through the runner at ``config.address``.

    Joint targets come in on ``position_command``: the seven Panda joints in rad
    and ``finger_joint`` in rad, 0 open and pi/4 closed. A joint left out keeps
    its last target, and a target RoboLab already has is not sent again: it steps
    toward the latest one at 15 Hz. ``joint_state`` goes out once for each state
    the runner sends: every sim step, and every 0.2 s while it waits for a new
    target; then once more, at rest, when the episode ends. A halt holds the arm
    where it is measured.
    """

    config: RoboLabConnectionConfig

    position_command: In[JointState]
    joint_state: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        prefix = f"{self.config.source}{SEPARATOR}"
        self._arm = [f"{prefix}{name}" for name in DROID_ARM_JOINTS]
        self._gripper = f"{prefix}{DROID_GRIPPER_JOINT}"
        self._session: zenoh.Session | None = None
        self._cmd_pub: Any = None
        # Guards the latest state and the velocity worked out from it.
        self._state_lock = threading.Lock()
        self._first_state = threading.Event()
        self._state: RobotState | None = None
        self._velocity = np.zeros(ARM_DOF)
        self._seq = 0
        # The targets RoboLab was last sent: the arm's, then finger_joint's, in rad.
        self._sent: list[float] | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(
            Disposable(
                self.position_command.subscribe(
                    lambda msg: self.command(joint_state_to_values(msg, (Interface.POSITION,)))
                )
            )
        )

    @rpc
    def stop(self) -> None:
        super().stop()
        self._close()

    def connect(self) -> None:
        endpoint, prefix = self.config.address, self.config.prefix
        session = open_session(endpoint, timeout_s=_FIRST_STATE_TIMEOUT_S)
        if session is None:
            raise ConnectionError(f"RoboLab's runner never answered at {endpoint}")
        self._session = session
        session.declare_subscriber(f"{prefix}/state", self._on_state)
        session.declare_subscriber(f"{prefix}/status", self._on_status)
        self._cmd_pub = session.declare_publisher(f"{prefix}/cmd")
        if not self._first_state.wait(_FIRST_STATE_TIMEOUT_S):
            self._close()
            raise ConnectionError(f"RoboLab sent no state on {prefix}/state at {endpoint}")
        logger.info("RoboLabConnection connected", endpoint=endpoint, prefix=prefix)

    def write(self, values: Values) -> None:
        # A joint left out keeps its last target; before the first, where it is measured.
        last = self._sent if self._sent is not None else self._measured()
        self._send(
            [
                values.get(f"{joint}/{Interface.POSITION}", old)
                for joint, old in zip(self._arm, last[:ARM_DOF], strict=True)
            ],
            values.get(f"{self._gripper}/{Interface.POSITION}", last[ARM_DOF]),
        )

    def halt(self) -> None:
        if self._cmd_pub is None:
            return
        # The gripper keeps its last target, so it does not let go of what it holds.
        gripper = self._sent[ARM_DOF] if self._sent is not None else 0.0
        self._send(self._measured()[:ARM_DOF], gripper)

    def _measured(self) -> list[float]:
        """Where the arm is measured (rad), then finger_joint open."""
        with self._state_lock:
            state = self._state
        if state is None:
            raise ConnectionError("RoboLab has sent no state yet")
        return [*state.q.tolist(), 0.0]

    def _send(self, arm: list[float], gripper: float) -> None:
        """Send RoboLab the arm's targets and finger_joint's (rad), unless it has them."""
        if self._cmd_pub is None:
            raise ConnectionError("not connected to RoboLab's runner")
        target = [*arm, gripper]
        if self._sent is not None and np.allclose(target, self._sent, atol=1e-6):
            return
        self._seq += 1
        # RoboLab takes the gripper as 0 open .. 1 closed.
        closed = min(1.0, max(0.0, gripper / GRIPPER_CLOSED_RAD))
        self._cmd_pub.put(pack_command(self._seq, arm, closed))
        self._sent = target

    def _on_state(self, sample: zenoh.Sample) -> None:
        try:
            state = RobotState.decode(unpack(sample))
            with self._state_lock:
                previous = self._state
                if previous is not None and state.sim_time > previous.sim_time:
                    self._velocity = (state.q - previous.q) / (state.sim_time - previous.sim_time)
                elif previous is not None and state.paused:
                    self._velocity = np.zeros(ARM_DOF)
                self._state = state
                velocity = self._velocity.tolist()
            self._first_state.set()
            self._publish(state, velocity)
        except Exception as error:
            self._report(f"reading failed: {type(error).__name__}: {error}")

    def _on_status(self, sample: zenoh.Sample) -> None:
        """When the episode ends the sim stops, and so does the arm: say so once,
        because no state follows to replace the last speed."""
        try:
            if unpack(sample).get("event") != "episode_end":
                return
            with self._state_lock:
                state = self._state
                self._velocity = np.zeros(ARM_DOF)
            if state is not None:
                self._publish(state, [0.0] * ARM_DOF)
        except Exception as error:
            self._report(f"status failed: {type(error).__name__}: {error}")

    def _publish(self, state: RobotState, velocity: list[float]) -> None:
        self.joint_state.publish(
            JointState(
                ts=time.time(),
                name=[*self._arm, self._gripper],
                # RoboLab measures the gripper 0 open .. 1 closed.
                position=[*state.q.tolist(), state.gripper * GRIPPER_CLOSED_RAD],
                velocity=[*velocity, 0.0],
            )
        )

    def _close(self) -> None:
        session, self._session = self._session, None
        self._cmd_pub = None
        if session is not None:
            session.close()
