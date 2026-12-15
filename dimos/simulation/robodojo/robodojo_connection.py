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

"""RoboDojo's two ARX X5 arms as a connection module, over the RoboDojo bridge.

RoboDojo runs the arms in Isaac Sim; its runner sends the joint state on ``state`` and
takes joint and gripper targets on ``cmd`` (see dimos.simulation.robodojo.protocol). The
joints are each arm's six joints in rad, the left arm's first, then one joint for each
gripper: 0 closed, 1 open.
"""

from __future__ import annotations

from collections import deque
import threading
import time
from typing import Any

import numpy as np
from pydantic import Field, model_validator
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
from dimos.robot.manipulators.arx_x5.config import (
    DUAL_X5_ARM_JOINTS,
    DUAL_X5_GRIPPER_JOINTS,
    dual_x5_control_model,
)
from dimos.simulation.robodojo.protocol import (
    ARM_DOF,
    CONTROL_STEP_S,
    DEFAULT_ENDPOINT,
    DEFAULT_PREFIX,
    RobotState,
    open_session,
    pack_command,
    unpack,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_ARMS_DOF = 2 * ARM_DOF
# RoboDojo starts Isaac and loads the task before its first state: minutes on a cold cache.
_FIRST_STATE_TIMEOUT_S = 900.0
# A target sent on one state drives the step after next: RoboDojo has by then taken its
# target for the step it is about to run.
_LOOKAHEAD_STEPS = 2
# Targets further apart than this on the wall clock were not one motion: the pause
# between them is not played back.
_MAX_TARGET_GAP_S = 0.1


class RoboDojoConnectionConfig(ConnectionConfig):
    """Where RoboDojo's runner is, and the robot it simulates.

    Attributes:
        address: The runner's zenoh endpoint, e.g. "tcp/127.0.0.1:7449".
        prefix: The key prefix the runner's messages are under.
        source: The robot's name, in front of each joint's name, e.g. "arm"
            gives "arm/left_joint1".
        deadman_timeout_s: Longer than a real arm's: Isaac can hold the machine
            for a while, and a halt here only aims the arms at where they are.
        playback_speed: How fast targets play back on RoboDojo's clock: 1.0 moves
            the arms as fast in sim time as the targets came in on the wall clock.
            None sends each target at once, so a sim slower than the wall clock
            squeezes a motion into fewer steps and the arms move faster than planned.
    """

    address: str = DEFAULT_ENDPOINT
    prefix: str = DEFAULT_PREFIX
    source: str = "arm"
    joint_commands: dict[str, tuple[Interface, ...]] = {}
    deadman_timeout_s: float = 1.0
    playback_speed: float | None = Field(default=1.0, gt=0.0)

    @model_validator(mode="after")
    def _dual_x5_joints(self) -> Self:
        if self.model is None:
            self.model = dual_x5_control_model()
        if not self.joint_commands:
            # Every joint, the grippers included, takes positions only.
            self.joint_commands = {
                joint.name: (Interface.POSITION,) for joint in movable_joints(self.model)
            }
        return self


class RoboDojoConnection(ConnectionModule):
    """RoboDojo's two ARX X5 arms, driven through the runner at ``config.address``.

    Joint targets come in on ``position_command``: each arm's six joints in rad and
    one joint for each gripper, 0 closed and 1 open. A joint left out keeps its last
    target, and a target RoboDojo already has is not sent again. RoboDojo takes one
    target for each 1/25 s of its own clock, which runs slower than the wall clock;
    so the targets of one motion wait here and go out on RoboDojo's clock
    (``config.playback_speed``), and the arms follow the motion at the speed it was
    planned at. ``joint_state`` goes out once for each state the runner sends: every
    control step, and every 0.2 s while it waits for a new target; then once more, at
    rest, when the episode ends. The grippers read as they were last told: RoboDojo
    does not give a policy the measured fingers. A halt holds the arms where they
    are measured.
    """

    config: RoboDojoConnectionConfig

    position_command: In[JointState]
    joint_state: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        prefix = f"{self.config.source}{SEPARATOR}"
        self._arms = [f"{prefix}{name}" for name in DUAL_X5_ARM_JOINTS]
        self._grippers = [f"{prefix}{name}" for name in DUAL_X5_GRIPPER_JOINTS]
        self._session: zenoh.Session | None = None
        self._cmd_pub: Any = None
        # Guards the latest state and the velocity worked out from it.
        self._state_lock = threading.Lock()
        self._first_state = threading.Event()
        self._state: RobotState | None = None
        self._velocity = np.zeros(_ARMS_DOF)
        self._seq = 0
        # The targets RoboDojo was last sent: both arms' (rad), then both grippers'.
        self._sent: list[float] | None = None
        # Targets go out from the command thread and from the state thread.
        self._send_lock = threading.Lock()
        # Guards the playback: targets still to send, each with its time in the motion (s).
        self._playback_lock = threading.Lock()
        self._pending: deque[tuple[float, list[float]]] = deque()
        # The newest target asked for, sent or still pending.
        self._asked: list[float] | None = None
        self._asked_wall = 0.0
        self._asked_motion_s = 0.0
        # RoboDojo's time (s) at which the motion's time 0 plays, and its step (s).
        self._motion_sim_start = 0.0
        self._sim_step = CONTROL_STEP_S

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
        logger.info(
            "Waiting for RoboDojo: Isaac takes minutes to start on a cold cache",
            endpoint=endpoint,
            timeout_s=_FIRST_STATE_TIMEOUT_S,
        )
        session = open_session(endpoint, timeout_s=_FIRST_STATE_TIMEOUT_S)
        if session is None:
            raise ConnectionError(f"RoboDojo's runner never answered at {endpoint}")
        self._session = session
        session.declare_subscriber(f"{prefix}/state", self._on_state)
        session.declare_subscriber(f"{prefix}/status", self._on_status)
        self._cmd_pub = session.declare_publisher(f"{prefix}/cmd")
        if not self._first_state.wait(_FIRST_STATE_TIMEOUT_S):
            self._close()
            raise ConnectionError(f"RoboDojo sent no state on {prefix}/state at {endpoint}")
        logger.info("RoboDojoConnection connected", endpoint=endpoint, prefix=prefix)

    def write(self, values: Values) -> None:
        if self._cmd_pub is None:
            raise ConnectionError("not connected to RoboDojo's runner")
        now = time.monotonic()
        with self._playback_lock:
            # A joint left out keeps its last target; before the first, where it is measured.
            asked = self._asked
            last = asked if asked is not None else self._measured()
            target = [
                values.get(f"{joint}/{Interface.POSITION}", old)
                for joint, old in zip([*self._arms, *self._grippers], last, strict=True)
            ]
            if asked is not None and np.allclose(target, asked, atol=1e-6):
                return
            self._asked = target
            gap = now - self._asked_wall
            self._asked_wall = now
            starts_motion = self.config.playback_speed is None or (
                not self._pending and gap > _MAX_TARGET_GAP_S
            )
            if starts_motion:
                with self._state_lock:
                    state = self._state
                self._motion_sim_start = state.sim_time if state is not None else 0.0
                self._asked_motion_s = 0.0
            else:
                # One more target of the motion under way: it waits for its time.
                self._asked_motion_s += min(gap, _MAX_TARGET_GAP_S)
                self._pending.append((self._asked_motion_s, target))
                return
            # Sent with the lock held: targets reach RoboDojo in the order they were asked.
            self._send(target)

    def halt(self) -> None:
        if self._cmd_pub is None:
            return
        with self._playback_lock:
            # The grippers keep their last target, so they do not let go of what they hold.
            measured = self._measured()
            grippers = self._asked[_ARMS_DOF:] if self._asked is not None else measured[_ARMS_DOF:]
            target = [*measured[:_ARMS_DOF], *grippers]
            self._pending.clear()
            self._asked = target
            self._send(target)

    def _play(self, state: RobotState) -> None:
        """Send the pending target whose time has come on RoboDojo's clock, if any."""
        speed = self.config.playback_speed
        if speed is None:
            return
        lookahead = _LOOKAHEAD_STEPS * self._sim_step
        target: list[float] | None = None
        with self._playback_lock:
            if not self._pending:
                return
            if state.paused:
                # RoboDojo is at the last target it got and waits: go on with the next.
                motion_s, target = self._pending.popleft()
                self._motion_sim_start = state.sim_time + lookahead - motion_s / speed
            else:
                played = speed * (state.sim_time - self._motion_sim_start + lookahead)
                while self._pending and self._pending[0][0] <= played:
                    _, target = self._pending.popleft()
            if target is not None:
                self._send(target)

    def _measured(self) -> list[float]:
        """Where the arms are measured (rad), then each gripper as it was last told."""
        with self._state_lock:
            state = self._state
        if state is None:
            raise ConnectionError("RoboDojo has sent no state yet")
        return [*state.q.tolist(), *state.grippers]

    def _send(self, target: list[float]) -> None:
        """Send RoboDojo both arms' targets (rad), then both grippers', unless it has them."""
        publisher = self._cmd_pub
        if publisher is None:
            return
        with self._send_lock:
            if self._sent is not None and np.allclose(target, self._sent, atol=1e-6):
                return
            self._seq += 1
            grippers = [min(1.0, max(0.0, opening)) for opening in target[_ARMS_DOF:]]
            publisher.put(
                pack_command(self._seq, [target[:ARM_DOF], target[ARM_DOF:_ARMS_DOF]], grippers)
            )
            self._sent = target

    def _on_state(self, sample: zenoh.Sample) -> None:
        try:
            state = RobotState.decode(unpack(sample))
            with self._state_lock:
                previous = self._state
                if previous is not None and state.sim_time > previous.sim_time:
                    elapsed = state.sim_time - previous.sim_time
                    self._velocity = (state.q - previous.q) / elapsed
                    # A lost state would look like one long step.
                    self._sim_step = min(elapsed, 2 * CONTROL_STEP_S)
                elif previous is not None and state.paused:
                    self._velocity = np.zeros(_ARMS_DOF)
                self._state = state
                velocity = self._velocity.tolist()
            self._first_state.set()
            self._play(state)
            self._publish(state, velocity)
        except Exception as error:
            self._report(f"reading failed: {type(error).__name__}: {error}")

    def _on_status(self, sample: zenoh.Sample) -> None:
        """When the episode ends the sim stops, and so do the arms: say so once,
        because no state follows to replace the last speed."""
        try:
            if unpack(sample).get("event") != "episode_end":
                return
            with self._state_lock:
                state = self._state
                self._velocity = np.zeros(_ARMS_DOF)
            if state is not None:
                self._publish(state, [0.0] * _ARMS_DOF)
        except Exception as error:
            self._report(f"status failed: {type(error).__name__}: {error}")

    def _publish(self, state: RobotState, velocity: list[float]) -> None:
        self.joint_state.publish(
            JointState(
                ts=time.time(),
                name=[*self._arms, *self._grippers],
                position=[*state.q.tolist(), *state.grippers],
                velocity=[*velocity, 0.0, 0.0],
            )
        )

    def _close(self) -> None:
        session, self._session = self._session, None
        self._cmd_pub = None
        if session is not None:
            session.close()
