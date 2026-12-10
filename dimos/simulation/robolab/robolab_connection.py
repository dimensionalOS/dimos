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
# RoboLab steps at 15 Hz; used until two states give the step it really takes.
_SIM_STEP_S = 1.0 / 15.0
# A target sent on one state drives the step after next: RoboLab has by then taken its
# target for the step it is about to run.
_LOOKAHEAD_STEPS = 2
# RoboLab waits for dimos only once every arm joint is this close (rad) to its target.
_ARRIVED_RAD = 0.01
# A held arm is held again only if the last hold brought it this much nearer its target.
_RELIEVED = 0.7
# Targets further apart than this on the wall clock were not one motion: the pause
# between them is not played back.
_MAX_TARGET_GAP_S = 0.1


class RoboLabConnectionConfig(ConnectionConfig):
    """Where RoboLab's runner is, and the robot it simulates.

    Attributes:
        address: The runner's zenoh endpoint, e.g. "tcp/127.0.0.1:7448".
        prefix: The key prefix the runner's messages are under.
        source: The robot's name, in front of each joint's name, e.g. "arm"
            gives "arm/panda_joint1".
        deadman_timeout_s: Longer than a real arm's: Isaac can hold the machine
            for a while, and a halt here only aims the arm at where it is.
        playback_speed: How fast targets play back on RoboLab's clock: 1.0 moves
            the arm as fast in sim time as the targets came in on the wall clock.
            None sends each target at once, so a sim slower than the wall clock
            squeezes a motion into fewer steps and the arm moves faster than planned.
        stall_steps: An arm that has not reached its target and has moved less than
            ``stall_travel`` (rad) in this many sim steps is stopped by something,
            or sags short of the target: RoboLab would step on and on, and the
            episode's time would run out while dimos decides what to do. The arm
            is then held where it is, so RoboLab waits. None never holds it.
    """

    address: str = DEFAULT_ENDPOINT
    prefix: str = DEFAULT_PREFIX
    source: str = "arm"
    joint_commands: dict[str, tuple[Interface, ...]] = {}
    deadman_timeout_s: float = 1.0
    playback_speed: float | None = Field(default=1.0, gt=0.0)
    stall_steps: int | None = Field(default=10, ge=2)
    stall_travel: float = Field(default=0.005, gt=0.0)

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
    and ``finger_joint`` in rad, 0 open and pi/4 closed. RoboLab's gripper action
    is open or closed only: a ``finger_joint`` target past half way closes it, any
    other opens it, and the measured joint still reads where the fingers are. A
    joint left out keeps its last target, and a target RoboLab already has is not
    sent again. RoboLab
    steps toward the latest target it has at 15 Hz of its own clock, which runs
    slower than the wall clock; so the targets of one motion wait here and go out
    on RoboLab's clock (``config.playback_speed``), and the arm follows the motion
    at the speed it was planned at. ``joint_state`` goes out once for each state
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
        # Targets go out from the command thread and from the state thread.
        self._send_lock = threading.Lock()
        # Guards the playback: targets still to send, each with its time in the motion (s).
        self._playback_lock = threading.Lock()
        self._pending: deque[tuple[float, list[float]]] = deque()
        # The newest target asked for, sent or still pending.
        self._asked: list[float] | None = None
        self._asked_wall = 0.0
        self._asked_motion_s = 0.0
        # The arm joints' last readings, one for a sim step, to see a stall in.
        self._recent: deque[np.ndarray] = deque(maxlen=(self.config.stall_steps or 1) + 1)
        # While the arm is held after a stall: the arm target that was asked for, and
        # where the arm is held instead.
        self._hold: tuple[list[float], list[float]] | None = None
        # How far short of its target (rad) the arm was when it was last held.
        self._hold_short = 0.0
        # RoboLab's time (s) at which the motion's time 0 plays, and its step (s).
        self._motion_sim_start = 0.0
        self._sim_step = _SIM_STEP_S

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
        if self._cmd_pub is None:
            raise ConnectionError("not connected to RoboLab's runner")
        now = time.monotonic()
        with self._playback_lock:
            # A joint left out keeps its last target; before the first, where it is measured.
            asked = self._asked
            last = asked if asked is not None else self._measured()
            target = [
                *(
                    values.get(f"{joint}/{Interface.POSITION}", old)
                    for joint, old in zip(self._arm, last[:ARM_DOF], strict=True)
                ),
                values.get(f"{self._gripper}/{Interface.POSITION}", last[ARM_DOF]),
            ]
            hold = self._hold
            if hold is not None:
                if np.allclose(target[:ARM_DOF], hold[0], atol=1e-6):
                    # Still the target the arm could not reach: it stays held.
                    target = [*hold[1], target[ARM_DOF]]
                elif not np.allclose(target[:ARM_DOF], hold[1], atol=1e-6):
                    self._hold = None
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
            # Sent with the lock held: targets reach RoboLab in the order they were asked.
            self._send(target)

    def halt(self) -> None:
        if self._cmd_pub is None:
            return
        with self._playback_lock:
            # The gripper keeps its last target, so it does not let go of what it holds.
            gripper = self._asked[ARM_DOF] if self._asked is not None else 0.0
            target = [*self._measured()[:ARM_DOF], gripper]
            self._pending.clear()
            self._hold = None
            self._asked = target
            self._send(target)

    def _hold_if_stalled(self, state: RobotState) -> None:
        """Hold the arm where it is once it has stopped short of its target."""
        if self.config.stall_steps is None:
            return
        if state.paused:
            self._recent.clear()
            return
        self._recent.append(state.q)
        with self._playback_lock:
            asked = self._asked
            if self._pending or asked is None or len(self._recent) < (self._recent.maxlen or 0):
                return
            travel = float(np.max(np.abs(state.q - self._recent[0])))
            short = float(np.max(np.abs(state.q - np.asarray(asked[:ARM_DOF]))))
            if travel >= self.config.stall_travel or short < _ARRIVED_RAD:
                return
            held = state.q.tolist()
            if self._hold is None:
                self._hold = (asked[:ARM_DOF], held)
            elif short > _RELIEVED * self._hold_short:
                # As far short of where it is held as it was before the hold: a load
                # it carries bends it, nothing is in its way. Each further hold would
                # let it sink that much more.
                return
            else:
                self._hold = (self._hold[0], held)
            self._hold_short = short
            target = [*held, asked[ARM_DOF]]
            self._asked = target
            self._recent.clear()
            self._send(target)
        logger.info(
            "RoboLabConnection: the arm stopped short of its target, holding it", short=short
        )

    def _play(self, state: RobotState) -> None:
        """Send the pending target whose time has come on RoboLab's clock, if any."""
        speed = self.config.playback_speed
        if speed is None:
            return
        lookahead = _LOOKAHEAD_STEPS * self._sim_step
        target: list[float] | None = None
        with self._playback_lock:
            if not self._pending:
                return
            if state.paused:
                # RoboLab is at the last target it got and waits: go on with the next.
                motion_s, target = self._pending.popleft()
                self._motion_sim_start = state.sim_time + lookahead - motion_s / speed
            else:
                played = speed * (state.sim_time - self._motion_sim_start + lookahead)
                while self._pending and self._pending[0][0] <= played:
                    _, target = self._pending.popleft()
            if target is not None:
                self._send(target)

    def _measured(self) -> list[float]:
        """Where the arm is measured (rad), then finger_joint open."""
        with self._state_lock:
            state = self._state
        if state is None:
            raise ConnectionError("RoboLab has sent no state yet")
        return [*state.q.tolist(), 0.0]

    def _send(self, target: list[float]) -> None:
        """Send RoboLab the arm's targets, then finger_joint's (rad), unless it has them."""
        publisher = self._cmd_pub
        if publisher is None:
            return
        with self._send_lock:
            if self._sent is not None and np.allclose(target, self._sent, atol=1e-6):
                return
            self._seq += 1
            # RoboLab takes the gripper as 0 open .. 1 closed.
            closed = min(1.0, max(0.0, target[ARM_DOF] / GRIPPER_CLOSED_RAD))
            publisher.put(pack_command(self._seq, target[:ARM_DOF], closed))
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
                    self._sim_step = min(elapsed, 2 * _SIM_STEP_S)
                elif previous is not None and state.paused:
                    self._velocity = np.zeros(ARM_DOF)
                self._state = state
                velocity = self._velocity.tolist()
            self._first_state.set()
            self._play(state)
            self._hold_if_stalled(state)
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
