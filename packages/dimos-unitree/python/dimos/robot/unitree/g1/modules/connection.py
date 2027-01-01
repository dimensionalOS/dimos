# Copyright 2026-2027 Dimensional Inc.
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

"""The G1 under Unitree's own locomotion controller, over DDS."""

from __future__ import annotations

from enum import IntEnum
from importlib.util import find_spec
import json
import math
import threading
import time
from typing import TYPE_CHECKING, Any, NamedTuple

from pydantic import Field
from reactivex.disposable import Disposable

if TYPE_CHECKING:
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.connection.connection_module import (
    ConnectionConfig,
    ConnectionModule,
    Values,
)
from dimos.control.contract.convert import joint_state_to_values
from dimos.control.contract.keys import Interface
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_COMMAND_TTL_S = 0.3
# The controller ignores a mode request that arrives mid-transition, so it is sent again.
_FSM_RESEND_S = 1.0

G1_BASE_JOINTS: tuple[str, str, str] = ("g1/base_forward", "g1/base_lateral", "g1/base_turn")
# The fastest body speeds a command may ask for, in m/s, m/s and rad/s.
_TOP_SPEEDS = (1.92, 1.28, 4.0)
G1_BASE_MODEL = RobotModel.from_root_link("base_link", name="g1").with_added_joints(
    *(
        JointDescription(
            name=name,
            type="continuous" if index == 2 else "prismatic",
            parent_link="base_link",
            child_link=f"g1_body_control_{index}",
            axis=axis,
            velocity=speed,
        )
        for index, (name, axis, speed) in enumerate(
            zip(
                G1_BASE_JOINTS,
                ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
                _TOP_SPEEDS,
                strict=True,
            )
        )
    )
)
G1_BASE_JOINT_COMMANDS: dict[str, tuple[Interface, ...]] = {
    name: (Interface.VELOCITY,) for name in G1_BASE_JOINTS
}


class LocoState(IntEnum):
    """The locomotion controller's FSM ids the gantry start passes through."""

    ZERO_TORQUE = 0
    DAMP = 1
    LOCKED_STAND = 4
    WALKING = 200


class G1ConnectionConfig(ConnectionConfig):
    source: str = "g1"
    model: RobotModel | None = G1_BASE_MODEL
    joint_commands: dict[str, tuple[Interface, ...]] = G1_BASE_JOINT_COMMANDS
    deadman_timeout_s: float = _COMMAND_TTL_S  # matches command_ttl_s
    network_interface: str = "eth0"
    motion_mode: str = "ai"  # the motion-switcher service the locomotion client needs
    # The robot stops this long after a command.
    command_ttl_s: float = Field(default=_COMMAND_TTL_S, gt=0.0)
    # In m/s. A turn with less linear speed than this is in place.
    in_place_max_linear: float = Field(default=0.08, ge=0.0)
    in_place_turn_floor: float = Field(default=0.9, ge=0.0)  # rad/s, slower ones only flex the legs
    state_poll_hz: float = Field(default=5.0, gt=0.0)
    state_max_age_s: float = Field(default=0.5, gt=0.0)  # older state closes the velocity gate
    transition_timeout_s: float = Field(default=10.0, gt=0.0)
    joint_state_hz: float = Field(default=50.0, gt=0.0)


class G1Connection(ConnectionModule):
    """Body speeds to the G1's locomotion controller, and its state and joint angles back.

    Body speeds come in on ``velocity_command``: ``g1/base_forward`` and
    ``g1/base_lateral`` in m/s, ``g1/base_turn`` in rad/s. A Twist on ``cmd_vel``
    does the same, with the same limits. They reach the robot only while it is
    walking, and never after ``damp()`` until ``walk()`` succeeds. Each command
    expires on the robot after ``command_ttl_s``. A turn
    in place is sent at ``in_place_turn_floor`` or faster.

    The gantry start is three operator steps, each called once the robot is physically
    ready for it: ``damp()``, ``ready()`` with the feet on the floor, then ``walk()``
    with the gantry slack.
    """

    config: G1ConnectionConfig

    cmd_vel: In[Twist]
    velocity_command: In[JointState]
    joint_state: Out[JointState]
    loco_state: Out[Int32]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # Both set by connect().
        self._loco: LocoClient
        self._get_fsm_id_api: int
        # Guards _state, _state_at and _state_seq.
        self._state_lock = threading.Lock()
        self._state: int | None = None
        self._state_at = -float("inf")
        self._state_seq = 0
        # Keeps loco_state in the order the states were read. Reentrant, so a subscriber may read the state.
        self._publish_lock = threading.RLock()
        self._published_seq = 0
        # Guards the tickets and every SetFsmId, so a superseded request is never sent.
        self._fsm_lock = threading.RLock()
        self._last_ticket = 0
        self._claimed_ticket = 0
        # Closed by damp() until walk() succeeds.
        self._velocity_open = True
        self._stop_event = threading.Event()
        self._threads: list[threading.Thread] = []

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        if find_spec("unitree_sdk2py") is None:
            raise ImportError(
                "G1Connection needs the Unitree SDK: "
                "`uv sync --package dimos-unitree --extra dds --inexact`, "
                "or `pip install 'dimos-unitree[dds]'`"
            )

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(
            Disposable(
                self.velocity_command.subscribe(
                    lambda msg: self.command(joint_state_to_values(msg, (Interface.VELOCITY,)))
                )
            )
        )
        self.register_disposable(Disposable(self.cmd_vel.subscribe(self._on_twist)))

    @rpc
    def stop(self) -> None:
        # Velocity is dropped from here on, so nothing below can keep the robot moving.
        self._stop_event.set()
        for thread in self._threads:
            thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        self._threads = []
        # Waits out a mode request already being sent. Later ones see the stop event.
        with self._fsm_lock:
            pass
        super().stop()

    def connect(self) -> None:
        turn = self.limits[f"{G1_BASE_JOINTS[2]}/{Interface.VELOCITY}"]
        floor = self.config.in_place_turn_floor
        if turn.hi is not None and floor > turn.hi:
            raise ValueError(
                f"in_place_turn_floor {floor} rad/s is above the model's turn limit {turn.hi} rad/s"
            )
        sdk = _open_sdk(self.config.network_interface)
        self._loco, self._get_fsm_id_api = sdk.loco, sdk.get_fsm_id_api
        self._ensure_motion_mode(sdk.switcher)
        logger.info("G1 locomotion controller connected", state=self.get_state())
        self._threads = [
            threading.Thread(target=self._state_loop, name="g1-loco-state", daemon=True),
            threading.Thread(
                target=self._lowstate_loop, args=(sdk.lowstate,), name="g1-lowstate", daemon=True
            ),
        ]
        for thread in self._threads:
            thread.start()

    @rpc
    def damp(self) -> bool:
        """Go limp but resisting motion. The gantry must be holding the robot."""
        ticket = self._take_ticket()
        with self._hardware_lock:
            # Closed with the halt, so no velocity lands after it.
            self._velocity_open = False
            try:
                self.halt()
            except Exception as error:
                logger.warning("G1 did not take zero velocity before damp", error=str(error))
        return self._transition(ticket, LocoState.DAMP, allowed_from=None)

    @rpc
    def ready(self) -> bool:
        """From damp, lock the joints in a standing pose. The feet must be on the floor."""
        return self._transition(
            self._take_ticket(), LocoState.LOCKED_STAND, allowed_from={LocoState.DAMP}
        )

    @rpc
    def walk(self) -> bool:
        """From the locked stand, hand over to the walking controller. The gantry must be slack."""
        ticket = self._take_ticket()
        if not self._transition(ticket, LocoState.WALKING, allowed_from={LocoState.LOCKED_STAND}):
            return False
        with self._fsm_lock:
            # A request made since, such as damp(), keeps velocity closed.
            if ticket == self._last_ticket:
                self._velocity_open = True
        return True

    @rpc
    def stop_movement(self) -> None:
        """Command zero velocity. The robot keeps its current mode."""
        with self._hardware_lock:
            self.halt()

    @rpc
    def get_state(self) -> str:
        """The locomotion controller's current state."""
        return _state_name(self._read_state())

    def _on_twist(self, twist: Twist) -> None:
        speeds = (twist.linear.x, twist.linear.y, twist.angular.z)
        self.command(
            {
                f"{joint}/{Interface.VELOCITY}": speed
                for joint, speed in zip(G1_BASE_JOINTS, speeds, strict=True)
            }
        )

    def write(self, values: Values) -> None:
        vx, vy, wz = (values.get(f"{joint}/{Interface.VELOCITY}", 0.0) for joint in G1_BASE_JOINTS)
        if self._stop_event.is_set():
            self._report("velocity dropped: the connection is stopping", rejection=True)
            return
        if not self._velocity_open:
            self._report("velocity dropped: damp() holds the G1 until walk()", rejection=True)
            return
        with self._state_lock:
            state = self._state
            if time.monotonic() - self._state_at > self.config.state_max_age_s:
                state = None
        if state != LocoState.WALKING:
            self._report(f"velocity dropped: the G1 is in {_state_name(state)}", rejection=True)
            if state is None:
                # Without a fresh state, the last command may still be moving the robot.
                self.halt()
            return
        self._set_velocity(vx, vy, self._turn_rate(vx, vy, wz))

    def halt(self) -> None:
        self._set_velocity(0.0, 0.0, 0.0)

    def _set_velocity(self, vx: float, vy: float, wz: float) -> None:
        """Send body speeds that expire after ``command_ttl_s``."""
        code = self._loco.SetVelocity(vx, vy, wz, self.config.command_ttl_s)
        if code != 0:
            raise RuntimeError(f"SetVelocity returned {code}")

    def _turn_rate(self, vx: float, vy: float, wz: float) -> float:
        in_place = math.hypot(vx, vy) < self.config.in_place_max_linear
        if wz == 0.0 or not in_place or abs(wz) >= self.config.in_place_turn_floor:
            return wz
        return math.copysign(self.config.in_place_turn_floor, wz)

    def _take_ticket(self) -> int:
        """Number a mode request in call order, before its first state query."""
        with self._fsm_lock:
            self._last_ticket += 1
            return self._last_ticket

    def _transition(
        self, ticket: int, target: LocoState, allowed_from: set[LocoState] | None
    ) -> bool:
        state = self._read_state()
        if state != target and allowed_from is not None and state not in allowed_from:
            allowed = ", ".join(allowed_state.name for allowed_state in allowed_from)
            logger.error(
                "G1 transition refused from this state",
                target=target.name,
                state=_state_name(state),
                allowed=allowed,
            )
            return False
        # An accepted request supersedes any older one, so the older one can never undo it.
        with self._fsm_lock:
            if ticket < self._claimed_ticket:
                logger.info("G1 transition superseded by a newer request", target=target.name)
                return False
            self._claimed_ticket = ticket
        if state == target:
            return True
        code = self._send_fsm_id(target, ticket)
        if code is None:
            return False
        if code != 0:
            logger.error("G1 SetFsmId failed", target=target.name, code=code)
            return False
        period = 1.0 / self.config.state_poll_hz
        sent_at = time.monotonic()
        deadline = sent_at + self.config.transition_timeout_s
        while True:
            if self._stop_event.wait(period) or self._superseded(target, ticket):
                return False
            state = self._read_state()
            if state == target:
                logger.info("G1 transition done", state=target.name)
                return True
            now = time.monotonic()
            if now >= deadline:
                break
            # Never against a mode change made elsewhere, such as damp on the remote.
            still_allowed = allowed_from is None or state in allowed_from
            # Only with time left to see it land, so a timed-out step sends nothing at the end.
            room = deadline - now >= _FSM_RESEND_S
            if still_allowed and room and now - sent_at >= _FSM_RESEND_S:
                if self._send_fsm_id(target, ticket) is None:
                    return False
                sent_at = time.monotonic()
        logger.error("G1 transition timed out", target=target.name, state=_state_name(state))
        return False

    def _superseded(self, target: LocoState, ticket: int) -> bool:
        with self._fsm_lock:
            superseded = ticket != self._claimed_ticket
        if superseded:
            logger.info("G1 transition superseded by a newer request", target=target.name)
        return superseded

    def _send_fsm_id(self, target: LocoState, ticket: int) -> int | None:
        """Request ``target``, or return None without sending if a newer request superseded it."""
        with self._fsm_lock:
            if self._stop_event.is_set() or self._superseded(target, ticket):
                return None
            return int(self._loco.SetFsmId(int(target)))

    def _read_state(self) -> int | None:
        state: int | None = None
        asked_at = time.monotonic()
        try:
            code, data = self._loco._Call(self._get_fsm_id_api, "{}")
            if code == 0 and data:
                state = int(json.loads(data)["data"])
            else:
                logger.warning("G1 state query failed", code=code)
        except Exception as error:
            logger.warning("G1 state query failed", error=str(error))
        with self._state_lock:
            # An answer to an older question than the stored one says nothing new.
            if asked_at <= self._state_at:
                return state
            changed = state != self._state
            self._state, self._state_at = state, asked_at
            self._state_seq += 1
            seq = self._state_seq
        if changed and state is not None:
            self._publish_state(seq, state)
        return state

    def _publish_state(self, seq: int, state: int) -> None:
        with self._publish_lock:
            # Another thread already published a newer state.
            if seq < self._published_seq:
                return
            self._published_seq = seq
            try:
                self.loco_state.publish(Int32(state))
            except Exception as error:
                logger.warning("G1 state publish failed", error=str(error))

    def _state_loop(self) -> None:
        period = 1.0 / self.config.state_poll_hz
        while not self._stop_event.wait(period):
            self._read_state()

    def _lowstate_loop(self, lowstate: ChannelSubscriber) -> None:
        period = 1.0 / self.config.joint_state_hz
        while not self._stop_event.is_set():
            try:
                sample = lowstate.Read(period)
            except Exception as error:
                logger.warning("G1 low state read failed", error=str(error))
                sample = None
            if sample is not None:
                try:
                    self.joint_state.publish(_joint_state(sample))
                except Exception as error:
                    logger.warning("G1 joint state publish failed", error=str(error))
            self._stop_event.wait(period)
        lowstate.Close()

    def _ensure_motion_mode(self, switcher: MotionSwitcherClient) -> None:
        code, result = switcher.CheckMode()
        if code != 0:
            raise RuntimeError(f"G1 CheckMode failed with {code}")
        active = result.get("name", "") if result else ""
        if active == self.config.motion_mode:
            return
        if active:
            logger.error(
                "G1 is in another motion mode. Leaving it, so velocity and state calls may fail",
                active=active,
                wanted=self.config.motion_mode,
            )
            return
        code, _ = switcher.SelectMode(self.config.motion_mode)
        if code != 0:
            raise RuntimeError(f"G1 SelectMode {self.config.motion_mode!r} failed with {code}")


def _state_name(state: int | None) -> str:
    if state is None:
        return "UNKNOWN"
    try:
        return LocoState(state).name
    except ValueError:
        return f"FSM {state}"


def _joint_state(sample: LowState_) -> JointState:
    motors = [sample.motor_state[index] for index in range(len(G1_JOINT_NAMES))]
    return JointState(
        name=G1_JOINT_NAMES,
        position=[float(motor.q) for motor in motors],
        velocity=[float(motor.dq) for motor in motors],
        effort=[float(motor.tau_est) for motor in motors],
    )


class _Sdk(NamedTuple):
    switcher: MotionSwitcherClient
    loco: LocoClient
    lowstate: ChannelSubscriber  # on rt/lowstate
    get_fsm_id_api: int  # the locomotion API that reads the FSM id


def _open_sdk(network_interface: str) -> _Sdk:
    """The Unitree SDK's clients on one DDS interface."""
    # Lazy SDK imports - file must import cleanly outside the `dds` extra of dimos-unitree.
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.g1.loco.g1_loco_api import ROBOT_API_ID_LOCO_GET_FSM_ID
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    ChannelFactoryInitialize(0, network_interface)
    switcher = MotionSwitcherClient()
    switcher.Init()
    loco = LocoClient()
    loco.Init()
    lowstate = ChannelSubscriber("rt/lowstate", LowState_)
    lowstate.Init(None, 0)
    return _Sdk(switcher, loco, lowstate, ROBOT_API_ID_LOCO_GET_FSM_ID)
