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

"""The G1 under Unitree's own locomotion controller, over DDS."""

from __future__ import annotations

from enum import IntEnum
import json
import math
import threading
import time
from typing import Any

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_API_GET_FSM_ID = 7001


class LocoState(IntEnum):
    """The locomotion controller's FSM ids the gantry start passes through."""

    ZERO_TORQUE = 0
    DAMP = 1
    LOCKED_STAND = 4
    WALKING = 200


class G1ConnectionConfig(ModuleConfig):
    network_interface: str = "eth0"
    motion_mode: str = "ai"  # the motion-switcher service the locomotion client needs
    command_ttl_s: float = Field(default=0.3, gt=0.0)  # the robot stops this long after a command
    in_place_max_linear: float = Field(default=0.08, ge=0.0)  # m/s, a slower turn is in place
    in_place_turn_floor: float = Field(default=0.9, ge=0.0)  # rad/s, slower ones only flex the legs
    state_poll_hz: float = Field(default=5.0, gt=0.0)
    state_max_age_s: float = Field(default=0.5, gt=0.0)  # older state closes the velocity gate
    transition_timeout_s: float = Field(default=10.0, gt=0.0)
    joint_state_hz: float = Field(default=50.0, gt=0.0)


class G1Connection(Module):
    """Velocity to the G1's locomotion controller, and its state and joint angles back.

    The gantry start is three operator steps, each called once the robot is physically
    ready for it: ``damp()``, ``ready()`` with the feet on the floor, then ``walk()``
    with the gantry slack. Velocity reaches the robot only while it is walking, and
    each command expires on the robot after ``command_ttl_s``. A turn in place is
    sent at ``in_place_turn_floor`` or faster.
    """

    config: G1ConnectionConfig

    cmd_vel: In[Twist]
    joint_state: Out[JointState]
    loco_state: Out[Int32]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._loco: Any = None
        self._sdk_lock = threading.Lock()
        self._state: int | None = None
        self._state_at = -float("inf")
        self._state_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._lowstate: Any = None
        self._threads: list[threading.Thread] = []

    @rpc
    def start(self) -> None:
        super().start()
        self._stop_event.clear()
        switcher, self._loco, self._lowstate = self._connect()
        self._ensure_motion_mode(switcher)
        logger.info(f"G1 locomotion controller is in {self.get_state()}")

        self._threads = [
            threading.Thread(target=self._state_loop, name="g1-loco-state", daemon=True),
            threading.Thread(target=self._lowstate_loop, name="g1-lowstate", daemon=True),
        ]
        for thread in self._threads:
            thread.start()
        self.register_disposable(Disposable(self.cmd_vel.subscribe(self._on_cmd_vel)))

    def _connect(self) -> tuple[Any, Any, Any]:
        """The motion switcher, locomotion client and low-state subscriber."""
        # Lazy SDK imports - file must import cleanly outside the [unitree-dds] extra.
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (  # type: ignore[import-not-found]
            MotionSwitcherClient,
        )
        from unitree_sdk2py.core.channel import (  # type: ignore[import-not-found]
            ChannelFactoryInitialize,
            ChannelSubscriber,
        )
        from unitree_sdk2py.g1.loco.g1_loco_client import (  # type: ignore[import-not-found]
            LocoClient,
        )
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import (  # type: ignore[import-not-found]
            LowState_,
        )

        ChannelFactoryInitialize(0, self.config.network_interface)
        switcher = MotionSwitcherClient()
        switcher.Init()
        loco = LocoClient()
        loco.Init()
        lowstate = ChannelSubscriber("rt/lowstate", LowState_)
        lowstate.Init(None, 0)
        return switcher, loco, lowstate

    @rpc
    def stop(self) -> None:
        # Commands check the event under the SDK lock, so none follows this zero.
        self._stop_event.set()
        if self._loco is not None:
            self.stop_movement()
        for thread in self._threads:
            thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        self._threads = []
        if self._lowstate is not None:
            self._lowstate.Close()
            self._lowstate = None
        super().stop()

    @rpc
    def damp(self) -> bool:
        """Go limp but resisting motion. The gantry must be holding the robot."""
        self.stop_movement()
        return self._transition(LocoState.DAMP, allowed_from=None)

    @rpc
    def ready(self) -> bool:
        """From damp, lock the joints in a standing pose. The feet must be on the floor."""
        return self._transition(LocoState.LOCKED_STAND, allowed_from={LocoState.DAMP})

    @rpc
    def walk(self) -> bool:
        """From the locked stand, hand over to the walking controller. The gantry must be slack."""
        return self._transition(LocoState.WALKING, allowed_from={LocoState.LOCKED_STAND})

    @rpc
    def stop_movement(self) -> None:
        """Command zero velocity. The robot keeps its current mode."""
        self._set_velocity(0.0, 0.0, 0.0)

    @rpc
    def get_state(self) -> str:
        """The locomotion controller's current state."""
        return _state_name(self._read_state())

    def _on_cmd_vel(self, twist: Twist) -> None:
        with self._state_lock:
            walking = (
                self._state == LocoState.WALKING
                and time.monotonic() - self._state_at <= self.config.state_max_age_s
            )
        if walking:
            self._set_velocity(twist.linear.x, twist.linear.y, self._turn_rate(twist), moving=True)

    def _turn_rate(self, twist: Twist) -> float:
        wz = twist.angular.z
        in_place = math.hypot(twist.linear.x, twist.linear.y) < self.config.in_place_max_linear
        if wz == 0.0 or not in_place or abs(wz) >= self.config.in_place_turn_floor:
            return wz
        return math.copysign(self.config.in_place_turn_floor, wz)

    def _set_velocity(self, vx: float, vy: float, wz: float, moving: bool = False) -> None:
        with self._sdk_lock:
            if moving and self._stop_event.is_set():
                return
            code = self._loco.SetVelocity(vx, vy, wz, self.config.command_ttl_s)
        if code != 0:
            logger.warning(f"G1 SetVelocity returned {code}")

    def _transition(self, target: LocoState, allowed_from: set[LocoState] | None) -> bool:
        state = self._read_state()
        if state == target:
            return True
        if allowed_from is not None and state not in allowed_from:
            allowed = ", ".join(s.name for s in allowed_from)
            logger.error(
                f"G1 cannot go to {target.name} from {_state_name(state)}, only from {allowed}"
            )
            return False
        with self._sdk_lock:
            code = self._loco.SetFsmId(int(target))
        if code != 0:
            logger.error(f"G1 refused {target.name}: SetFsmId returned {code}")
            return False
        period = 1.0 / self.config.state_poll_hz
        for _ in range(round(self.config.transition_timeout_s / period)):
            if self._stop_event.wait(period):
                return False
            state = self._read_state()
            if state == target:
                logger.info(f"G1 is in {target.name}")
                return True
        logger.error(f"G1 did not reach {target.name}, it is in {_state_name(state)}")
        return False

    def _read_state(self) -> int | None:
        state: int | None = None
        try:
            with self._sdk_lock:
                code, data = self._loco._Call(_API_GET_FSM_ID, "{}")
            if code == 0 and data:
                state = int(json.loads(data)["data"])
            else:
                logger.warning(f"G1 state query failed: code={code}")
        except Exception as e:
            logger.warning(f"G1 state query failed: {e}")
        with self._state_lock:
            changed = state != self._state
            self._state = state
            self._state_at = time.monotonic()
        if changed and state is not None:
            self.loco_state.publish(Int32(state))
        return state

    def _state_loop(self) -> None:
        period = 1.0 / self.config.state_poll_hz
        while not self._stop_event.wait(period):
            self._read_state()

    def _lowstate_loop(self) -> None:
        period = 1.0 / self.config.joint_state_hz
        count = len(G1_JOINT_NAMES)
        while not self._stop_event.is_set():
            try:
                sample = self._lowstate.Read(period)
                if sample is not None:
                    motors = sample.motor_state
                    self.joint_state.publish(
                        JointState(
                            name=G1_JOINT_NAMES,
                            position=[float(motors[i].q) for i in range(count)],
                            velocity=[float(motors[i].dq) for i in range(count)],
                            effort=[float(motors[i].tau_est) for i in range(count)],
                        )
                    )
            except Exception as e:
                logger.warning(f"G1 low state read failed: {e}")
            self._stop_event.wait(period)

    def _ensure_motion_mode(self, switcher: Any) -> None:
        code, result = switcher.CheckMode()
        active = result.get("name", "") if code == 0 and result else ""
        if active == self.config.motion_mode:
            return
        if active:
            logger.error(
                f"G1 motion mode is '{active}', not '{self.config.motion_mode}'. "
                "Leaving it as it is, so velocity and state calls may fail"
            )
            return
        code, _ = switcher.SelectMode(self.config.motion_mode)
        if code != 0:
            logger.error(f"G1 refused motion mode '{self.config.motion_mode}': code={code}")


def _state_name(state: int | None) -> str:
    if state is None:
        return "UNKNOWN"
    try:
        return LocoState(state).name
    except ValueError:
        return f"FSM {state}"
