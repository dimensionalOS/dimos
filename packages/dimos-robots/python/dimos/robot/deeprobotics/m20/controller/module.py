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

"""The M20 controller: one native module for the motor bus, the batteries and the walking policy that replaces rl_deploy.

It runs on AOS, where the motor bus (eth1) is. Joint names and the motor-to-URDF
calibration match the vendor URDF/MJCF (``fl_hipx_joint`` ...).

- It owns the motor bus with m20-ecan's owner (rl_deploy's startup handshake, then 1 kHz), publishes joint state,
  joint commands and both battery packs, and sends the BMS charge-enable request from m20-battery's rule while docked
  and lying. It refuses the bus while the vendor's rl_deploy runs.
  ``policy=False`` (default) sends only rl_deploy's zero-gain sitting command, which keeps the board reporting
  without holding or moving anything. ``policy=True`` runs rl_deploy's state machine and ONNX runners
  (``rust/m20_controller.toml``) on the bus, driven by ``cmd_vel`` (m/s, rad/s), ``motion_cmd`` (passive, stand,
  rl_control, lie_down, joint_damping) and ``gait_cmd`` (vendor gait code), on the body IMU from ``imu``. Gains reach
  the motors only with ``allow_gains=True``; off (the default) every command that holds a joint goes out as the
  sitting command, so the state machine runs but nothing moves. Never turn it on without an operator's go.
- Docking (policy): ``dock()`` / ``undock()`` run the vendor charge_manager's sequence inside the controller
  (``rust/src/dock``, with the vendor's own ``charge_manager.toml``) on the dock pose and the obstacle check from
  ``M20DockDetector`` (``dock_pose``, ``dock_obstacle``) and the packs' charge MOS; ``charge_status()`` is its
  latest status.
- The vendor phone app (policy, ``[app_server]`` in ``rust/m20_controller.toml``): basic_server's UDP 30000 /
  TCP 30001 server, its commands on the same path as ``cmd_vel``, ``motion_cmd`` and ``gait_cmd``.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
import functools
import json
from pathlib import Path
import threading
import time
from typing import TYPE_CHECKING, Any, Literal, cast
import uuid

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.resource import CompositeResource
from dimos.core.stream import In, Out
from dimos.msgs.files.File import File
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.std_msgs.UInt8MultiArray import UInt8MultiArray
from dimos.msgs.sensor_msgs.BatteryState import BatteryState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.std_msgs.String import String
from dimos.msgs.std_msgs.UInt32 import UInt32
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.spec import cancel_goal
from dimos.robot.deeprobotics.m20.constants import WORLD_FRAME
from dimos.utils.logging_config import setup_logger

# the vendor's control usage mode for navigation (cmd_vel is obeyed in it)
USAGE_MODE_NAVIGATION = 1

# charge_manager's charge states, as the controller reports them
CHARGE_IDLE = 0
CHARGE_ENTERING = 1
CHARGE_CHARGING = 2
CHARGE_EXITING = 3
CHARGE_ERROR = 4
CHARGE_ON_DOCK = 5

CHARGE_LABELS = {
    CHARGE_IDLE: "idle",
    CHARGE_ENTERING: "entering the dock",
    CHARGE_CHARGING: "charging",
    CHARGE_EXITING: "exiting the dock",
    CHARGE_ERROR: "error",
    CHARGE_ON_DOCK: "on the dock, not charging",
}
CHARGE_BUSY_STATES = frozenset({CHARGE_ENTERING, CHARGE_CHARGING, CHARGE_EXITING, CHARGE_ON_DOCK})
# reports arrive at 2 Hz, so a status read this soon after a command can predate it
CHARGE_COMMAND_GRACE_S = 1.0


def dock_failure(
    status: int,
    entered: bool,
    elapsed_s: float,
    *,
    start_timeout_s: float,
    dock_timeout_s: float,
) -> str | None:
    """Return why docking failed, or None while it has not."""
    if status == CHARGE_CHARGING:
        return None
    if status == CHARGE_ERROR:
        return "the robot reported a charging error"
    if status == CHARGE_EXITING:
        return "the robot gave up and is backing off the dock"
    if status == CHARGE_IDLE:
        if entered:
            return "the robot stopped docking and returned to idle"
        if elapsed_s >= start_timeout_s:
            return "the robot did not accept the dock command"
        return None
    if elapsed_s >= dock_timeout_s:
        if status == CHARGE_ON_DOCK:
            return "the robot is on the dock but not charging"
        return f"timed out after {dock_timeout_s:g} s"
    return None


# rl_deploy's basic flat gait, the entry gait rl_control is started on (as rl_deploy accepts it)
BASIC_FLAT_GAIT = 0x1001

NavigationTerrain = Literal["flat", "stairs"]
# rl_deploy's agile navigation gaits (flat 0x3002 NaviFlat, stairs 0x3003)
NAVIGATION_GAITS: dict[str, int] = {"flat": 0x3002, "stairs": 0x3003}


def _gait(status: dict[str, Any]) -> int | None:
    gait = status.get("gait")
    return int(gait, 16) if isinstance(gait, str) else None


logger = setup_logger()

# the M20's joints: 4 legs x hipx, hipy, knee, wheel (AutoSetHome's CA9B table)
M20_JOINTS = 4 * 4

JOINT_ZERO_WARNING = (
    "reset_joint_zero() sent nothing: it presses each given joint into its mechanical stop at 5-10 N m for 6 s and "
    "rewrites its motor driver's stored zero (the robot lying or passive, off the dock, allow_gains on). Call "
    "reset_joint_zero(-1) (or 'all') for all 16 joints, or joint indices 0-15 in robot order "
    "(fl, fr, hl, hr x hipx, hipy, knee, wheel)."
)


def _joint_zero_args(joints: int | str | list[int]) -> list[str]:
    """AutoSetHome's arguments for `joints`: ["-1"] for -1 / "all", else the indices 0-15; anything else raises ValueError."""
    if joints == -1 or joints == "all":
        return ["-1"]
    picked = [joints] if isinstance(joints, int) else joints
    if (
        isinstance(picked, str)
        or not picked
        or not all(
            isinstance(j, int) and not isinstance(j, bool) and 0 <= j < M20_JOINTS for j in picked
        )
    ):
        raise ValueError(
            f"reset_joint_zero: joints must be -1, 'all', or indices 0-15, not {joints!r}"
        )
    return [str(j) for j in picked]


_PYTHON_ONLY = frozenset(
    {
        "navigation_terrain",
        "stand_timeout_s",
        "rl_control_timeout_s",
        "gait_timeout_s",
        "navigation_mode_attempts",
        "control_ready_timeout_s",
        "vendor_gait_wait_s",
        "gait_command_attempts",
        "dock_settle_s",
        "charge_poll_s",
        "dock_start_timeout_s",
        "dock_timeout_s",
        "undock_timeout_s",
        "report_max_age_s",
        "busy_goal_cancel_period_s",
        "joint_zero_timeout_s",
        "lights_timeout_s",
    }
)


class M20ControllerConfig(NativeModuleConfig):
    # SIGTERM -> the native lies a standing robot down (safety.shutdown_lie_down_max_s 11 s) before it exits
    shutdown_timeout: float = 15.0
    source_dir: str | None = "packages/dimos-robots/crates/dimos-m20-controller"
    executable: str = "result/bin/m20_controller_module"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-m20-controller"
    stdin_config: bool = True
    # frame_id is a NativeModuleConfig field the native config needs too
    base_fields: frozenset[str] = frozenset({"frame_id"})

    # the motor-bus interface, and whether to send the BMS charge-enable request (docked, lying)
    interface: str = "eth1"
    charge_enable: bool = True
    frame_id: str = "base_link"
    # black box on the module's board: battery_*.csv + controller_*.jsonl snapshots, each line fsynced ("" = none)
    blackbox_dir: str = "~/.local/state/dimos/blackbox"
    blackbox_keep_files: int = Field(default=30, ge=1)
    blackbox_file_mb: float = Field(default=50.0, gt=0.0)
    blackbox_hz: float = Field(default=10.0, gt=0.0, le=1000.0)
    # seconds without a board reply before warning
    silence_warning_s: float = Field(default=5.0, gt=0.0, le=3600.0)
    # board replies between progress log lines
    progress_log_replies: int = Field(default=5000, ge=1)
    # run the walking policy on the bus (off: the zero-gain sitting command only)
    policy: bool = False
    # policy: let commands carrying kp / kd reach the motors; never on without an operator's go
    allow_gains: bool = False
    # policy: an m20_controller.toml path on the board ("" = the one built into the binary)
    controller_config: str = ""
    # policy: the M20 walking policies (ONNX) ("" = /var/opt/robot/data/m20_policies, else ~/.cache/dimos/m20_policies)
    policy_dir: str = ""
    # the M20's assets folder (m20.usda and meshes/), served on hardware_file_response
    hardware_dir: str = str(Path(__file__).parents[1] / "assets")
    # policy: seconds without a new command before velocity is zeroed (0 keeps the TOML's safety.command_timeout_s)
    command_timeout_s: float = Field(default=0.0, ge=0.0)
    # policy: the gait code rl_control is entered on (rl_deploy's accepted entry gaits; 0x1001 basic flat)
    gait: int = BASIC_FLAT_GAIT
    # standup(): the agile gait switched to once rl_control's stand-in is over (stairs by default)
    navigation_terrain: NavigationTerrain = "stairs"
    # policy: the vendor's charge_manager.toml read at startup (else the copy M20DockDetector publishes from NOS)
    charge_manager_toml: str = "/opt/robot/share/charge_manager/config/charge_manager.toml"
    # policy: log the status when the commanded body height moves this far (m); other changes always log
    status_log_height_step_m: float = Field(default=0.05, gt=0.0)
    # policy: the vendor bridge's cmd_vel clamp (m/s, m/s, rad/s) and command_ready rate
    cmd_vel_limits: tuple[float, float, float] = (2.0, 1.0, 2.0)
    command_ready_hz: float = Field(default=10.0, gt=0.0)
    # standup(): its timeouts and tries
    stand_timeout_s: float = Field(default=12.0, gt=0.0)
    rl_control_timeout_s: float = Field(default=5.0, gt=0.0)
    gait_timeout_s: float = Field(default=5.0, gt=0.0)
    navigation_mode_attempts: int = Field(default=3, ge=1)
    control_ready_timeout_s: float = Field(default=15.0, gt=0.0)
    vendor_gait_wait_s: float = Field(default=3.0, gt=0.0)
    gait_command_attempts: int = Field(default=2, ge=1)
    # dock() / undock(): their waits
    dock_settle_s: float = Field(default=1.0, ge=0.0)
    # longest wait between checks of a dock / undock's progress and timeouts (status changes wake it sooner)
    charge_poll_s: float = Field(default=0.25, gt=0.0)
    dock_start_timeout_s: float = Field(default=5.0, gt=0.0)
    dock_timeout_s: float = Field(default=150.0, gt=0.0)
    undock_timeout_s: float = Field(default=45.0, gt=0.0)
    report_max_age_s: float = Field(default=3.0, gt=0.0)
    busy_goal_cancel_period_s: float = Field(default=1.0, gt=0.0)
    # reset_joint_zero(): AutoSetHome's ~12 s of frames and rl_deploy's ~5 s startup after them
    joint_zero_timeout_s: float = Field(default=30.0, gt=0.0)
    # set_lights(): how long the controller may take to send the new lights on to the MCU (raise on a slow link; None waits)
    lights_timeout_s: float | None = Field(default=2.0, ge=0.0)

    def to_config_dict(self) -> dict[str, Any]:
        # the Python RPCs' fields; the native struct rejects unknown fields
        return {k: v for k, v in super().to_config_dict().items() if k not in _PYTHON_ONLY}


# basic_server's /LED/FILL int32 (the vendor's wire layout): back in the low 16 bits, front in the high (Sides in fill_light.rs)
_FILL_LIGHT_FRONT_SHIFT = 16


@dataclass
class _LightWait:
    """A set_lights() call's packed value, waiting for the controller to send its request on, or a later one."""

    value: int
    done: threading.Event = field(default_factory=threading.Event)
    sent_on: bool = False
    # fill_light has carried this value since the call: its queue is in order, so whatever came after it is newer
    value_seen: bool = False


class M20ControllerApi(CompositeResource):
    """The ports and RPCs of the controller, over `_send` / `_watch` (the native process's topics, or the service's)."""

    config: Any

    def _send(self, port: str, msg: Any) -> None:
        raise NotImplementedError

    def _watch(self, port: str, callback: Callable[[Any], None]) -> Callable[[], None]:
        raise NotImplementedError

    cmd_vel: In[Twist]
    imu: In[Imu]
    # rt/IMU_DATA's roll, pitch, yaw (deg) from the body IMU module: rl_deploy's gravity and tilt
    imu_rpy: In[Vector3]
    motion_cmd: In[String]
    gait_cmd: In[UInt32]
    # basic_server's usage mode: 0 regular, 1 navigation (cmd_vel is obeyed in 1 and 2), 2 assist
    usage_mode: In[UInt32]
    # a fill lights (headlights) request, JSON {"id", "value": back | front << 16 (1 on, 0 off)}
    fill_light_request: In[String]
    dock_pose: In[PoseStamped]
    dock_cmd: In[String]
    dock_obstacle: In[Float32]
    charge_manager_config: In[String]
    # a file of the M20's USD by uri (hardware.usda or a mesh it references)
    hardware_file_request: In[String]
    # a viewer's (UrdfManager's protocol): "*.usd" gets hardware.usda, a file it references that file, on file_info
    render_file_request: In[String]
    joint_state: Out[JointState]
    joint_command: Out[JointState]
    battery: Out[BatteryState]
    battery_left: Out[BatteryState]
    battery_right: Out[BatteryState]
    command_ready: Out[Bool]
    controller_state: Out[String]
    dock_state: Out[String]
    body_height: Out[Float32]
    controller_report: Out[String]
    # /HES_STATUS as rl_deploy writes it: the ECAN board's hard-stop byte (0 clear, 1 pressed)
    hes_status: Out[Int32]
    # true while the ECAN board's hard-stop byte is non-zero (hes_status as a Bool)
    hardware_estop: Out[Bool]
    # the requested file whole (empty for one not provided), and hardware.usda once at start
    hardware_file_response: Out[File]
    # render_file_request's replies, named as asked
    file_info: Out[File]
    # each link of the USD on its parent link at every joint state (base_link -> fl_hipx -> ... -> fl_wheel)
    tf: Out[TFMessage]
    # basic_server's /LED/STATUS (its LED thread's rules) for the m20_ctrlmcu module: 6 bytes per entry, on change
    led_status: Out[UInt8MultiArray]
    # basic_server's /LED/FILL for the m20_ctrlmcu module: fill_light_request's and the app's LED command
    fill_light: Out[Int32]
    # the id of the fill_light_request whose value was just sent on fill_light (a request replaced before then never is)
    fill_light_sent: Out[String]
    # nav goal cancels around docking
    goal: Out[PoseStamped]

    @rpc
    def start(self) -> None:
        self._state = ""
        self._dock_state: dict[str, Any] = {}
        self._status: dict[str, Any] = {}
        self._status_at = 0.0
        self._charge_job: str | None = None
        # set as reports arrive, so a brief non-idle state between dock polls still counts
        self._dock_entered = False
        self._last_goal_cancel = 0.0
        self._battery: dict[str, dict[str, Any]] = {}
        self._state_lock = threading.Lock()
        self._status_changed = threading.Condition(self._state_lock)
        # before the native process starts: it publishes the state only when it changes, so its first one would be missed
        self.register_disposable(
            Disposable(self._watch("controller_state", self._on_controller_state))
        )
        self.register_disposable(Disposable(self._watch("dock_state", self._on_dock_state)))
        # the controller's latest fill_light message, and each waiting set_lights() call by request id, in send order
        self._lights: Int32 | None = None
        self._light_waits: dict[str, _LightWait] = {}
        # held through a call's registration and send, so the waits are in the order the controller handles them
        self._light_send_lock = threading.Lock()
        self.register_disposable(Disposable(self._watch("fill_light", self._on_fill_light)))
        self.register_disposable(
            Disposable(self._watch("fill_light_sent", self._on_fill_light_sent))
        )
        # a stop ends the calls still waiting (False): their ids can no longer come back
        self.register_disposable(Disposable(self._end_light_waits))
        self.register_disposable(Disposable(self._watch("cmd_vel", self._on_planner_cmd_vel)))
        self.register_disposable(
            Disposable(self._watch("controller_report", self._on_controller_report))
        )
        for name in ("battery", "battery_left", "battery_right"):
            self.register_disposable(
                Disposable(self._watch(name, functools.partial(self._on_battery, name)))
            )
        super().start()

    def _on_dock_state(self, msg: String) -> None:
        try:
            state = json.loads(msg.data)
        except json.JSONDecodeError:
            logger.warning(f"M20 dock_state is not JSON: {msg.data!r}")
            return
        with self._state_lock:
            self._dock_state = state

    def _on_controller_report(self, msg: String) -> None:
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            logger.warning(f"M20 controller_report is not JSON: {msg.data!r}")
            return
        with self._state_lock:
            self._status = status
            self._status_at = time.monotonic()
            if self._charge_job == "dock" and status.get("charger_state") not in (
                None,
                CHARGE_IDLE,
            ):
                self._dock_entered = True
            self._status_changed.notify_all()

    def _on_battery(self, name: str, msg: BatteryState) -> None:
        reading = {
            "percentage": msg.percentage,
            "voltage": msg.voltage,
            "current": msg.current,
            "temperature": msg.temperature,
            "power_supply_status": msg.power_supply_status,
        }
        with self._state_lock:
            self._battery[name] = reading

    def _on_fill_light(self, msg: Int32) -> None:
        with self._state_lock:
            self._lights = msg
            for wait in self._light_waits.values():
                wait.value_seen |= wait.value == msg.data

    def _on_fill_light_sent(self, msg: String) -> None:
        with self._state_lock:
            if msg.data not in self._light_waits:
                return
            # requests are handled in send order: this one was sent on, the earlier ones still waiting were replaced
            for request_id, wait in list(self._light_waits.items()):
                wait.sent_on = request_id == msg.data
                del self._light_waits[request_id]
                if wait.sent_on and not wait.value_seen:
                    # its value is still on fill_light's own queue (behind anything _lights holds), so status() shows it now
                    self._lights = Int32(wait.value)
                wait.done.set()
                if wait.sent_on:
                    return

    def _end_light_waits(self) -> None:
        with self._state_lock:
            for wait in self._light_waits.values():
                wait.done.set()
            self._light_waits.clear()

    def _on_controller_state(self, msg: String) -> None:
        with self._state_lock:
            self._state = msg.data

    def _wait_status(self, ready: Callable[[dict[str, Any]], bool], timeout_s: float) -> bool:
        with self._status_changed:
            return self._status_changed.wait_for(lambda: ready(self._status), timeout=timeout_s)

    def _holds(self, condition: Callable[[dict[str, Any]], bool], duration_s: float) -> bool:
        with self._status_changed:
            self._status_changed.wait_for(lambda: not condition(self._status), timeout=duration_s)
            return condition(self._status)

    def _ensure_rl_control(self) -> bool:
        with self._state_lock:
            state = self._status.get("state")
        if state == "RlControl":
            return True
        if state != "StandUp":
            self._send("motion_cmd", String("stand"))
            if not self._wait_status(
                lambda s: s.get("state") == "StandUp", self.config.stand_timeout_s
            ):
                logger.error("M20 did not confirm Stand before the transition timeout")
                return False
        self._send("motion_cmd", String("rl_control"))
        if not self._wait_status(
            lambda s: s.get("state") == "RlControl", self.config.rl_control_timeout_s
        ):
            logger.error("M20 did not confirm RL Control after standing")
            return False
        return True

    def _set_gait_and_wait(self, gait: int) -> bool:
        for _ in range(self.config.gait_command_attempts):
            self._send("gait_cmd", UInt32(gait))
            if self._wait_status(lambda s: _gait(s) == gait, self.config.gait_timeout_s):
                return True
        return False

    @rpc
    def standup(self) -> bool:
        """Stand, RL control, usage mode navigation, confirm 0x1001, then the navigation terrain's agile gait."""
        if self._refuse_while_charging("standup"):
            return False
        with self._state_lock:
            was_walking = self._status.get("state") == "RlControl"
        if not self._ensure_rl_control():
            return False
        gait = NAVIGATION_GAITS[self.config.navigation_terrain]
        attempts = self.config.navigation_mode_attempts

        def navigating(s: dict[str, Any]) -> bool:
            return s.get("usage_mode") == USAGE_MODE_NAVIGATION

        if not was_walking:
            # the stand resets the mode and gait (basic_server's SetMotionState)
            self._wait_status(
                lambda s: _gait(s) == BASIC_FLAT_GAIT, self.config.vendor_gait_wait_s * attempts
            )
        for attempt in range(1, attempts + 1):
            self._send("usage_mode", UInt32(USAGE_MODE_NAVIGATION))
            self._wait_status(navigating, self.config.vendor_gait_wait_s)
            if not self._set_gait_and_wait(BASIC_FLAT_GAIT):
                logger.error("M20 did not confirm the Basic gait")
                return False
            if not self._set_gait_and_wait(gait):
                logger.error(
                    f"M20 did not confirm the agile {self.config.navigation_terrain} navigation gait"
                )
                return False
            if self._holds(
                lambda s: _gait(s) == gait and navigating(s), self.config.vendor_gait_wait_s
            ):
                break
            if attempt == attempts:
                logger.error(
                    f"M20 dropped navigation mode {attempts} times right after accepting it"
                )
                return False
            logger.warning("M20 dropped navigation mode, sending it again")
        if not self._wait_status(
            lambda s: bool(s.get("ready")), self.config.control_ready_timeout_s
        ):
            logger.error("M20 robot control path did not become ready")
            return False
        return True

    @rpc
    def set_usage_mode(self, mode: int) -> bool:
        """basic_server's control usage mode: 0 regular (cmd_vel ignored, gait 0x1001), 1 navigation, 2 assist (gait 0x1001)."""
        if mode not in (0, 1, 2):
            logger.error(f"unsupported M20 usage mode: {mode}")
            return False
        self._send("usage_mode", UInt32(mode))
        return True

    @rpc
    def set_lights(self, front: bool, back: bool) -> bool:
        """Switch the headlights (basic_server's fill lights): True once the controller sent this request on to the MCU module."""
        packed = int(front) << _FILL_LIGHT_FRONT_SHIFT | int(back)
        request_id = uuid.uuid4().hex
        wait = _LightWait(packed)
        try:
            # registered before sending, so its echo is never missed
            with self._light_send_lock:
                with self._state_lock:
                    self._light_waits[request_id] = wait
                self._send(
                    "fill_light_request", String(json.dumps({"id": request_id, "value": packed}))
                )
            wait.done.wait(self.config.lights_timeout_s)
        finally:
            with self._state_lock:
                self._light_waits.pop(request_id, None)
        if not wait.sent_on:
            logger.error(
                "M20 did not send the headlights on (replaced by a later request, or no reply)"
            )
        return wait.sent_on

    @rpc
    def liedown(self) -> bool:
        """Zero the velocity and lie down."""
        if self._refuse_while_charging("liedown"):
            return False
        self.stop_movement()
        self._send("motion_cmd", String("lie_down"))
        return True

    @rpc
    def align_body_posture(self) -> bool:
        """basic_server's fall recovery (aligningBodyPosture): from Idle, SixAxisStand on 0xf003 gets it up, then 0x1001."""
        self._send("motion_cmd", String("align_body_posture"))
        return True

    @rpc
    def passive(self) -> bool:
        """Motion state 0, as rl_deploy takes it: only joint damping and a lie-down end in Idle; standing ignores it."""
        self.stop_movement()
        self._send("motion_cmd", String("passive"))
        return True

    @rpc
    def damp(self) -> bool:
        """Joint damping: the legs sink slowly instead of holding (rl_deploy's fault response)."""
        self.stop_movement()
        self._send("motion_cmd", String("joint_damping"))
        return True

    @rpc
    def set_navigation_terrain(self, terrain: NavigationTerrain) -> bool:
        """Select the agile gait for flat ground or stairs; applied now while walking, else by the next standup()."""
        gait = NAVIGATION_GAITS.get(terrain)
        if gait is None:
            logger.error(f"unsupported M20 navigation terrain: {terrain}")
            return False
        if self._refuse_while_charging("set_navigation_terrain"):
            return False
        self.config.navigation_terrain = terrain
        with self._state_lock:
            walking = self._status.get("state") == "RlControl"
        if not walking:
            return True
        self.stop_movement()
        return self._set_gait_and_wait(gait)

    def _charge_busy(self) -> bool:
        with self._state_lock:
            job = self._charge_job
        return job is not None or self._charger() in CHARGE_BUSY_STATES

    def _refuse_while_charging(self, action: str) -> bool:
        if not self._charge_busy():
            return False
        logger.warning(f"M20 refused {action} while docking or on the dock")
        return True

    @rpc
    def stop_movement(self) -> None:
        """A zero velocity, or a dock under way cancelled (charge command 0)."""
        with self._state_lock:
            docking = self._charge_job == "dock" or self._charger() == CHARGE_ENTERING
        if docking:
            logger.info("M20 stop_movement cancels docking")
            with self._status_changed:
                self._charge_job = None
                self._status_changed.notify_all()
            self._send("dock_cmd", String("undock"))
        elif self._charge_busy():
            logger.info("M20 stop_movement left the robot to the docking sequence")
        else:
            self._send("cmd_vel", Twist.zero())

    @rpc
    def controller_status(self) -> str:
        """The state machine's latest state (e.g. "RlControl", "StandUp", "JointDamping (fault: ...)")."""
        with self._state_lock:
            return self._state

    @rpc
    def status(self) -> dict[str, Any]:
        """controller_report (state, fault, gait, runner, heights) plus dock_state, the batteries and the headlights as last set."""
        with self._state_lock:
            out = dict(self._status)
            out["dock"] = dict(self._dock_state)
            out["batteries"] = {k: dict(v) for k, v in self._battery.items()}
            lights = self._lights
        # the fill lights as last set: every change since this client started, else the controller report's held value
        reported = out.pop("fill_light", None)
        if lights is not None:
            out["lights"] = {
                "front": bool(lights.data >> _FILL_LIGHT_FRONT_SHIFT),
                "back": bool(lights.data & ((1 << _FILL_LIGHT_FRONT_SHIFT) - 1)),
            }
        elif reported is not None:
            out["lights"] = {"front": bool(reported["front"]), "back": bool(reported["back"])}
        else:
            out["lights"] = None
        return out

    def _can_sequence(self, what: str) -> bool:
        if not self.config.policy:
            logger.error(f"M20 {what}: needs policy=True (the controller drives the robot)")
            return False
        return True

    def _charger(self) -> int | None:
        """charge_manager's state from the latest controller report; None when too old."""
        # no lock: wait predicates call it under the status condition (both are replaced whole)
        status, at = self._status, self._status_at
        if not status or time.monotonic() - at > self.config.report_max_age_s:
            return None
        state = status.get("charger_state")
        return state if isinstance(state, int) else None

    def _charge_error(self) -> str | None:
        with self._state_lock:
            dock = dict(self._dock_state)
        return str(dock.get("result")) if dock.get("error") else None

    def _on_planner_cmd_vel(self, _twist: Twist) -> None:
        # velocity is dropped while docking or on the dock (by the controller) and the goal cancelled
        if not self._charge_busy():
            return
        now = time.monotonic()
        with self._state_lock:
            cancel = now - self._last_goal_cancel >= self.config.busy_goal_cancel_period_s
            if cancel:
                self._last_goal_cancel = now
        if cancel:
            logger.warning("M20 dropped velocity while docking or on the dock, cancelling the goal")
            self.goal.publish(cancel_goal(frame_id=WORLD_FRAME))

    def _dock_refusal(self) -> str | None:
        status = self._charger()
        if status is None:
            return "the robot is not reporting its charge status"
        with self._state_lock:
            job, state = self._charge_job, self._status.get("state")
        if job is not None:
            return f"a {job} is still running"
        if status != CHARGE_IDLE:
            return f"its charge status is {CHARGE_LABELS.get(status, status)}"
        if state != "RlControl":
            return "the robot is not standing ready to walk"
        return None

    @rpc
    def dock(self) -> None:
        """Returns once charging, else raises RuntimeError with the reason."""
        if not self._can_sequence("dock"):
            raise RuntimeError("Not docking: the controller does not drive the robot.")
        with self._state_lock:
            if self._charge_job == "dock":
                raise RuntimeError("Not docking: a dock is already under way.")
        refusal = self._dock_refusal()
        if refusal is not None:
            raise RuntimeError(f"Not docking: {refusal}.")
        with self._state_lock:
            self._charge_job = "dock"
            self._dock_entered = False
        self.goal.publish(cancel_goal(frame_id=WORLD_FRAME))
        try:
            failure, resume = self._watch_dock()
        finally:
            with self._status_changed:
                if self._charge_job == "dock":
                    self._charge_job = None
                self._status_changed.notify_all()
        if resume:
            # only once the dock job is over: standup() refuses while one is under way
            failure = f"{failure} {self._resume_navigation()}"
        logger.info(f"M20 dock: {failure or 'Docked and charging.'}")
        if failure is not None:
            raise RuntimeError(failure)

    def _watch_dock(self) -> tuple[str | None, bool]:
        """The dock's failure (None: charging), and whether to resume navigation after it."""
        # the settle lets an undock cancel the dock before it starts
        if self._wait_status(lambda _: self._charge_job != "dock", self.config.dock_settle_s):
            return "Docking cancelled before it started.", False
        self._send("dock_cmd", String("dock"))
        started_at = time.monotonic()
        error: str | None = None
        while True:
            self._wait_status(lambda _: self._charge_job != "dock", self.config.charge_poll_s)
            if self._charge_job != "dock":
                return "Docking cancelled by undock.", False
            status = self._charger()
            error = self._charge_error() or error
            if status is None:
                self._send("dock_cmd", String("cancel"))
                return "Docking failed: the robot stopped reporting its charge status.", False
            with self._state_lock:
                entered = self._dock_entered
            if status == CHARGE_CHARGING:
                return None, False
            failure = dock_failure(
                status,
                entered,
                time.monotonic() - started_at,
                start_timeout_s=self.config.dock_start_timeout_s,
                dock_timeout_s=self.config.dock_timeout_s,
            )
            if failure is None:
                continue
            if status in (CHARGE_ENTERING, CHARGE_ON_DOCK):
                self._send("dock_cmd", String("cancel"))
            detail = "" if error is None else f" ({error})"
            return f"Docking failed: {failure}{detail}.", True

    def _resume_navigation(self) -> str:
        """Navigation mode back once the robot is idle (idle switches it to Basic)."""
        if not self._wait_status(
            lambda _: self._charger() == CHARGE_IDLE, self.config.undock_timeout_s
        ):
            return "The robot did not return to idle, so navigation mode was not restored."
        with self._state_lock:
            state = self._status.get("state")
        if state != "RlControl":
            return "The robot is not standing. Call standup() before navigating."
        if not self.standup():
            return "The robot did not return to navigation mode. Call standup() before navigating."
        return "The robot is standing ready to navigate."

    @rpc
    def undock(self) -> None:
        """Leave the dock, stand ready to navigate; raises RuntimeError on failure."""
        if not self._can_sequence("undock"):
            raise RuntimeError("Not undocking: the controller does not drive the robot.")
        charger = self._charger()
        with self._status_changed:
            if self._charge_job == "undock":
                raise RuntimeError("Not undocking: an undock is already under way.")
            if self._charge_job == "dock":
                # a dock under way (or still settling) is cancelled by the undock
                self._charge_job = None
                self._status_changed.notify_all()
            elif charger == CHARGE_IDLE:
                return
            self._charge_job = "undock"
        try:
            if self._charger() != CHARGE_EXITING:
                self._send("dock_cmd", String("undock"))
            failure = self._watch_undock()
        finally:
            with self._status_changed:
                self._charge_job = None
                self._status_changed.notify_all()
        # only once the undock job is over: standup() refuses while one is under way
        if failure is None and not self.standup():
            failure = "Off the dock, but the robot did not stand ready to navigate."
        logger.info(f"M20 undock: {failure or 'Off the dock and ready to navigate.'}")
        if failure is not None:
            raise RuntimeError(failure)

    def _watch_undock(self) -> str | None:
        started_at = time.monotonic()
        while True:
            self._wait_status(lambda _: False, self.config.charge_poll_s)
            elapsed = time.monotonic() - started_at
            if elapsed >= CHARGE_COMMAND_GRACE_S:
                error = self._charge_error()
                if error is not None:
                    return f"Undocking failed: {error}."
                if self._charger() == CHARGE_IDLE:
                    return None
            if elapsed >= self.config.undock_timeout_s:
                return f"Undocking failed: not off the dock after {elapsed:.0f} s."

    @rpc
    def reset_joint_zero(self, joints: int | str | list[int] | None = None) -> int | str:
        """AutoSetHome's joints (-1 / "all", an index 0-15 or a list): 0 done, joint + 1 off zero, 0xe008 refused; no joints: a warning."""
        if joints is None:
            logger.warning(f"M20 {JOINT_ZERO_WARNING}")
            return JOINT_ZERO_WARNING
        args = _joint_zero_args(joints)
        if not self._can_sequence("reset_joint_zero"):
            raise RuntimeError("Joint zeroing needs the controller with the policy on.")
        with self._state_lock:
            before = self._status.get("joint_zero", {}).get("finished")
        if before is None:
            raise RuntimeError("Joint zeroing failed: the controller is not reporting its status.")
        self._send("motion_cmd", String(" ".join(["reset_joint_zero", *args])))

        if not self._wait_status(
            lambda s: bool(s.get("joint_zero", {}).get("finished", before) > before),
            self.config.joint_zero_timeout_s,
        ):
            raise RuntimeError(
                f"Joint zeroing: no result after {self.config.joint_zero_timeout_s:.0f} s."
            )
        with self._state_lock:
            code = int(self._status["joint_zero"]["last_code"])
        logger.info(f"M20 joint zeroing over: code {code:#x}")
        return code

    @rpc
    def cancel_dock(self) -> bool:
        """Stop a dock / undock where it is (zero velocity; lying stays lying)."""
        self._send("dock_cmd", String("cancel"))
        return True

    @rpc
    def charge_status(self) -> dict[str, Any]:
        """The docking sequence's latest status: phase, active, result, error, charging, packs_present,
        packs_charge_mos_on, retries, fine_point ({} before the controller has published one)."""
        with self._state_lock:
            return dict(self._dock_state)


class M20Controller(M20ControllerApi, NativeModule):
    """Joint state (1 kHz, URDF names), joint commands, both battery packs and, with the policy on, walking on cmd_vel."""

    config: M20ControllerConfig

    def _send(self, port: str, msg: Any) -> None:
        getattr(self, port).transport.publish(msg)

    def _watch(self, port: str, callback: Callable[[Any], None]) -> Callable[[], None]:
        # an Out's own subscribe() sees only this process's publishes; the native publishes on the transport
        transport = getattr(getattr(self, port), "_transport", None)
        if transport is None:
            return lambda: None
        return cast("Callable[[], None]", transport.subscribe(callback))

    def _collect_topics(self) -> dict[str, str]:
        # goal is published from Python only; the native refuses ports it doesn't declare
        topics = super()._collect_topics()
        topics.pop("goal", None)
        return topics


if TYPE_CHECKING:
    M20Controller()
