# Copyright 2025-2026 Dimensional Inc.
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

"""The G1 whole-body coordinator: standard task routing and latched-stop publication."""

from collections.abc import AsyncIterator, Callable
from contextlib import suppress
from dataclasses import dataclass, field, replace
import hashlib
import json
from pathlib import Path
import threading
import time
from typing import Annotated, Any, ClassVar, Protocol, runtime_checkable
import uuid

from reactivex.disposable import Disposable

from dimos.control.connection_source import PortMessage
from dimos.control.contract.limits import limits
from dimos.control.coordinator import ControlCoordinator, ControlCoordinatorConfig, TaskConfig
from dimos.control.policy_record import PolicyCommandRecord
from dimos.control.sonic.planner_module import SonicPlannerSpec
from dimos.control.task import ControlTask, CoordinatorState
from dimos.core.core import rpc
from dimos.core.introspection.module.info import ChoicesFrom
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.String import String
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.commissioning import StandBodySpec, StandPreview
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_history import PublishedControlFrame, PublishedControlHistory
from dimos.robot.unitree.g1.policy_handover import (
    MAX_EVIDENCE_AGE,
    HandoverSource,
    SimulatorHandoverEvidence,
    StationaryHandoverCandidate,
    screen_command,
)
from dimos.robot.unitree.g1.root_pose import CaptureClock
from dimos.robot.unitree.g1.support import G1SupportState
from dimos.robot.unitree.g1.workspace import WorkspaceEstimate
from dimos.sim2.clock import SensorClock
from dimos.sim2.devices import simulation_sensor_clock
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.spec.actions import Action, ActionContext, ActionProvider, ActionResult
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons
from dimos.utils.generic import high_rate_worker_gc, pin_worker, set_worker_nice


@runtime_checkable
class SensorTimeConsumer(Protocol):
    sensor_time: Callable[[], float]


@runtime_checkable
class LocomotionPlannerConsumer(Protocol):
    locomotion_planner: SonicPlannerSpec | None


@runtime_checkable
class WholeBodyPolicyTask(ControlTask, Protocol):
    @property
    def control_rate_hz(self) -> float: ...
    def can_command(self) -> bool: ...
    def latch_fault(self, reason: str) -> None: ...
    def status(self) -> dict[str, Any]: ...
    def start(self) -> bool: ...
    def stop(self) -> None: ...


class G1WholeBodyCoordinatorConfig(ControlCoordinatorConfig):
    control_cpu: int | tuple[int, ...] | None = None
    # Opt-in simulation qualification only. No models are loaded by default.
    # Candidates are preloaded before the tick starts, never registered as tasks.
    standby_tasks: list[TaskConfig] = field(default_factory=list)


@dataclass
class _StandbyPolicy:
    config: TaskConfig
    task: WholeBodyPolicyTask
    commands: frozenset[str]


@dataclass(frozen=True)
class _HandoverRequest:
    candidate: str
    evidence: SimulatorHandoverEvidence | None
    source: WholeBodyPolicyTask


@dataclass(frozen=True)
class _CommandProducer:
    task: str
    policy_type: str
    variant: str | None
    epoch: int


class G1WholeBodyCoordinator(ControlCoordinator):
    """Run a whole-body policy on the coordinator tick; connections own real/sim IO and watchdogs."""

    config: G1WholeBodyCoordinatorConfig
    dedicated_worker: ClassVar[bool] = True
    left_cartesian_command: In[PoseStamped]
    right_cartesian_command: In[PoseStamped]
    head_pose: In[PoseStamped]
    g1_joint_state: In[JointState]
    g1_imu: In[Imu]
    g1_odom: In[Odometry]
    g1_support_state: In[G1SupportState]
    object_contacts: In[KitchenFrame]
    workspace_estimate: In[WorkspaceEstimate]
    policy_command_record: Out[PolicyCommandRecord]
    g1_fault: In[String]
    body_tracking: In[BodyTrackingSnapshot]
    teleop_buttons: In[Buttons]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]
    teleop_control_command: In[String]
    teleop_status: Out[String]
    _whole_body_task: WholeBodyPolicyTask | None = None

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.control_history = PublishedControlHistory()
        # Lock order at publication: hardware -> intent -> task. Operator inputs
        # acquire intent -> task and never hardware; estop retains its existing
        # hardware publication fence. Core TickLoop and workers are unchanged.
        self._intent_lock = threading.RLock()
        self._standby: dict[str, _StandbyPolicy] = {}
        self._retired: list[WholeBodyPolicyTask] = []
        self._pending_handover: _HandoverRequest | None = None
        self._handover_status: dict[str, Any] = {"state": "idle", "reason": None}
        self._active_policy_type: str | None = None
        self._effort_bounds: tuple[float, ...] = ()
        self._command_producer: _CommandProducer | None = None
        self._record_session = uuid.uuid4().hex
        self._record_sequence = 0
        self._record_failures = 0
        self._record_error: str | None = None
        self._support: G1SupportState | None = None
        self._support_received = 0.0
        self._support_clock = CaptureClock()
        self._sensor_clock: SensorClock | None = None
        self._support_reason: str | None = (
            "No measured simulator support; enable contact_rate_hz on the body"
        )
        self._last_teleop_status_key: tuple[Any, ...] | None = None
        self._last_teleop_status_at = 0.0

    @rpc
    def on_system_modules(self, modules: list[Any]) -> None:
        if not any(t.params.get("simulation") for t in self.config.tasks):
            return
        clock = simulation_sensor_clock(modules)
        if clock is not None:
            self._sensor_clock = clock
            for task in self._tasks.values():
                if isinstance(task, SensorTimeConsumer):
                    task.sensor_time = clock.now

    def _sensor_time(self) -> float:
        return self._sensor_clock.now() if self._sensor_clock else time.time()

    @rpc
    def start(self) -> None:
        if self.config.control_cpu is not None:
            pin_worker(self.config.control_cpu)
            set_worker_nice(-10)
        super().start()
        if self.config.control_cpu is not None:
            # Re-apply after TickLoop and policy worker threads start.
            pin_worker(self.config.control_cpu)

    async def main(self) -> AsyncIterator[None]:
        if self.config.control_cpu is not None:
            pin_worker(self.config.control_cpu)
            set_worker_nice(-10)
        # A full collection in this dedicated worker can span a 50 Hz tick.
        with high_rate_worker_gc():
            yield

    def _connect_robots(self) -> None:
        super()._connect_robots()
        if (
            self.teleop_control_command.connection is not None
            or self.teleop_control_command._transport is not None
        ):
            self.register_disposable(
                Disposable(self.teleop_control_command.subscribe(self._on_teleop_control_command))
            )
        if self.config.standby_tasks:
            self.register_disposable(
                Disposable(self.g1_support_state.subscribe(self._observe_support))
            )
            self.register_disposable(
                Disposable(self.g1_joint_state.subscribe(self._observe_capture))
            )

    def _observe_capture(self, message: JointState) -> None:
        with self._intent_lock:
            self._support_clock.observe(message.ts, time.perf_counter())

    def _observe_support(self, message: G1SupportState) -> None:
        with self._intent_lock:
            if self.namespace and message.entity != self.namespace:
                self._support_reason = "Support belongs to another simulated robot"
                return
            if self._support is not None and message.ts <= self._support.ts:
                self._support_reason = "Support capture is duplicated or moved backwards"
                return
            self._support = message
            self._support_received = time.perf_counter()
            self._support_reason = message.reason

    def _measured_evidence(self, state: CoordinatorState) -> SimulatorHandoverEvidence:
        """Use measured contact/root capture age, never just delivery time."""
        support = self._support
        now = time.perf_counter()
        if support is None:
            raise ValueError(self._support_reason or "No measured simulator support")
        if support.reason or support.root_height is None or self._support_reason:
            raise ValueError(
                self._support_reason or support.reason or "Standing height unavailable"
            )
        age = self._support_clock.age(support.ts, now)
        if age is None or not 0 <= age <= MAX_EVIDENCE_AGE:
            raise ValueError("Support/root capture is missing, stale or ahead of joint feedback")
        # This qualifier requires simulator and coordinator clocks to agree.
        # Relative encoder age alone undercounts a backlog delaying both inputs.
        wall_age = self._sensor_time() - support.ts
        if not 0 <= wall_age <= MAX_EVIDENCE_AGE:
            raise ValueError("Support/root host-clock age is stale or unsynchronized")
        age = max(age, wall_age)
        if not 0 <= now - self._support_received <= MAX_EVIDENCE_AGE:
            raise ValueError("Support/root delivery expired")
        imu = state.sensors.readings["g1/imu"]
        quaternion = tuple(imu[k] for k in ("qw", "qx", "qy", "qz"))
        dot = abs(sum(a * b for a, b in zip(quaternion, support.quaternion_wxyz, strict=True)))
        if dot < 0.99875:  # <=0.1rad orientation disagreement across capture instants.
            raise ValueError("Measured support root and policy IMU orientations disagree")
        reference = (
            0.0,
            0.0,
            support.root_height,
            *quaternion,
            *(state.joints.joint_positions[n] for n in G1_JOINT_NAMES),
        )
        return SimulatorHandoverEvidence(
            captured_at=now - age,
            reference_qpos=reference,
            root_height=support.root_height,
            root_speed=support.root_speed,
            left_support_n=support.left_support_n,
            right_support_n=support.right_support_n,
            nonfoot_contact_n=support.nonfoot_contact_n,
        )

    def _create_task_from_config(self, cfg: TaskConfig) -> ControlTask:
        task = super()._create_task_from_config(cfg)
        if isinstance(task, WholeBodyPolicyTask):
            if self._whole_body_task is not None:
                raise ValueError("The G1 must have exactly one whole-body policy")
            if task.control_rate_hz != self.config.tick_rate:
                raise ValueError("Whole-body policy tick_rate must match the coordinator clock")
            self._whole_body_task = task
            self._active_policy_type = cfg.type
            self._command_producer = _CommandProducer(
                cfg.name,
                cfg.type,
                cfg.params.get("variant"),
                0 if self._command_producer is None else self._command_producer.epoch + 1,
            )
        return task

    def _setup_from_config(self) -> None:
        if self.config.standby_tasks:
            if (
                len(self.config.tasks) != 1
                or self.config.tasks[0].type != "g1_sonic_wbc"
                or not self.config.tasks[0].params.get("simulation")
                or len(self.config.connections) != 1
                or "g1_motor_command" not in self.outputs
            ):
                raise ValueError("Standby qualification requires one simulated SONIC motor owner")
            for cfg in self.config.standby_tasks:
                if (
                    cfg.type != "g1_humanoid_gpt"
                    or not cfg.params.get("simulation")
                    or cfg.params.get("auto_arm", False)
                    or not cfg.params.get("auto_dry_run", True)
                ):
                    raise ValueError("Only unarmed dry-run simulated HGPT standby is supported")
            names = [cfg.name for cfg in self.config.standby_tasks]
            if len(set(names)) != len(names):
                raise ValueError("Standby names must be unique")
            bounds = limits(self.config.connections[0])
            effort = [bounds[f"{name}/effort"] for name in G1_JOINT_NAMES]
            if any(b.lo is None or b.hi is None or not b.lo < 0 < b.hi for b in effort):
                raise ValueError("Handover requires declared bidirectional effort limits")
            self._effort_bounds = tuple(
                min(-b.lo, b.hi) for b in effort if b.lo is not None and b.hi is not None
            )
        super()._setup_from_config()
        try:
            for cfg in self.config.standby_tasks:
                active = self.config.tasks[0]
                # Preserve the task/RPC address through the transfer. The choice
                # label is cfg.name; only one task ever occupies active.name.
                prepared_cfg = replace(cfg, name=active.name, priority=active.priority)
                candidate = super()._create_task_from_config(prepared_cfg)
                if not isinstance(candidate, StationaryHandoverCandidate) or not isinstance(
                    candidate, WholeBodyPolicyTask
                ):
                    raise TypeError("Candidate lacks the stationary transfer lifecycle")
                standby = _StandbyPolicy(prepared_cfg, candidate, self._commands_for(cfg.type))
                self._standby[cfg.name] = standby
                # Validate routes now without registering/subscribing the standby.
                with self._task_lock:
                    original = self._routes
                    self._routes = {}
                    try:
                        self._register_routes(candidate, cfg.type, cfg.stream_bind)
                        if not set(self._routes) <= set(original):
                            raise ValueError(
                                "Standby requires inputs absent from the source routes"
                            )
                    finally:
                        self._routes = original
                candidate.start()
        except Exception:
            for standby in self._standby.values():
                with suppress(Exception):
                    standby.task.stop()
            self._standby.clear()
            for task in self._tasks.values():
                if isinstance(task, WholeBodyPolicyTask):
                    with suppress(Exception):
                        task.stop()
            raise

    @rpc
    def list_policy_choices(self) -> list[str]:
        """Return preloaded destinations for the supported source policy."""
        with self._intent_lock:
            return list(self._standby) if self._active_policy_type == "g1_sonic_wbc" else []

    @rpc
    def request_policy_switch(
        self, candidate: Annotated[str, ChoicesFrom("list_policy_choices")]
    ) -> bool:
        """Request a stationary unloaded simulation transfer; inspect policy_handover_status.

        The next publication validates measured support, root, history and the
        complete destination command. Rejections leave the current owner active.
        No hardware or loaded/moving transfer is qualified by this interface.
        """
        self._queue_handover(candidate, None)
        return True

    def queue_simulator_handover(self, candidate: str, evidence: SimulatorHandoverEvidence) -> None:
        """Internal isolated-evaluator API; operator RPCs cannot supply contact evidence."""
        self._queue_handover(candidate, evidence)

    def _queue_handover(self, candidate: str, evidence: SimulatorHandoverEvidence | None) -> None:
        with self._intent_lock, self._task_lock:
            if self._pending_handover is not None:
                raise ValueError("A handover is already pending")
            if self._active_policy_type != "g1_sonic_wbc" or candidate not in self._standby:
                raise ValueError("Only preloaded SONIC to HGPT simulation transfer is supported")
            if (
                self._tasks_estopped
                or self._whole_body_task is None
                or not self._whole_body_task.can_command()
            ):
                raise ValueError("Source is stopped, faulted or not ready")
            self._pending_handover = _HandoverRequest(candidate, evidence, self._whole_body_task)
            self._handover_status = {"state": "pending", "candidate": candidate, "reason": None}

    def _cancel_handover(self, reason: str) -> None:
        with self._intent_lock:
            if self._pending_handover is not None:
                self._pending_handover = None
                self._handover_status.update(state="cancelled", reason=reason)

    @rpc
    def policy_handover_status(self) -> dict[str, Any]:
        """Report transfer state and the measured support capture age."""
        with self._intent_lock:
            age = (
                self._support_clock.age(self._support.ts, time.perf_counter())
                if self._support
                else None
            )
            return {
                **self._handover_status,
                "active_policy": self._active_policy_type,
                "standby": list(self._standby),
                "support": {
                    "capture_time_s": self._support.ts if self._support else None,
                    "capture_age_ms": age * 1000 if age is not None else None,
                    "host_capture_age_ms": (self._sensor_time() - self._support.ts) * 1000
                    if self._support
                    else None,
                    "reason": self._support_reason,
                    "measurement_source": "simulator_truth",
                },
                "scope": "stationary unloaded simulation; only preloaded SONIC to HGPT",
            }

    def _dispatch(self, stream: str, msg: Any) -> None:
        # Enter the same publication fence as Desktop before waiting on any
        # operator or task lock. Inference may still be producing a command.
        if stream == "teleop_buttons" and isinstance(msg, Buttons) and msg.all_face_buttons:
            if not self._estopped:
                self.set_estop(True)
            return
        # Measurements don't cancel a handover. Let the coordinator timestamp
        # them before waiting on a busy control tick, independently of RPCs
        # and operator inputs. The normal task lock still protects dispatch.
        if stream in {
            "g1_joint_state",
            "g1_imu",
            "g1_odom",
            "workspace_estimate",
            "object_contacts",
        }:
            super()._dispatch(stream, msg)
            return
        with self._intent_lock:
            # Neutral heartbeats and unselected tracking observations must not
            # make the finite-choice RPC impossible to use from a connected XR
            # session. Actual drive/buttons/joint intent still cancels it.
            neutral = (
                (isinstance(msg, Twist) and not any((*msg.linear, *msg.angular)))
                or (isinstance(msg, Buttons) and msg.data == 0)
                or stream
                in {
                    "head_pose",
                    "left_cartesian_command",
                    "right_cartesian_command",
                    "body_tracking",
                }
            )
            if not neutral:
                self._cancel_handover(f"Operator input on {stream}")
            super()._dispatch(stream, msg)
            if stream == "teleop_buttons" and time.monotonic() - self._last_teleop_status_at >= 0.15:
                self._publish_teleop_status()

    @rpc
    def task_invoke(self, task_name: str, method: str, kwargs: dict[str, Any] | None = None) -> Any:
        with self._intent_lock:
            if method != "status" and not method.startswith("list_"):
                self._cancel_handover(f"Operator task command {method}")
            return super().task_invoke(task_name, method, kwargs)

    @rpc
    def set_activated(self, engaged: bool) -> None:
        with self._intent_lock:
            self._cancel_handover("Operator activation changed")
            super().set_activated(engaged)
            self._publish_teleop_status(force=True)

    @rpc
    def set_dry_run(self, enabled: bool) -> None:
        with self._intent_lock:
            self._cancel_handover("Operator dry-run changed")
            super().set_dry_run(enabled)
            self._publish_teleop_status(force=True)

    @rpc
    def remove_task(self, task_name: str) -> bool:
        """Removing the motor owner also stops its native policy resources."""
        with self._hardware_lock, self._intent_lock:
            self._cancel_handover("Control task removed")
            task = self.get_task(task_name)
            removed = super().remove_task(task_name)
            if removed and task is self._whole_body_task:
                self._whole_body_task = None
                self._active_policy_type = None
                self.control_history.clear("Control task removed")
                assert isinstance(task, WholeBodyPolicyTask)
                task.stop()
            return removed

    @rpc
    def reset_runtime_state(self, reactivate: bool | None = None) -> dict[str, bool]:
        with self._intent_lock:
            self._cancel_handover("Runtime reset")
            self.control_history.clear("Runtime reset")
            self._support = None
            self._support_clock = CaptureClock()
            self._support_reason = "Runtime reset; awaiting fresh support"
            return super().reset_runtime_state(reactivate)

    def _try_handover(self, robot: str, values: dict[str, float]) -> bool:
        """Called under the existing hardware fence; True means output handled."""
        with self._intent_lock, self._task_lock:
            request = self._pending_handover
            if request is None:
                return False
            self._pending_handover = None
            standby = self._standby[request.candidate]
            candidate = standby.task
            assert isinstance(candidate, StationaryHandoverCandidate)
            source = self._whole_body_task
            try:
                if (
                    source is not request.source
                    or source is None
                    or self._tasks.get(candidate.name) is not source
                    or not source.can_command()
                    or self._estopped
                ):
                    raise ValueError("Source changed, faulted or stopped")
                if not isinstance(source, HandoverSource):
                    raise ValueError("Source does not support motor ownership retirement")
                state = getattr(source, "last_control_state", None)
                if not isinstance(state, CoordinatorState):
                    raise ValueError("Source has no computed state")
                now = time.perf_counter()
                frame = PublishedControlFrame.capture(state, values, now)
                evidence = request.evidence or self._measured_evidence(state)
                evidence.validate(frame, now)
                status = source.status()
                if status.get("reference_source") in ("webxr", "stream"):
                    raise ValueError(
                        "Leave XR pose tracking or streamed motion before a stationary policy switch"
                    )
                if status.get("speed", 0) != 0:
                    raise ValueError("Release drive input before a stationary policy switch")
                if status.get("control_state") != "control" or status.get("dry_run"):
                    raise ValueError("Source must be armed and controlling")
                primed = candidate.prepare_stationary_handover(
                    self.control_history, list(evidence.reference_qpos), state.t_now
                )
                output = candidate.preview_stationary_handover(state)
                if output.positions is None or output.joint_names != G1_JOINT_NAMES:
                    raise ValueError("Candidate must control all 29 G1 positions")
                incoming = self._connections[robot].command(
                    {
                        name: (output.motor_command(index), output.mode)
                        for index, name in enumerate(output.joint_names)
                    }
                )
                # Validate through the existing connection encoder before any
                # publication, including all limits and all five motor fields.
                self._connections[robot].command_messages(incoming, time.time())
                now = time.perf_counter()
                candidate_frame = PublishedControlFrame.capture(state, incoming, now)
                evidence.validate(candidate_frame, now)
                previous = self.control_history.recent(1, now)[-1]
                metrics = screen_command(previous, candidate_frame, self._effort_bounds)
                if not source.can_command() or self._estopped:
                    raise ValueError("Source stopped during candidate inference")
                # Construct replacement routing before the irreversible publish.
                original_routes = self._routes
                self._routes = {
                    port: [entry for entry in entries if entry[0] is not source]
                    for port, entries in original_routes.items()
                }
                try:
                    self._register_routes(
                        standby.task, standby.config.type, standby.config.stream_bind
                    )
                    replacement_routes = self._routes
                finally:
                    self._routes = original_routes
            except Exception as error:
                candidate.cancel_stationary_handover()
                self._handover_status.update(state="rejected", reason=str(error))
                state = getattr(source, "last_control_state", None)
                if (
                    isinstance(state, CoordinatorState)
                    and time.perf_counter() - state.t_now > MAX_EVIDENCE_AGE
                ):
                    self.control_history.clear("Handover evaluation exceeded observation deadline")
                    return True  # Never publish an expired source command as fallback.
                return False
            try:
                # Exactly one complete motor message at the transfer boundary.
                previous_producer = self._command_producer
                assert previous_producer is not None
                self._command_producer = _CommandProducer(
                    candidate.name,
                    standby.config.type,
                    standby.config.params.get("variant"),
                    previous_producer.epoch + 1,
                )
                super()._publish_command(robot, incoming)
            except Exception:
                self._command_producer = previous_producer
                candidate.cancel_stationary_handover()
                self.control_history.clear("Handover motor publication failed")
                # A publisher exception cannot prove that nothing was sent.
                # Keep the source registered, but latch the shared stop instead
                # of resuming it with uncertain actuator/history state. Both
                # standard stop flags are changed under their owning locks.
                self._estopped = True
                self._tasks_estopped = True
                reason = "Handover publication failed; delivery uncertain; restart stack"
                source.latch_fault(reason)
                standby.task.latch_fault(reason)
                self._handover_status.update(state="fault", reason=reason)
                raise
            candidate.accept_stationary_handover()
            old = self._tasks[candidate.name]
            self._tasks[candidate.name] = standby.task
            self._routes = replacement_routes
            self._task_commands[candidate.name] = standby.commands
            assert isinstance(standby.task, WholeBodyPolicyTask)
            self._whole_body_task = standby.task
            self._active_policy_type = standby.config.type
            assert isinstance(old, WholeBodyPolicyTask)
            self._retired.append(old)
            # Keep source model teardown off the publication path; stop() owns
            # its resources. It has no route, task slot or actuator ownership.
            source.release_motor_ownership()
            del self._standby[request.candidate]
            self.control_history.append(
                id(standby.task),
                PublishedControlFrame.capture(state, incoming, time.perf_counter()),
            )
            self._handover_status.update(
                state="committed", reason=None, primed_frames=primed, **metrics
            )
            return True

    def _publish_command(self, robot: str, values: dict[str, float]) -> None:
        # Ordinary coordinator fallback holds must not keep the connection's
        # deadman alive after a whole-body policy fault, stop or preemption.
        if self.config.standby_tasks and self._try_handover(robot, values):
            return
        task = self._whole_body_task
        if task is None or not task.can_command() or self._estopped:
            self.control_history.clear("Whole-body motor publication suppressed")
            return
        try:
            super()._publish_command(robot, values)
        except Exception:
            self.control_history.clear("Motor publication failed")
            raise
        # Capture the state actually passed to compute(), not a newer connection
        # reading that may have arrived while inference was running. A completed
        # publication, not a proposed task output, advances this history.
        state = getattr(task, "last_control_state", None)
        if not isinstance(state, CoordinatorState):
            self.control_history.clear("Policy has no associated computed feedback")
            return
        try:
            frame = PublishedControlFrame.capture(state, values, time.perf_counter())
        except (KeyError, ValueError) as error:
            self.control_history.clear(f"Incomplete motor history: {error}")
            return
        self.control_history.append(id(task), frame)

    @rpc
    def control_history_status(self) -> dict[str, int | float | str | None]:
        """Report availability of measured feedback paired with complete motor publications."""
        return self.control_history.status(time.perf_counter())

    def _command_published(self, robot: str, out: PortMessage) -> None:
        producer = self._command_producer
        if producer is None:
            return
        self._record_sequence += 1
        try:
            message = out.message
            timestamp = message.timestamp if isinstance(message, MotorCommandArray) else message.ts
            record = PolicyCommandRecord(
                ts=timestamp,
                session=self._record_session,
                sequence=self._record_sequence,
                epoch=producer.epoch,
                robot=robot,
                task=producer.task,
                policy_type=producer.policy_type,
                variant=producer.variant,
                command_port=out.port,
                command_type=f"{type(message).__module__}.{type(message).__qualname__}",
                command_sha256=hashlib.sha256(message.lcm_encode()).hexdigest(),
                timing=getattr(self._whole_body_task, "last_policy_timing", None),
            )
            self.policy_command_record.publish(record)
            self._record_error = None
        except Exception as error:
            # Telemetry failure cannot turn a completed motor write into a
            # failed transfer or cause a second actuator command.
            self._record_failures += 1
            self._record_error = str(error)
        self._publish_teleop_status()

    def _publish_teleop_status(
        self, *, force: bool = False, action_error: str | None = None
    ) -> None:
        try:
            task = self._whole_body_task
            now = time.monotonic()
            if task is None:
                payload = {
                    "type": "teleop_status",
                    "control_state": "stopped",
                    "dry_run": True,
                    "estopped": bool(self._estopped),
                    "webxr_mode": "planner",
                    "webxr_reason": "No whole-body task active",
                    "fault_reason": None,
                    "action_error": action_error,
                }
            else:
                snap = task.status()
                webxr = snap.get("webxr") or {}
                control_state = str(snap.get("control_state", "unknown"))
                if control_state == "unarmed" and snap.get("arm_pending"):
                    control_state = "initializing"
                payload = {
                    "type": "teleop_status",
                    "control_state": control_state,
                    "dry_run": bool(snap.get("dry_run", True)),
                    "estopped": bool(self._estopped),
                    "webxr_mode": str(webxr.get("mode", "planner")),
                    "webxr_reason": webxr.get("reason"),
                    "fault_reason": snap.get("fault_reason"),
                    "action_error": action_error,
                }
            key = (
                payload["control_state"],
                payload["dry_run"],
                payload["estopped"],
                payload["webxr_mode"],
                payload["webxr_reason"],
                payload["fault_reason"],
                payload["action_error"],
            )
            if (
                not force
                and key == self._last_teleop_status_key
                and now - self._last_teleop_status_at < 0.25
            ):
                return
            self._last_teleop_status_key = key
            self._last_teleop_status_at = now
            self.teleop_status.publish(String(data=json.dumps(payload, separators=(",", ":"))))
        except Exception:
            pass

    def _on_teleop_control_command(self, msg: String) -> None:
        """Handle explicit UI lifecycle actions (Activate/Disarm/Stop/E-Stop) from native teleop."""
        try:
            parsed = json.loads(msg.data)
            action = str(parsed.get("action", "")) if isinstance(parsed, dict) else ""
        except ValueError:
            return
        if action == "status":
            self._publish_teleop_status(force=True)
            return
        if action == "estop":
            self.set_estop(True)
            return
        action_error: str | None = None
        try:
            with self._intent_lock:
                task = self._whole_body_task
                if task is None:
                    raise RuntimeError("No whole-body policy task is active")
                task_name = task.name
                snap = task.status()
                state = str(snap.get("control_state", ""))
                dry_run = bool(snap.get("dry_run", True))
                arm_pending = bool(snap.get("arm_pending", False))
            if action == "activate":
                if state == "unarmed" and not arm_pending:
                    if "activate" in self._task_commands.get(task_name, frozenset()):
                        accepted = self.task_invoke(task_name, "activate")
                        if accepted is False:
                            action_error = (
                                str(task.status().get("fault_reason") or "")
                                or "Activation rejected — check robot feedback or stand preview"
                            )
                    else:
                        self.set_activated(True)
                        self.set_dry_run(False)
                elif (state in ("initializing", "control") or arm_pending) and dry_run:
                    self.set_dry_run(False)
            elif action == "arm_dry_run":
                if not dry_run:
                    self.set_dry_run(True)
                self.set_activated(True)
            elif action == "disarm":
                self.set_activated(False)
            elif action == "stop_motion":
                if "stop_motion" in self._task_commands.get(task_name, frozenset()):
                    self.task_invoke(task_name, "stop_motion")
                else:
                    stop_fn = getattr(task, "stop_motion", None)
                    if callable(stop_fn):
                        stop_fn()
        except Exception as exc:
            action_error = str(exc)
        self._publish_teleop_status(force=True, action_error=action_error)

    @rpc
    def policy_recording_status(self) -> dict[str, int | str | None]:
        """Report provenance publications; recording/delivery still require verification."""
        with self._hardware_lock:
            return {
                "session": self._record_session,
                "commands_observed": self._record_sequence,
                "metadata_publication_failures": self._record_failures,
                "last_error": self._record_error,
            }

    @rpc
    def set_estop(self, estopped: bool) -> bool:
        """Apply the shared emergency stop and invalidate transfer history on stop."""
        result = super().set_estop(estopped)
        if estopped:
            self._cancel_handover("Emergency stop")
            self.control_history.clear("Emergency stop")
        self._publish_teleop_status(force=True)
        return result

    @rpc
    def stop(self) -> None:
        """Stop the coordinator and discard its published control history."""
        self._cancel_handover("Coordinator stopped")
        errors = []
        try:
            super().stop()
        except Exception as error:
            errors.append(error)
        # ControlCoordinator stops scheduling; this subclass owns the native
        # policies it loaded, including standbys and retired sources.
        tasks = [*self._retired, *(s.task for s in self._standby.values()), *self._tasks.values()]
        for task in tasks:
            if isinstance(task, WholeBodyPolicyTask):
                try:
                    task.stop()
                except Exception as error:
                    errors.append(error)
        self._standby.clear()
        self._retired.clear()
        self.control_history.clear("Coordinator stopped")
        if errors:
            raise ExceptionGroup("Stopping G1 policies failed", errors)

    async def handle_g1_fault(self, msg: String) -> None:
        if self._whole_body_task is not None:
            self._whole_body_task.latch_fault(msg.data)
        self.set_estop(True)


class G1PositionCoordinator(G1WholeBodyCoordinator):
    g1_position_command: Out[JointState]


class G1MotorCoordinator(G1WholeBodyCoordinator):
    g1_motor_command: Out[MotorCommandArray]


@runtime_checkable
class DrivePreview(Protocol):
    def previewing_drive(self) -> bool: ...


@runtime_checkable
class GripperPolicyTask(Protocol):
    def can_command_gripper(self, source: str) -> bool: ...


@runtime_checkable
class BodyStateSource(Protocol):
    def body_state(self, now: float) -> BodyState: ...


class G1Dex1MotorCoordinatorConfig(G1WholeBodyCoordinatorConfig):
    # An explicit launch selection, never obtained from a scene or a client.
    tote_action_bundle: Path | None = None


class G1Dex1MotorCoordinator(G1MotorCoordinator):
    """The same coordinator with declared Dex1 connection ports on both wrists."""

    config: G1Dex1MotorCoordinatorConfig
    motor_preview: Out[MotorCommandArray]
    stand_body: StandBodySpec | None = None
    locomotion_planner: SonicPlannerSpec | None = None
    body_state: Out[BodyState]
    body_target: In[BodyTarget]
    left_dex1_position_command: Out[JointState]
    right_dex1_position_command: Out[JointState]
    left_dex1_joint_state: In[JointState]
    right_dex1_joint_state: In[JointState]

    def _create_task_from_config(self, cfg: TaskConfig) -> ControlTask:
        bundle = self.config.tote_action_bundle
        if bundle is not None:
            if (
                len(self.config.tasks) != 1
                or cfg.type != "g1_holosoma"
                or not cfg.params.get("interactive_kitchen")
            ):
                raise ValueError("A tote action bundle requires one interactive Holosoma task")
            if "tote_action_bundle" in cfg.params:
                raise ValueError("Select the tote action bundle in one place")
            cfg = replace(cfg, params={**cfg.params, "tote_action_bundle": bundle})
        task = super()._create_task_from_config(cfg)
        if isinstance(task, LocomotionPlannerConsumer):
            task.locomotion_planner = self.locomotion_planner
        preview = getattr(task, "preview", None)
        if isinstance(preview, StandPreview):
            preview.body = self.stand_body
        return task

    @rpc
    def task_invoke(self, task_name: str, method: str, kwargs: dict[str, Any] | None = None) -> Any:
        """A hardware ownership query can take many ticks. Never wait for it under a tick lock."""
        if method != "activate":
            return super().task_invoke(task_name, method, kwargs)
        with self._intent_lock, self._task_lock:
            task = self._tasks.get(task_name)
            preview = getattr(task, "preview", None)
            if task is not None and isinstance(preview, StandPreview):
                if preview.checking:
                    return False
                if preview.blocked(time.perf_counter()) or not getattr(task, "dry_run", False):
                    return self._invoke_declared(task, task_name, method, dict(kwargs or {}))
                body = preview.body
                generation = preview.generation
                preview.checking = True
        if task is None or not isinstance(preview, StandPreview):
            return super().task_invoke(task_name, method, kwargs)
        assert body is not None

        # A concurrent stop, re-arm or invalid sample must invalidate the
        # check, even if a new preview is already ready when it returns.
        problem = None
        try:
            body.prepare_supported_stand()
        except Exception as error:
            problem = f"Standing authorization rejected: {error}"
        with self._intent_lock, self._task_lock:
            preview.checking = False
            if self._tasks.get(task_name) is not task or generation != preview.generation:
                return False
            if problem is not None:
                preview.reset(problem)
                return False
            self._cancel_handover("Operator activation changed")
            preview.verified = True
            try:
                # The declared command rechecks phase, body, age and pose
                # under the same lock as arbitration and publication.
                return self._invoke_declared(task, task_name, method, dict(kwargs or {}))
            finally:
                preview.verified = False

    def _action_owner(self) -> ActionProvider:
        if not isinstance(self._whole_body_task, ActionProvider):
            raise ValueError("This policy does not supply contextual actions")
        return self._whole_body_task

    @rpc
    def action_context(self) -> ActionContext:
        """Read the action offers and last measured outcome from the active policy."""
        with self._intent_lock:
            # The observer can start before task registration or stay up
            # while the policy is stopped. Neither state offers motion.
            if self._whole_body_task is None:
                return ActionContext(
                    revision="no-policy",
                    frame_id="",
                    source="unavailable",
                    state="waiting",
                    detail="Waiting for an active whole-body policy",
                    offers=(),
                )
            return self._action_owner().action_context()

    @rpc
    def start_action(self, action: Action, revision: str) -> ActionResult:
        """Request a bound action from the active policy."""
        with self._intent_lock:
            return self._action_owner().start_action(Action.model_validate(action), revision)

    @rpc
    def cancel_action(self, action_id: str) -> ActionResult:
        """Cancel only the identified action."""
        with self._intent_lock:
            return self._action_owner().cancel_action(action_id)

    def _publish_body_state(self) -> None:
        task = self._whole_body_task
        if isinstance(task, BodyStateSource):
            self.body_state.publish(task.body_state(time.perf_counter()))

    @rpc
    def set_estop(self, estopped: bool) -> bool:
        result = super().set_estop(estopped)
        if estopped:
            self._publish_body_state()
        return result

    def _command_published(self, robot: str, out: PortMessage) -> None:
        # This stream joins body-policy inference to body motor commands.
        # Hands have separately recorded position-command streams; publishing
        # three records per tick here coalesces away body provenance.
        if robot not in {"left_dex1", "right_dex1"}:
            super()._command_published(robot, out)
            self._publish_body_state()

    def _publish_command(self, robot: str, values: dict[str, float]) -> None:
        if robot in {"left_dex1", "right_dex1"}:
            task = self._whole_body_task
            if isinstance(task, GripperPolicyTask) and task.can_command_gripper(robot):
                # The ordinary hardware fence, shared stop and connection
                # watchdog still apply. Hand writes are not body-policy history.
                ControlCoordinator._publish_command(self, robot, values)
            return
        task = self._whole_body_task
        if robot == "g1" and isinstance(task, DrivePreview) and task.previewing_drive():
            if not self._estopped:
                for out in self._connections[robot].command_messages(values, time.time()):
                    if isinstance(out.message, MotorCommandArray):
                        self.motor_preview.publish(out.message)
            return
        super()._publish_command(robot, values)
