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

"""Group-native motion planning and execution RPC module."""

from __future__ import annotations

import asyncio
from collections.abc import Callable, Iterator, Mapping, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, replace
from importlib import import_module
import itertools
import math
import threading
import time
import traceback
from typing import Any, Literal, TypeAlias, get_type_hints

import numpy as np
from pydantic import Field, TypeAdapter, model_validator
from reactivex.disposable import Disposable
from scipy.spatial.transform import Rotation

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.components import TaskName
from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import (
    GuardStop,
    StopReason,
    TrajectoryGuards,
)
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.manipulation.execution_manager import PlanExecutionManager
from dimos.manipulation.grasp_verification import (
    GraspVerificationConfig,
    GripperSettle,
    await_gripper_settle,
    drop_floor,
    grasp_failure,
    open_failure,
    stopped_on_object,
)
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    ManipulationSnapshot,
    MovePath,
    MoveResult,
    ObjectBox,
    OperationStatus,
    PlannedPath,
    PlanningGroupInfo,
    PlanningGroupState,
    PlanResult,
    PlanStatus,
)
from dimos.manipulation.planning.backends.motion_backend import MotionBackend
from dimos.manipulation.planning.factory import WorldBackend, create_motion_backend
from dimos.manipulation.planning.groups.models import PlanningGroup, PlanningGroupSelection
from dimos.manipulation.planning.groups.utils import (
    filter_joint_state_to_selected_joints,
    normalize_joint_target,
)
from dimos.manipulation.planning.kinematics.config import (
    ManipulationKinematicsConfig,
    PinkKinematicsConfig,
)
from dimos.manipulation.planning.monitor.world_monitor import WorldMonitor
from dimos.manipulation.planning.planners.config import (
    CartesianPathConfig,
    ManipulationPlannerConfig,
    RRTConnectPlannerConfig,
)
from dimos.manipulation.planning.planners.roboplan_config import RoboPlanPlannerConfig
from dimos.manipulation.planning.spec.config import RobotModelConfig, StaticObstacle
from dimos.manipulation.planning.spec.enums import IKStatus, ObstacleType, PlanningStatus
from dimos.manipulation.planning.spec.models import (
    DEFAULT_OBSTACLE_RGBA,
    CartesianTarget,
    GeneratedPlan,
    IKResult,
    Obstacle,
    PlanningGroupID,
)
from dimos.manipulation.planning.trajectory_generator.config import (
    TrajectoryParametrizationConfig,
)
from dimos.manipulation.planning.trajectory_generator.joint_trajectory_generator import (
    trapezoidal_time,
)
from dimos.manipulation.planning.trajectory_generator.parametrizer import (
    TrajectoryParametrizationError,
)
from dimos.manipulation.visualization.config import (
    ManipulationVisualizationConfig,
    NoManipulationVisualizationConfig,
)
from dimos.manipulation.visualization.factory import create_manipulation_visualization
from dimos.manipulation.visualization.operator import ManipulationOperator
from dimos.mapping.pointclouds.box_filter_spec import PointCloudBoxFilterSpec, RidingBoxFilterSpec
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.perception.experimental.object import Object as DetObject
from dimos.robot.assets.model import JointDescription
from dimos.utils.logging_config import setup_logger
from dimos.utils.transform_utils import matrix_to_pose, pose_to_matrix

logger = setup_logger()

TARGET = "scene/target"
HELD = "scene/held"

ModelInfoValue: TypeAlias = (
    str | bool | float | list[str] | list[float] | list[PlanningGroupInfo] | None
)
ModelInfoPayload: TypeAlias = dict[str, ModelInfoValue]

ObstacleShape: TypeAlias = Literal["box", "sphere", "cylinder", "mesh"]

# One stable id for the mapped workspace: every map message is complete, so it
# replaces this obstacle rather than adding another.
VOXEL_MAP_OBSTACLE_ID = "mapping/voxel-map"

# Odometry older than this (seconds) leaves the planar base joints out of the
# model state, so a joint reading arriving then is incomplete and skipped.
BASE_POSE_MAX_AGE = 1.0
#: A holding gripper read this much more open than where it settled holds nothing any more.
_HELD_OPEN_MARGIN = 0.1

_SHAPE_TO_OBSTACLE_TYPE: dict[str, ObstacleType] = {
    "box": ObstacleType.BOX,
    "sphere": ObstacleType.SPHERE,
    "cylinder": ObstacleType.CYLINDER,
    "mesh": ObstacleType.MESH,
}


class ManipulationModuleConfig(ModuleConfig):
    """Configuration for ManipulationModule."""

    model: RobotModelConfig
    planning_timeout: float = 10.0
    world_backend: WorldBackend = "roboplan"
    visualization: ManipulationVisualizationConfig = Field(
        default_factory=NoManipulationVisualizationConfig
    )
    planner: ManipulationPlannerConfig = Field(
        default_factory=RoboPlanPlannerConfig,
        description=(
            "Joint planner. Omit to use roboplan with RoboPlanWorld or rrt_connect with DrakeWorld."
        ),
    )
    trajectory_parametrization: TrajectoryParametrizationConfig | None = Field(
        default=None,
        description=(
            "Path parametrizer selected at startup. Omit to use roboplan_toppra "
            "with RoboPlanWorld or simple_trapezoid with DrakeWorld."
        ),
    )
    kinematics: ManipulationKinematicsConfig = Field(default_factory=PinkKinematicsConfig)
    # Floor plane Z height (meters). When set, a box obstacle is added at startup
    # to prevent the planner from routing trajectories below this height.
    # Set to None to disable.
    floor_z: float | None = None
    # ignore_object / hold_object: the voxel map cut past an object's box, metres;
    # wider when held, since the grasp can shift it
    object_cut_margin_m: float = 0.02
    object_hold_margin_m: float = 0.03
    # hold_object: the carried box starts this far above the surface, not touching it
    object_hold_clearance_m: float = 0.01
    # Fixed mount edges published alongside the robot's own TF, for rigs bolted
    # to a link the model already publishes -- an eye-in-hand camera, say. One
    # publisher for the whole chain: a second module publishing the mount at its
    # own rate leaves the two edges of one chain stamped up to a period apart.
    static_transforms: list[Transform] = Field(default_factory=list)
    # Publish the robot's TF from every joint state, stamped with its time, instead of from
    # a 10 Hz wall-clock thread: a stepped simulator's every step then has its poses, and a
    # lookup at a camera image's stamp finds the arm where it was for that picture.
    tf_per_reading: bool = False
    # Frame the voxel_map port's clouds must already be expressed in.
    world_frame: str = "world"
    # Edge length of a voxel_map cell (meters). Must match the mapper's
    # voxel_size, or the octree will not line up with what was mapped.
    voxel_map_resolution: float = Field(default=0.05, gt=0.0)
    default_speed_scale: float = Field(default=1.0, gt=0.0, le=1.0)
    linear_speed_scale: float = Field(default=0.5, gt=0.0, le=1.0)
    execution_timeout: float = Field(default=60.0, gt=0.0)
    # Trajectory task -> the joints it drives. Empty means the joint trajectory
    # task drives every model joint; joints no task is bound to are preview-only.
    trajectory_tasks: dict[str, list[str]] = Field(default_factory=dict)
    # Planning group -> complete coordinator task name for its scalar gripper.
    gripper_tasks: dict[PlanningGroupID, TaskName] = Field(default_factory=dict)
    # Timing and stop rules of straight-line (Cartesian) moves: move_linear, move_to_pose.
    cartesian_path: CartesianPathConfig = Field(default_factory=CartesianPathConfig)
    # Obstacles in the planning world from the start, e.g. the table the robot stands on.
    static_obstacles: list[StaticObstacle] = Field(default_factory=list)
    # How old (seconds, wall clock) the joint state may be for planning. A stepped
    # simulator holds still between steps, so its last reading never goes stale (inf).
    state_max_age: float = Field(default=1.0, gt=0.0)
    # Stop rules of guarded moves (move_to_pose / move_to_joints with guarded=True, hold).
    guards: TrajectoryGuards = Field(default_factory=TrajectoryGuards)
    # A guarded move that stalls or stops short this close to its target (metres, at the
    # group's tip) counts as reached.
    stop_short_tolerance: float = Field(default=0.0, ge=0.0)
    # Gripper feedback: when a settled close holds something, and when a held one slipped.
    grasp_verification: GraspVerificationConfig = Field(default_factory=GraspVerificationConfig)

    @model_validator(mode="before")
    @classmethod
    def _default_planner_for_world(cls, data: Any) -> Any:
        # DrakeWorld runs only RRT-Connect, so an omitted planner follows the world.
        if (
            isinstance(data, dict)
            and data.get("world_backend") == "drake"
            and "planner" not in data
        ):
            return {**data, "planner": RRTConnectPlannerConfig()}
        return data

    @model_validator(mode="after")
    def _validate_trajectory_tasks(self) -> ManipulationModuleConfig:
        model_joints = set(self.model.joint_names)
        owners: dict[str, str] = {}
        for task, joints in self.trajectory_tasks.items():
            if unknown := sorted(set(joints) - model_joints):
                raise ValueError(
                    f"trajectory_tasks['{task}'] joints are not model joints: {unknown}"
                )
            for joint in joints:
                if joint in owners:
                    raise ValueError(
                        f"Joint '{joint}' is bound to both '{owners[joint]}' and '{task}'"
                    )
                owners[joint] = task
        return self


class ManipulationModule(Module):
    """Primitive manipulation RPCs; agent skills live in a separate adapter."""

    config: ManipulationModuleConfig
    _control_coordinator: ControlCoordinator
    _box_filter: PointCloudBoxFilterSpec | None = None
    _riding: RidingBoxFilterSpec | None = None

    # Input: Joint state from coordinator (for world sync)
    coordinator_joint_state: In[JointState]
    # Input: where a planar-base model's base is; its x, y and yaw joints come from here.
    odometry: In[Odometry]
    # Input: occupied cells of a mapped workspace, in the planning frame. Each
    # message is a complete map, so it replaces the obstacle rather than adding.
    voxel_map: In[PointCloud2]
    objects: In[list[DetObject]]
    tf: Out[TFMessage]

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        fields = get_type_hints(cls)["config"].model_fields
        if kwargs.get("world_backend", fields["world_backend"].default) != "roboplan":
            return

        planner: ManipulationPlannerConfig = TypeAdapter(ManipulationPlannerConfig).validate_python(
            kwargs.get("planner", fields["planner"].get_default(call_default_factory=True))
        )
        parametrization: TrajectoryParametrizationConfig | None = TypeAdapter(
            TrajectoryParametrizationConfig | None
        ).validate_python(
            kwargs.get(
                "trajectory_parametrization",
                fields["trajectory_parametrization"].get_default(call_default_factory=True),
            )
        )
        dependencies = ["roboplan.core"]
        if planner.backend == "roboplan":
            dependencies.extend(("roboplan.rrt", "roboplan.cartesian_planning"))
        if parametrization is None or parametrization.backend == "roboplan_toppra":
            dependencies.append("roboplan.toppra")

        for dependency in dependencies:
            try:
                import_module(dependency)
            except ImportError as exc:
                raise ImportError(
                    f"Failed to import {dependency}: {exc}. "
                    "Install the manipulation extra before selecting the roboplan backend."
                ) from exc

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)

        # State machine
        self._state = OperationStatus.IDLE
        self._lock = threading.Lock()
        # Serialize admission/dispatch/cancel; manager calls never hold _lock.
        self._command_lock = threading.RLock()
        self._error_message = ""
        self._state_epoch = 0
        self._started = False
        # The planar base's [x, y, yaw, x rate, y rate, yaw rate] from odometry,
        # and the time.monotonic() it arrived at.
        self._base_state: tuple[list[float], float] | None = None

        # Planning components (initialized in start())
        self._world_monitor: WorldMonitor | None = None
        self._backend: MotionBackend | None = None
        # What each gripper group holds: whether its jaws closed on an object and where,
        # and the boxes hold_object put in for it; and the box ignore_object cut. Guarded,
        # with _measured, by _held_lock: gripper commands, moves and joint readings arrive
        # on different threads.
        self._held_lock = threading.Lock()
        self._held: dict[PlanningGroupID, _Held] = {}
        self._ignored: ObjectBox | None = None
        # The gripper joints the running plan watches for a dropped object, by group.
        self._drop_watched: dict[str, PlanningGroupID] = {}
        # A dry run's result, to run by its plan id (``execute_move``).
        self._pending_move: tuple[MoveResult, PlanningGroup] | None = None

        # Canonical generated plan for the plan/preview/execute workflow.
        self._pending_plan: GeneratedPlan | None = None

        # Coordinator integration (initialized in start())
        self._execution_manager: PlanExecutionManager

        # Init joints captured from the first complete canonical state.
        self._init_joints: JointState | None = None

        # tf_extra_links that a measured joint outside the model moves (a finger): each by
        # its child link, with the joint-state name measuring it; and their latest readings.
        self._measured_links: dict[str, _MeasuredLink] = {}
        self._measured: dict[str, float] = {}

        # TF publishing thread
        self._tf_stop_event = threading.Event()
        self._tf_thread: threading.Thread | None = None

        logger.info("ManipulationModule initialized")

    @rpc
    def start(self) -> None:
        """Start the manipulation module."""
        if self._started:
            logger.warning("ManipulationModule already running")
            return
        self._started = True
        try:
            super().start()

            # Observers may query execution state as planning and visualization start.
            with self._command_lock:
                # A stopped module may still own motion whose stop was not confirmed.
                # Keep its manager and diagnostic until cancellation confirms an outcome.
                with self._lock:
                    recovering = self._state is OperationStatus.EXECUTING
                if recovering:
                    self.cancel()
                else:
                    self._initialize_execution()
            self._initialize_planning()

            if self.coordinator_joint_state is not None:
                self.coordinator_joint_state.subscribe(self._on_joint_state)
                logger.info("Subscribed to coordinator_joint_state port")
            if self.config.model.model.planar_base is not None:
                self.register_disposable(Disposable(self.odometry.subscribe(self._on_odometry)))
            logger.info("ManipulationModule started")
        except BaseException:
            self._started = False
            raise

    def _initialize_planning(self) -> None:
        """Build the motion backend and the world monitor that feeds it, and start both."""
        self._backend = create_motion_backend(
            world_backend=self.config.world_backend,
            world_frame=self.config.world_frame,
            planner=self.config.planner,
            kinematics=self.config.kinematics,
            trajectory_parametrization=self.config.trajectory_parametrization,
            planning_timeout=self.config.planning_timeout,
        )
        self._world_monitor = WorldMonitor(self._backend, state_max_age=self.config.state_max_age)
        visualization = create_manipulation_visualization(self.config.visualization)

        self._world_monitor.load_model(self.config.model)
        self._measured_links = _measured_links(self.config.model)

        operator = ManipulationOperator(self, self._world_monitor)
        self._world_monitor.finalize(visualization, operator=operator)

        static = list(self.config.static_obstacles)
        if self.config.floor_z is not None:
            static.append(_floor(self.config.floor_z))
        for obstacle in static:
            self._world_monitor.add_obstacle(obstacle.obstacle(self.config.world_frame))

        self._world_monitor.start_state_monitor()
        self._world_monitor.start_obstacle_monitor()

        if self._world_monitor.visualization is not None:
            self._world_monitor.start_visualization_thread(rate_hz=10.0)
            if url := self._world_monitor.get_visualization_url():
                logger.info("Visualization available", url=url)

        # Publish every pose-group tip plus any explicitly requested extra links: at each
        # joint state (tf_per_reading), or from a 10 Hz thread.
        has_pose_group = any(group.has_pose_target for group in self.config.model.planning_groups)
        publishes = (
            has_pose_group or self.config.model.tf_extra_links or self.config.static_transforms
        )
        if publishes and not self.config.tf_per_reading:
            self._tf_stop_event.clear()
            self._tf_thread = threading.Thread(
                target=self._tf_publish_loop, name="ManipTFThread", daemon=True
            )
            self._tf_thread.start()
            logger.info("TF publishing thread started")

    def _on_joint_state(self, msg: JointState) -> None:
        """Callback when joint state received from driver.

        Validates and forwards the complete canonical model state.
        """
        try:
            if self._world_monitor is None:
                return

            received, position = list(msg.name), list(msg.position)
            velocity = list(msg.velocity) if len(msg.velocity) == len(msg.name) else []
            planar_base = self.config.model.model.planar_base
            base = self._base_state
            if (
                planar_base is not None
                and base is not None
                and time.monotonic() - base[1] <= BASE_POSE_MAX_AGE
            ):
                base_state = base[0]
                received += planar_base.joint_names
                position += base_state[:3]
                velocity += base_state[3:] if velocity else []
            name_to_idx = {name: i for i, name in enumerate(received)}
            names = self.config.model.joint_names
            if (
                len(received) != len(position)
                or len(name_to_idx) != len(received)
                or not np.isfinite(position).all()
                or not np.isfinite(msg.ts)
            ):
                logger.warning("Skipping malformed model state")
                return
            missing = [name for name in names if name not in name_to_idx]
            if missing:
                logger.warning("Skipping incomplete model state", missing_joints=missing)
                return
            indices = [name_to_idx[name] for name in names]
            state = JointState(
                ts=msg.ts,
                name=list(names),
                position=[position[index] for index in indices],
                velocity=[velocity[index] for index in indices] if velocity else [],
            )
            self._world_monitor.on_joint_state(state)
            if self._measured_links:
                measured = {
                    link.source: position[name_to_idx[link.source]]
                    for link in self._measured_links.values()
                    if link.source in name_to_idx
                }
                with self._held_lock:
                    self._measured = measured
            if self._init_joints is None:
                self._init_joints = state
            if self.config.tf_per_reading:
                self._publish_tf(state)

        except Exception as e:
            logger.error("Joint-state handling failed", error=str(e))
            logger.error(traceback.format_exc())

    def _on_odometry(self, msg: Odometry) -> None:
        """Keep the planar base's x (m), y (m), yaw (rad) and their rates in the odom frame."""
        cos_yaw, sin_yaw = math.cos(msg.yaw), math.sin(msg.yaw)
        vx, vy = msg.twist.linear.x, msg.twist.linear.y
        self._base_state = (
            [
                msg.x,
                msg.y,
                msg.yaw,
                cos_yaw * vx - sin_yaw * vy,
                sin_yaw * vx + cos_yaw * vy,
                msg.twist.angular.z,
            ],
            time.monotonic(),
        )

    def _tf_publish_loop(self) -> None:
        """Publish the robot's TF at 10 Hz (wall clock), from the latest joint state."""
        period = 0.1  # 10Hz
        while not self._tf_stop_event.is_set():
            try:
                if self._world_monitor is None:
                    break
                state = self._world_monitor.current_model_joint_state()
                if state.name:
                    self._publish_tf(state)
                elif self.config.static_transforms:
                    # No fresh measurement: the fixed mounts alone, at the wall clock's now
                    # (on this clock, the robot's own).
                    self.tf.publish(TFMessage(*self._static_edges(time.time())))
            except Exception as e:
                logger.warning("TF publish failed", error=str(e))

            self._tf_stop_event.wait(period)

    def _publish_tf(self, state: JointState) -> None:
        """Publish the robot's TF at one measurement, every edge stamped with its time.

        Each pose group's tip and ``tf_extra_links`` in the world, and the fixed mounts
        (``static_transforms``), which are valid at the same time as their parents.
        """
        assert self._world_monitor is not None
        stamp = state.ts
        transforms: list[Transform] = []
        for group in self._world_monitor.planning_groups.list():
            if not group.has_pose_target or group.tip_link is None:
                continue
            ee_pose = self._world_monitor.get_group_ee_pose(group.id, state)
            transforms.append(_world_edge(group.tip_link, ee_pose, stamp))
        for link_name in self.config.model.tf_extra_links:
            link_pose = self._extra_link_pose(link_name, state)
            if link_pose is not None:
                transforms.append(_world_edge(link_name, link_pose, stamp))
        transforms += self._static_edges(stamp)
        if transforms:
            self.tf.publish(TFMessage(*transforms))

    def _extra_link_pose(self, link: str, state: JointState) -> Pose | None:
        """A ``tf_extra_links`` link's world pose at ``state``; one a measured joint moves
        (``tf_measured_joints``) sits at that joint's latest reading."""
        assert self._world_monitor is not None
        measured = self._measured_links.get(link)
        with self._held_lock:
            reading = None if measured is None else self._measured.get(measured.source)
        if measured is None or reading is None:
            return self._world_monitor.get_link_pose(link, state)
        joint = measured.joint
        parent = self._world_monitor.get_link_pose(joint.parent_link, state)
        if parent is None:
            return None
        position = measured.multiplier * reading + measured.offset
        return matrix_to_pose(pose_to_matrix(parent) @ joint.parent_from_child(position))

    def _static_edges(self, stamp: float) -> list[Transform]:
        """The fixed mounts stamped ``stamp``: copies, as the configured ones are shared."""
        return [
            Transform(
                translation=static.translation,
                rotation=static.rotation,
                frame_id=static.frame_id,
                child_frame_id=static.child_frame_id,
                ts=stamp,
            )
            for static in self.config.static_transforms
        ]

    @rpc
    def get_state(self) -> ManipulationSnapshot:
        """Return one snapshot containing every planning group."""
        self._refresh_execution_status()
        groups: dict[PlanningGroupID, PlanningGroupState] = {}
        if self._world_monitor is not None:
            for group in self._world_monitor.planning_groups.list():
                joints: JointState | None = None
                pose: PoseStamped | None = None
                try:
                    joints = self._world_monitor.current_group_joint_state(group.id)
                except (KeyError, ValueError):
                    pass
                if group.has_pose_target:
                    try:
                        pose = self._world_monitor.get_group_ee_pose(group.id)
                    except (KeyError, ValueError):
                        pass
                groups[group.id] = PlanningGroupState(
                    joints=joints,
                    end_effector_pose=pose,
                    gripper_position=self._get_group_gripper_position(group),
                    joint_presets=self._group_joint_presets(group),
                    gripper_holding=self._holding(group),
                )
        with self._lock:
            operation_status = self._state
            error = self._error_message or None
            has_pending_plan = self._state is OperationStatus.HAS_PLAN
        execution_status = (
            self._execution_manager.status
            if hasattr(self, "_execution_manager")
            else ExecutionStatus.IDLE
        )
        return ManipulationSnapshot(
            timestamp=time.time(),
            operation_status=operation_status,
            error=error,
            has_pending_plan=has_pending_plan,
            execution_status=execution_status,
            groups=groups,
        )

    def get_operation_status(self) -> OperationStatus:
        """Return the current operation status without collecting telemetry."""
        self._refresh_execution_status()
        with self._lock:
            return self._state

    def _refresh_execution_status(self) -> None:
        """Poll active nonblocking execution once, without waiting for motion."""
        with self._lock:
            executing = self._state is OperationStatus.EXECUTING
        if executing:
            self.wait_for_execution(timeout=0.0)

    def get_error(self) -> str:
        """Get last error message.

        Returns:
            Error message or empty string
        """
        with self._lock:
            return self._error_message

    @rpc
    def cancel(self) -> ExecutionResult:
        """Cancel current work without latching a module failure state."""
        with self._command_lock:
            epoch, previous = self._invalidate()
            self._dismiss_preview()
            try:
                result = self._execution_manager.cancel()
            except Exception as exc:
                logger.exception("Failed to cancel manipulation")
                result = ExecutionResult(ExecutionStatus.UNCERTAIN, str(exc))
            if (
                previous is OperationStatus.PLANNING
                and result.status is ExecutionStatus.NO_EXECUTION
            ):
                result = ExecutionResult(ExecutionStatus.ABORTED, "Planning cancelled")
            self._apply_execution_result(result, epoch, expected=None)
            return result

    @rpc
    def show_grasp_proposals(self, candidates: GraspCandidateArray) -> None:
        """Display the ranked proposals. The grasp module owns no visualizer."""
        if self._world_monitor is not None:
            self._world_monitor.show_grasp_proposals(candidates)

    def get_current_joints(self) -> list[float] | None:
        """Get the complete canonical model joint positions."""
        if self._world_monitor:
            state = self._world_monitor.get_current_joint_state()
            if state is not None:
                return list(state.position)
        return None

    def get_ee_pose(self, group_id: PlanningGroupID | None = None) -> Pose | None:
        """Get a planning group's current tip pose."""
        if self._world_monitor:
            try:
                selected = group_id or self._require_unique_pose_group_id()
                return self._world_monitor.get_group_ee_pose(selected)
            except ValueError as exc:
                logger.warning("End-effector pose unavailable", error=str(exc))
                return None
        return None

    def is_collision_free(self, joints: list[float]) -> bool:
        """Check if joint configuration is collision-free.

        Args:
            joints: Joint configuration to check
        """
        if self._world_monitor:
            joint_state = JointState(name=self.config.model.joint_names, position=joints)
            return self._world_monitor.is_state_valid(joint_state)
        return False

    @contextmanager
    def _planning_request(
        self, group_ids: tuple[PlanningGroupID, ...], speed_scale: float | None
    ) -> Iterator[tuple[int, float] | None]:
        """Admit one planning request and finish it on every exit."""
        error = self._planning_input_error(group_ids, speed_scale)
        if error:
            yield None
            return
        resolved_speed = self.config.default_speed_scale if speed_scale is None else speed_scale
        with self._command_lock:
            self._refresh_execution_status()
            epoch = self._begin(OperationStatus.PLANNING)
        if epoch is None:
            yield None
            return
        try:
            self._dismiss_preview()
            yield epoch, float(resolved_speed)
        except Exception as exc:
            logger.exception("Planning request failed")
            self._finish(epoch, f"Planning failed: {exc}")
        finally:
            self._finish(epoch, "Planning failed")

    def _planning_input_error(
        self, group_ids: tuple[PlanningGroupID, ...], speed_scale: float | None
    ) -> str:
        """Validate without overwriting a saved workflow diagnostic."""
        if self._world_monitor is None:
            return "Planning not initialized"
        speed = self.config.default_speed_scale if speed_scale is None else speed_scale
        if not math.isfinite(speed) or not 0.0 < speed <= 1.0:
            return "speed_scale must be finite, > 0, and <= 1"
        try:
            self._world_monitor.planning_groups.select(group_ids)
        except (KeyError, ValueError) as exc:
            return str(exc)
        return ""

    def _joint_goal(self, targets: Mapping[PlanningGroupID, JointState]) -> JointState:
        assert self._world_monitor is not None
        names: list[str] = []
        positions: list[float] = []
        for group_id, target in targets.items():
            group = self._world_monitor.planning_groups.get(group_id)
            normalized = normalize_joint_target(group, target)
            names.extend(normalized.name)
            positions.extend(normalized.position)
        return JointState(name=names, position=positions)

    def _planning_failure(self) -> PlanResult:
        with self._lock:
            if not self._started:
                message = "Manipulation is stopped"
            elif self._state is not OperationStatus.IDLE:
                message = f"Cannot plan while manipulation is {self._state.name}"
            else:
                message = self._error_message or "Planning failed"
        return PlanResult(PlanStatus.FAILED, message)

    def _begin(self, phase: OperationStatus) -> int | None:
        """Admit a workflow under _command_lock without mutating rejected requests."""
        with self._lock:
            allowed = (
                {OperationStatus.IDLE, OperationStatus.HAS_PLAN}
                if phase is OperationStatus.PLANNING
                else {OperationStatus.HAS_PLAN}
            )
            if not self._started or self._state not in allowed:
                return None
            self._state_epoch += 1
            self._pending_plan = None
            self._error_message = ""
            self._state = phase
            return self._state_epoch

    def _invalidate(self, *, planning_only: bool = False) -> tuple[int, OperationStatus]:
        """Clear pending data and invalidate affected callbacks under _command_lock."""
        with self._lock:
            previous = self._state
            self._pending_plan = None
            if not planning_only or previous is OperationStatus.PLANNING:
                self._state_epoch += 1
                if planning_only:
                    self._state = OperationStatus.IDLE
            if planning_only and previous is OperationStatus.HAS_PLAN:
                self._state = OperationStatus.IDLE
            return self._state_epoch, previous

    def _finish(
        self,
        epoch: int,
        message: str = "",
        plan: GeneratedPlan | None = None,
        *,
        active: bool = False,
        expected: OperationStatus | None = OperationStatus.PLANNING,
    ) -> bool:
        """Commit only the current workflow's data and common finish transition."""
        with self._lock:
            if epoch != self._state_epoch or (expected is not None and self._state is not expected):
                return False
            self._pending_plan = plan
            self._error_message = message
            self._state = (
                OperationStatus.EXECUTING
                if active
                else OperationStatus.HAS_PLAN
                if plan is not None
                else OperationStatus.IDLE
            )
            return True

    def _require_unique_pose_group_id(self) -> PlanningGroupID:
        """Return the unique pose-targetable group or raise if it is ambiguous."""
        if self._world_monitor is None:
            raise ValueError("Planning not initialized")
        group_id = self._world_monitor.planning_groups.primary_pose_group_id()
        if group_id is None:
            raise ValueError(
                "Model has no unique pose-targetable planning group; use an explicit group ID"
            )
        return group_id

    def _resolve_group_plan_start(
        self,
        group_ids: tuple[PlanningGroupID, ...],
        planning_epoch: int,
    ) -> tuple[PlanningGroupSelection, JointState] | None:
        """Resolve an ordered group selection and its authoritative start state."""
        assert self._world_monitor is not None
        try:
            selection = self._world_monitor.planning_groups.select(group_ids)
            current = self._world_monitor.current_model_joint_state()
            start = filter_joint_state_to_selected_joints(current, selection.joint_names)
        except Exception as exc:
            self._finish(planning_epoch, f"Failed to resolve planning groups: {exc}")
            return None
        return selection, start

    def _plan_and_store(
        self,
        group_ids: tuple[PlanningGroupID, ...],
        speed_scale: float | None,
        attempt: Callable[[PlanningGroupSelection, JointState, float], GeneratedPlan | str],
    ) -> GeneratedPlan | None:
        """Admit a planning request over ``group_ids``, resolve its measured start, and store
        the plan ``attempt`` makes from it as the pending one; or record why there is none.

        Args:
            group_ids: The groups that may move.
            speed_scale: Fraction of the planning speeds; None for the default.
            attempt: Makes the plan from the selection, its start and the resolved speed;
                or says why it could not.
        """
        if self._world_monitor is None or self._backend is None:
            return None
        with self._planning_request(group_ids, speed_scale) as planning:
            if planning is None:
                return None
            epoch, speed = planning
            resolved = self._resolve_group_plan_start(group_ids, epoch)
            if resolved is None:
                return None
            selection, start = resolved
            try:
                plan = attempt(selection, start, speed)
            except TrajectoryParametrizationError as exc:
                plan = f"Failed to materialize plan: {exc}"
            if isinstance(plan, str):
                self._finish(epoch, plan)
                return None
            return plan if self._finish(epoch, plan=plan) else None

    def _dismiss_preview(self) -> None:
        """Hide the preview ghost if the world supports it."""
        if self._world_monitor is None:
            return
        self._world_monitor.cancel_preview_animation()

    def inverse_kinematics(
        self,
        pose_targets: Mapping[PlanningGroupID, PoseStamped],
        auxiliary_group_ids: Sequence[PlanningGroupID] = (),
        seed: JointState | None = None,
        check_collision: bool = True,
    ) -> IKResult:
        """Solve planning-group pose targets without planning a joint path."""
        if self._backend is None or self._world_monitor is None:
            return IKResult(status=IKStatus.NO_SOLUTION, message="Planning not initialized")
        if not pose_targets:
            return IKResult(
                status=IKStatus.NO_SOLUTION, message="At least one pose target is required"
            )

        try:
            group_ids = tuple(dict.fromkeys((*pose_targets.keys(), *auxiliary_group_ids)))
            selection = self._world_monitor.planning_groups.select(group_ids)
            seed_state = seed
            if seed_state is None:
                current = self._world_monitor.current_model_joint_state()
                if not current.name and not current.position:
                    return IKResult(status=IKStatus.NO_SOLUTION, message="No joint state")
                seed_state = filter_joint_state_to_selected_joints(current, selection.joint_names)
        except (KeyError, ValueError) as exc:
            return IKResult(status=IKStatus.NO_SOLUTION, message=str(exc))
        return self._backend.solve_ik(
            selection=selection,
            seed=seed_state,
            pose_targets=pose_targets,
            check_collision=check_collision,
        )

    @rpc
    def plan_to_joints(
        self,
        targets: Mapping[PlanningGroupID, JointState],
        speed_scale: float | None = None,
    ) -> PlanResult:
        """Plan one synchronized joint target set without moving hardware."""
        if not targets:
            return PlanResult(PlanStatus.INVALID_TARGET, "At least one target is required")
        error = self._planning_input_error(tuple(targets), speed_scale)
        if error:
            return PlanResult(PlanStatus.INVALID_TARGET, error)
        try:
            self._joint_goal(targets)
        except (KeyError, ValueError) as exc:
            return PlanResult(PlanStatus.INVALID_TARGET, str(exc))
        plan = self.generate_plan_to_joint_targets(targets, speed_scale=speed_scale)
        if plan is None:
            return self._planning_failure()
        return PlanResult(PlanStatus.SUCCEEDED, plan.message, plan)

    @rpc
    def plan_to_poses(
        self,
        targets: Mapping[PlanningGroupID, PoseStamped | Sequence[PoseStamped]],
        speed_scale: float | None = None,
        path: MovePath = "free",
        check_collision: bool = True,
    ) -> PlanResult:
        """Plan one synchronized pose target set without moving hardware.

        Plans from the measured state, around the planning world's obstacles and the
        robot's other groups, and leaves the plan pending for ``execute``.

        Args:
            targets: Each group's tip pose in the world frame, or several equivalent ones
                (e.g. a symmetric gripper rolled half a turn): the quickest plan wins.
            speed_scale: Fraction of the planning speeds (lines: also of the tip speeds).
            path: ``free`` takes any collision-free joint path to an IK solution (multi-start
                IK prefers the least joint travel); ``line`` moves each tip in a straight
                line while turning it evenly; ``auto`` a line when there is one.
            check_collision: Check the path against the planning world.
        """
        return self._plan_to_poses(targets, speed_scale, path, check_collision)[0]

    def _plan_to_poses(
        self,
        targets: Mapping[PlanningGroupID, Pose | Sequence[Pose]],
        speed_scale: float | None,
        path: MovePath,
        check_collision: bool,
        auxiliary_groups: Sequence[PlanningGroupID] = (),
        cartesian_path: CartesianPathConfig | None = None,
    ) -> tuple[PlanResult, PlannedPath | None, dict[PlanningGroupID, PoseStamped]]:
        """``plan_to_poses``, how its path was planned (``LINE`` or ``FREE``) and the poses it
        reaches (of several equivalent ones, the chosen)."""
        if not targets:
            failure = PlanResult(PlanStatus.INVALID_TARGET, "At least one target is required")
            return failure, None, {}
        group_ids = tuple(dict.fromkeys((*targets, *auxiliary_groups)))
        error = self._planning_input_error(group_ids, speed_scale)
        if not error and path not in ("auto", "line", "free"):
            error = f"unknown path {path!r}"
        options = _pose_options(targets, self.config.world_frame)
        if isinstance(options, str):
            error = error or options
        if error or isinstance(options, str):
            return PlanResult(PlanStatus.INVALID_TARGET, error), None, {}
        planned = self._plan_poses(
            options, group_ids, speed_scale, path, check_collision, cartesian_path
        )
        if planned is None:
            return self._planning_failure(), None, {}
        plan, kind, goal = planned
        return PlanResult(PlanStatus.SUCCEEDED, plan.message, plan), kind, goal

    def generate_plan_to_joint_targets(
        self,
        joint_targets: Mapping[PlanningGroupID, JointState],
        speed_scale: float | None = None,
    ) -> GeneratedPlan | None:
        """Plan to joint targets and return the exact stored GeneratedPlan."""
        if self._world_monitor is None or self._backend is None:
            return None
        if not joint_targets:
            return None

        group_ids = tuple(joint_targets)
        try:
            goal = self._joint_goal(joint_targets)
        except (KeyError, ValueError) as exc:
            logger.warning("Invalid joint target", error=str(exc))
            return None

        def attempt(
            selection: PlanningGroupSelection, start: JointState, speed: float
        ) -> GeneratedPlan | str:
            assert self._backend is not None
            plan = self._backend.plan_to_joints(
                selection=selection, start=start, goal=goal, speed_scale=speed
            )
            if not plan.is_success():
                detail = f": {plan.message}" if plan.message else ""
                return f"Planning failed: {plan.status.name}{detail}"
            logger.info("Path generated", waypoint_count=len(plan.path), group_ids=group_ids)
            return plan

        return self._plan_and_store(group_ids, speed_scale, attempt)

    def generate_plan_to_pose_targets(
        self,
        pose_targets: Mapping[PlanningGroupID, Pose | Sequence[Pose]],
        auxiliary_groups: Sequence[PlanningGroupID] = (),
        speed_scale: float | None = None,
        path: MovePath = "free",
        check_collision: bool = True,
        cartesian_path: CartesianPathConfig | None = None,
    ) -> GeneratedPlan | None:
        """Plan to pose targets (see ``plan_to_poses``) and return the exact stored plan.

        ``cartesian_path`` times straight lines in place of the configured settings.
        """
        result, _kind, _goal = self._plan_to_poses(
            pose_targets, speed_scale, path, check_collision, auxiliary_groups, cartesian_path
        )
        return result.plan

    @rpc
    def move_linear(
        self,
        dx: float = 0.0,
        dy: float = 0.0,
        dz: float = 0.0,
        planning_group: PlanningGroupID | None = None,
        check_collision: bool = True,
        speed_scale: float | None = None,
        blocking: bool = True,
        timeout: float | None = None,
    ) -> MoveResult:
        """Move one end effector by a world-frame translation, in a straight line.

        ``move_to_pose`` with ``path="line"`` to the tip's pose moved by the translation;
        ``speed_scale`` defaults to ``linear_speed_scale``.
        """
        delta = (float(dx), float(dy), float(dz))
        if not all(math.isfinite(value) for value in delta):
            plan_result = PlanResult(PlanStatus.INVALID_TARGET, "delta must be finite")
            return MoveResult(plan_result, None, delta, check_collision)
        if delta == (0.0, 0.0, 0.0):
            plan_result = PlanResult(PlanStatus.NO_MOTION, "Linear displacement is zero")
            return MoveResult(plan_result, None, delta, check_collision)
        group = self._resolve_pose_group(planning_group)
        if isinstance(group, CommandResult):
            plan_result = PlanResult(PlanStatus.AMBIGUOUS_GROUP, group.message)
            return MoveResult(plan_result, None, delta, check_collision)
        speed = self.config.linear_speed_scale if speed_scale is None else speed_scale
        error = self._planning_input_error((group.id,), speed)
        if error:
            return MoveResult(
                PlanResult(PlanStatus.INVALID_TARGET, error), None, delta, check_collision
            )
        assert self._world_monitor is not None
        try:
            start = self._world_monitor.get_group_ee_pose(group.id)
        except (KeyError, ValueError) as exc:
            return MoveResult(PlanResult(PlanStatus.FAILED, str(exc)), None, delta, check_collision)
        target = PoseStamped(
            frame_id=self.config.world_frame,
            position=start.position + Vector3(*delta),
            orientation=start.orientation,
        )
        result = self.move_to_pose(
            target,
            group.id,
            path="line",
            speed_scale=speed,
            check_collision=check_collision,
            blocking=blocking,
            timeout=timeout,
        )
        return replace(result, delta=delta)

    @rpc
    def move_to_pose(
        self,
        poses: PoseStamped | Sequence[PoseStamped],
        planning_group: PlanningGroupID | None = None,
        path: MovePath = "auto",
        speed_scale: float | None = None,
        guarded: bool = False,
        contact: bool = False,
        push_ticks: int = 0,
        execute: bool = True,
        check_collision: bool = True,
        blocking: bool = True,
        timeout: float | None = None,
    ) -> MoveResult:
        """Move a planning group's tip to a pose: ``plan_to_poses``, then ``execute``.

        Says how the move ended and where the tip was measured; or leaves the plan pending
        (``execute=False``): a dry run, saying how long the move and the way home take
        (``duration``, ``home_duration``), to run with ``execute_move`` or drop with
        ``clear_planned_path``.

        Args:
            poses: The tip's target pose in the world frame, or several equivalent ones
                (e.g. a symmetric gripper rolled half a turn): the quickest plan wins.
            planning_group: The group; None for the only pose-targetable one.
            path: ``auto`` (a straight line when there is one), ``line`` or ``free``; see
                ``plan_to_poses``.
            speed_scale: Fraction of the planning speeds (lines: also of the tip speeds).
            guarded: Run with the configured stop rules (``guards``): the move ends on
                what the joints report, and a held object slipping out stops it.
            contact: Stopping against something is the goal (implies ``guarded``).
            push_ticks: After the move, keep pressing toward its end for this many ticks
                (implies ``guarded``).
            execute: False plans only; the plan stays pending.
            check_collision: Check the path against the planning world.
            blocking: False returns once the motion is dispatched, without measuring its end.
            timeout: Longest to wait for the motion (default ``execution_timeout``).
        """
        group = self._resolve_pose_group(planning_group)
        if isinstance(group, CommandResult):
            return _move_failure(PlanStatus.AMBIGUOUS_GROUP, group.message)
        plan_result, kind, goal = self._plan_to_poses(
            {group.id: poses}, speed_scale, path, check_collision
        )
        if not plan_result.succeeded or kind is None:
            return MoveResult(plan_result, None, (0.0, 0.0, 0.0), check_collision)
        planned = self._planned_move(plan_result, group, goal[group.id], kind, check_collision)
        if not execute:
            with self._lock:
                self._pending_move = (planned, group)
            return planned
        guards = self._move_guards(guarded, contact, push_ticks)
        return self._run_move(planned, group, guards, blocking, timeout)

    @rpc
    def move_to_joints(
        self,
        joints: JointState,
        planning_group: PlanningGroupID | None = None,
        speed_scale: float | None = None,
        guarded: bool = False,
        execute: bool = True,
        blocking: bool = True,
        timeout: float | None = None,
    ) -> MoveResult:
        """Move a planning group to joint positions along a collision-free path:
        ``plan_to_joints``, then ``execute``.

        Args:
            joints: The group's target joints by name.
            planning_group: The group (any kind); None for the only pose-targetable one.
            speed_scale: Fraction of the planning speeds.
            guarded: Run with the configured stop rules (``guards``).
            execute: False plans only; the plan stays pending (see ``move_to_pose``).
            blocking: False returns once the motion is dispatched, without measuring its end.
            timeout: Longest to wait for the motion (default ``execution_timeout``).
        """
        group = self._resolve_any_group(planning_group)
        if isinstance(group, CommandResult):
            return _move_failure(PlanStatus.AMBIGUOUS_GROUP, group.message)
        plan_result = self.plan_to_joints({group.id: joints}, speed_scale=speed_scale)
        if not plan_result.succeeded or plan_result.plan is None:
            return MoveResult(plan_result, None, (0.0, 0.0, 0.0), True, path=PlannedPath.JOINTS)
        assert self._world_monitor is not None
        target = (
            self._world_monitor.get_group_ee_pose(
                group.id, self._full_state(_last_point(plan_result.plan))
            )
            if group.has_pose_target
            else None
        )
        planned = self._planned_move(plan_result, group, target, PlannedPath.JOINTS, True)
        if not execute:
            with self._lock:
                self._pending_move = (planned, group)
            return planned
        guards = self._move_guards(guarded, False, 0)
        return self._run_move(planned, group, guards, blocking, timeout)

    @rpc
    def execute_move(
        self,
        plan_id: str,
        guarded: bool = False,
        contact: bool = False,
        push_ticks: int = 0,
        blocking: bool = True,
        timeout: float | None = None,
    ) -> MoveResult:
        """Run the move a dry run (``move_to_pose`` or ``move_to_joints`` with
        ``execute=False``) left pending, by its plan id; as the move would have run.

        Args:
            plan_id: The dry run's ``plan.plan.plan_id``.
            guarded: Run with the configured stop rules (``guards``).
            contact: Stopping against something is the goal (implies ``guarded``).
            push_ticks: After the move, keep pressing toward its end for this many ticks
                (implies ``guarded``).
            blocking: False returns once the motion is dispatched, without measuring its end.
            timeout: Longest to wait for the motion (default ``execution_timeout``).
        """
        with self._lock:
            pending = self._pending_move
            current = self._pending_plan
        if (
            pending is None
            or pending[0].plan.plan is None
            or pending[0].plan.plan.plan_id != plan_id
            or current is None
            or current.plan_id != plan_id
        ):
            failure = PlanResult(PlanStatus.FAILED, f"No pending move with plan id {plan_id!r}")
            return MoveResult(failure, None, (0.0, 0.0, 0.0), True)
        planned, group = pending
        guards = self._move_guards(guarded, contact, push_ticks)
        return self._run_move(planned, group, guards, blocking, timeout)

    @rpc
    def hold(
        self,
        duration: float,
        planning_groups: Sequence[PlanningGroupID] | None = None,
        timeout: float | None = None,
    ) -> ExecutionResult:
        """Hold planning groups where they are for ``duration`` seconds of the robot's clock.

        On a lockstep coordinator this lets a stepped simulator run (objects settle) while
        the arms stay put: one step per tick. The end is measured, as for a guarded move.

        Args:
            duration: Seconds to hold.
            planning_groups: The groups; None for every group a trajectory task drives.
            timeout: Longest to wait (default ``execution_timeout``).
        """
        if not math.isfinite(duration) or duration <= 0.0:
            return ExecutionResult(ExecutionStatus.REJECTED, "duration must be finite and > 0")
        if self._world_monitor is None:
            return ExecutionResult(ExecutionStatus.REJECTED, "Planning not initialized")
        group_ids = (
            tuple(planning_groups)
            if planning_groups is not None
            else tuple(group.id for group in self._world_monitor.planning_groups.list())
        )

        def still(
            _selection: PlanningGroupSelection, start: JointState, _speed: float
        ) -> GeneratedPlan:
            names, positions = list(start.name), list(start.position)
            rest = [0.0] * len(names)
            trajectory = JointTrajectory(
                joint_names=names,
                points=[
                    TrajectoryPoint(positions=positions, velocities=rest),
                    TrajectoryPoint(
                        time_from_start=float(duration), positions=positions, velocities=rest
                    ),
                ],
            )
            return GeneratedPlan(
                group_ids=group_ids,
                trajectory=trajectory,
                path=[start, start],
                status=PlanningStatus.SUCCESS,
                message="Hold still",
            )

        plan = self._plan_and_store(group_ids, None, still)
        if plan is None:
            return ExecutionResult(ExecutionStatus.REJECTED, self._planning_failure().message)
        return self.execute(timeout=timeout, plan_id=plan.plan_id, guards=TrajectoryGuards())

    def _plan_poses(
        self,
        targets: Mapping[PlanningGroupID, Sequence[PoseStamped]],
        group_ids: tuple[PlanningGroupID, ...],
        speed_scale: float | None,
        path: MovePath,
        check_collision: bool,
        cartesian_path: CartesianPathConfig | None = None,
    ) -> tuple[GeneratedPlan, PlannedPath, dict[PlanningGroupID, PoseStamped]] | None:
        """Plan to the quickest of the target combinations and store it as the pending plan:
        the plan, how its path was planned and the poses it reaches; or record why not."""
        kinds = (PlannedPath.LINE, PlannedPath.FREE) if path == "auto" else (PlannedPath(path),)
        chosen: list[tuple[GeneratedPlan, PlannedPath, dict[PlanningGroupID, PoseStamped]]] = []

        def attempt(
            selection: PlanningGroupSelection, start: JointState, speed: float
        ) -> GeneratedPlan | str:
            options: list[tuple[GeneratedPlan, PlannedPath, dict[PlanningGroupID, PoseStamped]]]
            options = []
            reasons: list[str] = []
            for combination in itertools.product(*targets.values()):
                goal = dict(zip(targets, combination, strict=True))
                for kind in kinds:
                    plan, reason = self._plan_path(
                        selection, start, goal, kind, speed, check_collision, cartesian_path
                    )
                    if plan is not None:
                        options.append((plan, kind, goal))
                        break
                    reasons.append(f"{kind.value}: {reason}")
            if not options:
                return f"Planning failed: {'; '.join(dict.fromkeys(reasons)) or 'no plan'}"
            chosen.append(min(options, key=lambda option: option[0].trajectory.duration))
            return chosen[0][0]

        if self._plan_and_store(group_ids, speed_scale, attempt) is None:
            return None
        plan, kind, goal = chosen[0]
        logger.info("Path generated", path=kind.value, waypoints=len(plan.path), groups=group_ids)
        return plan, kind, goal

    def _plan_path(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        goal: Mapping[PlanningGroupID, PoseStamped],
        kind: PlannedPath,
        speed: float,
        check_collision: bool,
        cartesian_path: CartesianPathConfig | None = None,
    ) -> tuple[GeneratedPlan | None, str]:
        """One path to one set of tip poses: straight lines, or IK and a free joint path."""
        assert self._backend is not None and self._world_monitor is not None
        try:
            if kind is PlannedPath.LINE:
                line = cartesian_path or self.config.cartesian_path
                config = line.model_copy(
                    update={
                        "max_linear_speed": line.max_linear_speed * speed,
                        "max_angular_speed": line.max_angular_speed * speed,
                    }
                )
                state = self._full_state(start)
                moves: dict[PlanningGroupID, CartesianTarget] = {
                    group_id: [
                        Transform.identity(),
                        _relative(self._world_monitor.get_group_ee_pose(group_id, state), pose),
                    ]
                    for group_id, pose in goal.items()
                }
                plan = self._backend.plan_cartesian(
                    selection=selection,
                    start=start,
                    targets=moves,
                    config=config,
                    speed_scale=speed,
                    check_collision=check_collision,
                )
            else:
                plan = self._backend.plan_to_poses(
                    selection=selection,
                    start=start,
                    pose_targets=dict(goal),
                    speed_scale=speed,
                    check_collision=check_collision,
                )
        except (TrajectoryParametrizationError, ValueError, RuntimeError) as exc:
            return None, str(exc)
        if not plan.is_success():
            return None, plan.message or plan.status.name
        return plan, ""

    def _home_duration(self, group: PlanningGroup, plan: GeneratedPlan) -> float | None:
        """About how long the group takes from the plan's end to its home preset: each joint
        accelerates, cruises and brakes at its planning limits; the slowest sets the time."""
        home = self._group_joint_presets(group).get("home")
        if home is None or self._world_monitor is None:
            return None
        end = _last_point(plan)
        space = self._world_monitor.get_prepared_model().joint_space
        timing = self.config.trajectory_parametrization
        velocity_scale = 1.0 if timing is None else timing.velocity_scale
        acceleration_scale = 1.0 if timing is None else timing.acceleration_scale
        slowest = 0.0
        for name, goal in zip(home.name, home.position, strict=True):
            if name not in end:
                continue
            coordinate = space.coordinate(name)
            seconds = trapezoidal_time(
                abs(goal - end[name]),
                coordinate.max_velocity * velocity_scale,
                coordinate.max_acceleration * acceleration_scale,
            )
            slowest = max(slowest, seconds)
        return slowest

    def _full_state(self, joints: Mapping[str, float] | JointState) -> JointState:
        """Every model joint: the given ones, the rest as measured."""
        assert self._world_monitor is not None
        given = (
            dict(zip(joints.name, joints.position, strict=True))
            if isinstance(joints, JointState)
            else dict(joints)
        )
        current = self._world_monitor.get_current_joint_state() or JointState()
        measured = dict(zip(current.name, current.position, strict=True))
        names = self.config.model.joint_names
        return JointState(
            name=list(names), position=[float(given.get(n, measured.get(n, 0.0))) for n in names]
        )

    def _move_guards(
        self, guarded: bool, contact: bool, push_ticks: int
    ) -> TrajectoryGuards | None:
        if not (guarded or contact or push_ticks > 0):
            return None
        return self.config.guards.model_copy(
            update={
                "expect_contact": self.config.guards.expect_contact or contact,
                "push_ticks": max(0, int(push_ticks)),
            }
        )

    def _planned_move(
        self,
        plan_result: PlanResult,
        group: PlanningGroup,
        target: PoseStamped | None,
        kind: PlannedPath,
        check_collision: bool,
    ) -> MoveResult:
        """A planned move before it runs: how far the tip goes and how long it and the way
        home take."""
        assert plan_result.plan is not None and self._world_monitor is not None
        plan = plan_result.plan
        delta = (0.0, 0.0, 0.0)
        if target is not None:
            start = self._world_monitor.get_group_ee_pose(
                group.id, self._full_state(_first_point(plan))
            )
            delta = _delta(start, target)
        return MoveResult(
            plan_result,
            None,
            delta,
            check_collision,
            path=kind,
            duration=plan.trajectory.duration,
            home_duration=self._home_duration(group, plan),
            target=target,
        )

    def _run_move(
        self,
        planned: MoveResult,
        group: PlanningGroup,
        guards: TrajectoryGuards | None,
        blocking: bool,
        timeout: float | None,
    ) -> MoveResult:
        """Run a planned move's pending plan; say how it ended and where the tip is."""
        assert planned.plan.plan is not None and self._world_monitor is not None
        with self._lock:
            self._pending_move = None
        execution = self.execute(
            blocking=blocking, timeout=timeout, plan_id=planned.plan.plan.plan_id, guards=guards
        )
        if not blocking:
            return replace(planned, execution=execution)
        guard_stop = execution.guard_stop
        end = guard_stop.end_positions if guard_stop is not None else {}
        end_pose: PoseStamped | None = None
        position_error: float | None = None
        orientation_error: float | None = None
        if group.has_pose_target:
            end_pose = self._world_monitor.get_group_ee_pose(group.id, self._full_state(end))
        if end_pose is not None and planned.target is not None:
            position_error, orientation_error = _pose_error(end_pose, planned.target)
        stop = None if guards is None else self._stop_reason(guard_stop)
        if (
            stop in (StopReason.STALLED, StopReason.SHORT)
            and position_error is not None
            and position_error <= self.config.stop_short_tolerance
        ):
            stop = StopReason.REACHED  # stopped within the tolerated shortfall
        return replace(
            planned,
            execution=execution,
            stop=stop,
            end_pose=end_pose,
            position_error=position_error,
            orientation_error=orientation_error,
        )

    def _stop_reason(self, guard_stop: GuardStop | None) -> StopReason | None:
        """Why a guarded run stopped: a held object slipping out (a drop-watch joint tripped)
        is ``DROPPED``, and the group no longer holds it: its boxes leave the planner and
        the voxel map."""
        if guard_stop is None:
            return None
        with self._held_lock:
            dropped = {
                self._drop_watched[joint]
                for joint in guard_stop.tripped
                if joint in self._drop_watched
            }
            records = [self._held.pop(group_id) for group_id in dropped if group_id in self._held]
        for record in records:
            self._drop_boxes(record)
        if guard_stop.reason is StopReason.WATCH and dropped:
            return StopReason.DROPPED
        return guard_stop.reason

    def _with_drop_watch(
        self, plan: GeneratedPlan, guards: TrajectoryGuards | None
    ) -> TrajectoryGuards | None:
        """Guards that also stop the motion when a gripper of the plan lets go of its object."""
        with self._held_lock:
            self._drop_watched = {}
        if guards is None:
            return None
        assert self._world_monitor is not None
        watch = dict(guards.watch)
        watched: dict[str, PlanningGroupID] = {}
        # Without grasp verification a held width means nothing: no group is watched.
        verified = self.config.grasp_verification.enabled
        for group_id in plan.group_ids if verified else ():
            task = self.config.gripper_tasks.get(group_id)
            if task is None:
                continue
            width = self._held_width(self._world_monitor.planning_groups.get(group_id))
            if width is None:
                continue
            floor = drop_floor(width, self.config.grasp_verification)
            travel = self._control_coordinator.task_invoke(task, "get_travel", {}) or {}
            for joint, (closed, opened) in dict(travel).items():
                span = opened - closed
                level = closed + span * floor
                far = opened + span  # beyond open: the band's other end never trips
                watch[joint] = (min(level, far), max(level, far))
                watched[joint] = group_id
        with self._held_lock:
            self._drop_watched = watched
        return guards.model_copy(update={"watch": watch}) if watch != guards.watch else guards

    @rpc
    def preview_plan(
        self,
        plan: GeneratedPlan | None = None,
        duration: float | None = None,
    ) -> CommandResult:
        """Preview a complete generated plan in the visualizer."""
        plan = plan or self._pending_plan
        if plan is None or not plan.path:
            return CommandResult(CommandStatus.REJECTED, "No generated plan to preview")
        if self._world_monitor is None:
            return CommandResult(CommandStatus.FAILED, "Planning not initialized")
        self._world_monitor.animate_trajectory(plan.trajectory, duration)
        return CommandResult(CommandStatus.SUCCEEDED, "Preview requested")

    def has_planned_path(self) -> bool:
        """Check if there's a planned path ready.

        Returns:
            True if a path is planned and ready
        """
        with self._lock:
            return self._state is OperationStatus.HAS_PLAN

    @rpc
    def get_visualization_url(self) -> str | None:
        """Get the visualization URL.

        Returns:
            URL string or None if visualization not enabled
        """
        if self._world_monitor is None:
            return None
        return self._world_monitor.get_visualization_url()

    @rpc
    def clear_planned_path(self) -> CommandResult:
        """Discard the pending plan and its preview without cancelling active execution."""
        with self._command_lock:
            self._invalidate(planning_only=True)
            self._dismiss_preview()
        return CommandResult(CommandStatus.SUCCEEDED, "Pending plan cleared")

    @rpc
    def list_planning_groups(self) -> tuple[PlanningGroupInfo, ...]:
        """Return public planning-group capabilities."""
        if self._world_monitor is None:
            return ()
        return tuple(
            PlanningGroupInfo(
                id=group.id,
                joint_names=group.joint_names,
                base_frame=group.base_link,
                tip_frame=group.tip_link,
                has_gripper=self._group_gripper_task(group) is not None,
            )
            for group in self._world_monitor.planning_groups.list()
        )

    def _hand_links(self, tip: str) -> list[str]:
        """The links past the last group joint above this tip: the group's hand."""
        assert self._world_monitor is not None
        joints = self._world_monitor.get_prepared_model().description.joints
        above = {j.child_link: j for j in joints}
        for group in self._world_monitor.planning_groups.list():
            last = above.get(tip) if group.tip_link == tip else None
            while last is not None and last.name not in group.joint_names:
                last = above.get(last.parent_link)
            if last is None:
                continue
            links = [last.child_link]
            for parent in links:
                links += [j.child_link for j in joints if j.parent_link == parent]
            return links[1:]
        return []

    def _group_joint_presets(self, group: PlanningGroup) -> dict[str, JointState]:
        config = self.config.model
        presets: dict[str, JointState] = {}

        def selected(state: JointState) -> JointState:
            positions = dict(zip(state.name, state.position, strict=True))
            return JointState(
                name=list(group.joint_names),
                position=[positions[name] for name in group.joint_names],
            )

        for name, positions in config.joint_presets.items():
            presets[name] = selected(JointState(name=config.joint_names, position=positions))
        if config.home_joints is not None:
            presets["home"] = selected(
                JointState(name=config.joint_names, position=config.home_joints)
            )
        if self._init_joints is not None:
            presets["init"] = selected(self._init_joints)
        return presets

    def _group_gripper_task(self, group: PlanningGroup) -> str | None:
        return self.config.gripper_tasks.get(group.id)

    def _get_group_gripper_position(self, group: PlanningGroup) -> float | None:
        task_name = self._group_gripper_task(group)
        if task_name is None:
            return None
        values = self._control_coordinator.task_invoke(task_name, "get_normalized", {})
        return float(values[0]) if values else None

    def get_current_joint_state(self) -> JointState | None:
        """Return the complete canonical model joint state."""
        if self._world_monitor is None:
            return None
        return self._world_monitor.get_current_joint_state()

    def get_model_info(self) -> ModelInfoPayload:
        """Get information about the configured logical robot model."""
        config = self.config.model
        planning_groups = self.list_planning_groups()
        return {
            "joint_names": config.joint_names,
            "planning_groups": list(planning_groups),
            "base_link": config.base_link,
            "home_joints": config.home_joints,
            "pre_grasp_offset": config.pre_grasp_offset,
            "init_joints": list(self._init_joints.position)
            if self._init_joints is not None
            else None,
        }

    def get_model_config(self) -> RobotModelConfig:
        """Return the configured model for in-process visualization adapters."""
        return self.config.model

    def get_init_joints(self) -> JointState | None:
        """Get the init joint state captured at startup or set manually."""
        return self._init_joints

    def set_init_joints(self, joint_state: JointState) -> bool:
        """Set the init joint state.

        Args:
            joint_state: New init joint state (names + positions)
        """
        self._init_joints = joint_state
        logger.info("Init joints set", positions=joint_state.position)
        return True

    def set_init_joints_to_current(self) -> bool:
        """Set init joints to the current joint positions."""
        if self._world_monitor is None:
            return False
        current = self._world_monitor.get_current_joint_state()
        if current is None:
            logger.error("Cannot capture init joints — no current joint state")
            return False
        self._init_joints = current
        return True

    def _initialize_execution(self) -> None:
        """Initialize coordinator access and planned execution policy."""
        self._execution_manager = PlanExecutionManager(
            joint_names=self.config.model.joint_names,
            coordinator=self._control_coordinator,
            default_timeout=self.config.execution_timeout,
            bindings=self.config.trajectory_tasks,
        )

    @rpc
    def execute(
        self,
        blocking: bool = True,
        timeout: float | None = None,
        *,
        plan_id: str | None = None,
        guards: TrajectoryGuards | None = None,
    ) -> ExecutionResult:
        """Consume a pending plan; blocking waits never hold module admission.

        ``guards`` stop the motion on what the joints report (see ``TrajectoryGuards``);
        a group holding an object also stops it when the object slips out (``watch``).
        """
        if timeout is not None and (not math.isfinite(timeout) or timeout < 0):
            return ExecutionResult(ExecutionStatus.REJECTED, "timeout must be finite and >= 0")
        with self._command_lock:
            result, epoch = self._dispatch_plan(self._pending_plan, plan_id, guards)
        if blocking and result.status is ExecutionStatus.ACCEPTED:
            return self._wait_for_execution(epoch, timeout)
        return result

    def _dispatch_plan(
        self,
        target_plan: GeneratedPlan | None,
        plan_id: str | None,
        guards: TrajectoryGuards | None = None,
    ) -> tuple[ExecutionResult, int | None]:
        """Admit and dispatch under _command_lock, shared by RPC and visualization."""
        self._refresh_execution_status()
        with self._lock:
            if target_plan is None:
                return ExecutionResult(ExecutionStatus.NO_PLAN, "No pending plan"), None
            if (
                self._pending_plan is None
                or self._pending_plan.plan_id != target_plan.plan_id
                or (plan_id is not None and target_plan.plan_id != plan_id)
            ):
                return ExecutionResult(ExecutionStatus.REJECTED, "Pending plan was replaced"), None
            bound = {
                joint for joints in self.config.trajectory_tasks.values() for joint in joints
            } or set(self.config.model.joint_names)
            unowned = sorted(set(target_plan.trajectory.joint_names) - bound)
            if unowned:
                return ExecutionResult(
                    ExecutionStatus.REJECTED,
                    f"No trajectory task is bound to {unowned}; those joints support planning "
                    "and preview only",
                ), None
        epoch = self._begin(OperationStatus.EXECUTING)
        if epoch is None:
            return ExecutionResult(
                ExecutionStatus.REJECTED, "Manipulation is busy or stopped"
            ), None
        try:
            result = self._execution_manager.execute(
                target_plan, blocking=False, guards=self._with_drop_watch(target_plan, guards)
            )
        except Exception as exc:
            logger.exception("Failed to dispatch generated plan")
            result = ExecutionResult(ExecutionStatus.UNCERTAIN, str(exc))
        self._apply_execution_result(result, epoch)
        return result, epoch

    @rpc
    def wait_for_execution(self, timeout: float | None = None) -> ExecutionResult:
        """Wait without letting a historical result overwrite another workflow."""
        if timeout is not None and (not math.isfinite(timeout) or timeout < 0):
            return ExecutionResult(ExecutionStatus.REJECTED, "timeout must be finite and >= 0")
        with self._command_lock, self._lock:
            epoch = self._state_epoch if self._state is OperationStatus.EXECUTING else None
        return self._wait_for_execution(epoch, timeout)

    def _wait_for_execution(self, epoch: int | None, timeout: float | None) -> ExecutionResult:
        try:
            result = self._execution_manager.wait(timeout)
        except Exception as exc:
            logger.exception("Failed to wait for execution")
            result = ExecutionResult(ExecutionStatus.UNCERTAIN, str(exc))
        if result.status is ExecutionStatus.TIMED_OUT:
            result = replace(
                result,
                message=f"{result.message}. Motion may still be in progress; timeout does not stop execution.",
            )
        if epoch is not None:
            self._apply_execution_result(result, epoch)
        return result

    def _apply_execution_result(
        self,
        result: ExecutionResult,
        epoch: int,
        *,
        expected: OperationStatus | None = OperationStatus.EXECUTING,
    ) -> None:
        self._finish(
            epoch,
            result.message,
            expected=expected,
            active=result.status
            in {
                ExecutionStatus.ACCEPTED,
                ExecutionStatus.EXECUTING,
                ExecutionStatus.TIMED_OUT,
                ExecutionStatus.UNCERTAIN,
                ExecutionStatus.FAULT,
            },
        )

    def _execute_generated_plan(self, plan: GeneratedPlan) -> bool:
        """Use the same admission rules for the visualization operator."""
        with self._command_lock:
            result, _ = self._dispatch_plan(plan, plan.plan_id)
        if result.status is not ExecutionStatus.ACCEPTED:
            logger.warning(
                "Viser plan execution rejected",
                plan_id=plan.plan_id,
                status=result.status.name,
                reason=result.message,
            )
        return result.status is ExecutionStatus.ACCEPTED

    @property
    def world_monitor(self) -> WorldMonitor | None:
        """Access the world monitor for advanced obstacle/world operations."""
        return self._world_monitor

    async def handle_objects(self, objects: list[DetObject]) -> None:
        """Cache the latest perception objects for an explicit obstacle refresh."""
        if self._world_monitor is not None:
            self._world_monitor.on_objects(objects)

    @rpc
    def refresh_obstacles(self, min_duration: float = 0.0) -> int:
        """Sync cached perception objects into the planning world."""
        if self._world_monitor is None:
            return 0
        return len(self._world_monitor.refresh_obstacles(min_duration))

    @rpc
    def get_obstacles(self) -> dict[str, PoseStamped]:
        """Return planning-world obstacle poses keyed by obstacle name."""
        if self._world_monitor is None:
            return {}
        return {obstacle.name: obstacle.pose for obstacle in self._world_monitor.get_obstacles()}

    @rpc
    def add_obstacle(
        self,
        name: str,
        pose: Pose,
        shape: str,
        dimensions: list[float] | None = None,
        mesh_path: str | None = None,
        touch_links: list[str] | None = None,
    ) -> str:
        """Add obstacle: shape='box'|'sphere'|'cylinder'|'mesh'. Returns obstacle_id.

        ``touch_links`` are robot links that may touch it, e.g. a base inside a table box.
        """
        if not self._world_monitor:
            return ""

        obstacle_type = _SHAPE_TO_OBSTACLE_TYPE.get(shape)
        if obstacle_type is None:
            logger.warning("Unknown obstacle shape", shape=shape)
            return ""

        # Validate mesh_path for mesh type
        if obstacle_type == ObstacleType.MESH and not mesh_path:
            logger.warning("mesh_path required for mesh obstacles")
            return ""

        obstacle = Obstacle(
            name=name,
            obstacle_type=obstacle_type,
            pose=PoseStamped(position=pose.position, orientation=pose.orientation),
            dimensions=tuple(dimensions) if dimensions else (),
            mesh_path=mesh_path,
            touch_links=tuple(touch_links or ()),
        )
        return self._world_monitor.add_obstacle(obstacle)

    @rpc
    def update_obstacle(
        self,
        name: str,
        pose: Pose,
        shape: ObstacleShape,
        dimensions: list[float] | None = None,
        mesh_path: str | None = None,
        color: list[float] | None = None,
    ) -> bool:
        """Replace a complete obstacle identified by name."""
        if self._world_monitor is None:
            return False

        obstacle_type = _SHAPE_TO_OBSTACLE_TYPE.get(shape)
        if obstacle_type is None:
            raise ValueError(f"Unknown obstacle shape: {shape}")
        if obstacle_type == ObstacleType.MESH and not mesh_path:
            raise ValueError("mesh_path required for mesh obstacles")
        if color is None:
            rgba = DEFAULT_OBSTACLE_RGBA
        elif len(color) == 4:
            rgba = (float(color[0]), float(color[1]), float(color[2]), float(color[3]))
        else:
            raise ValueError("Obstacle color must contain four values")

        obstacle = Obstacle(
            name=name,
            obstacle_type=obstacle_type,
            pose=PoseStamped(position=pose.position, orientation=pose.orientation),
            dimensions=tuple(dimensions) if dimensions else (),
            color=rgba,
            mesh_path=mesh_path,
        )
        return self._world_monitor.update_obstacle(obstacle)

    async def handle_voxel_map(self, cloud: PointCloud2) -> None:
        """Replace the mapped workspace, held as one octree obstacle.

        Building the octree and handing it to the planning world takes the world
        lock, so it runs off the transport thread. The port dispatcher keeps only
        the newest map, which is what we want: each message is a complete map,
        and a stale one has nothing to contribute.
        """
        await asyncio.to_thread(self._apply_voxel_map, cloud)

    def _apply_voxel_map(self, cloud: PointCloud2) -> None:
        if self._world_monitor is None:
            return
        frame = self.config.world_frame
        if cloud.frame_id != frame:
            # The points are metric positions in the planning frame. Registering
            # them through a guessed transform would invent geometry.
            logger.warning(
                "Voxel map is in frame '%s', not the planning frame '%s'; dropped a map.",
                cloud.frame_id,
                frame,
            )
            return

        points = cloud.points_f32()
        if not len(points):
            # An empty map is how a mapper says the space it owns is now clear.
            self._world_monitor.remove_obstacle(VOXEL_MAP_OBSTACLE_ID)
            return
        if not np.isfinite(points).all():
            logger.warning("Voxel map contains non-finite points; dropped a map.")
            return

        obstacle = Obstacle(
            name=VOXEL_MAP_OBSTACLE_ID,
            obstacle_type=ObstacleType.OCTREE,
            pose=PoseStamped(frame_id=frame),
            points=points,
            octree_resolution=self.config.voxel_map_resolution,
        )
        try:
            installed = self._world_monitor.update_obstacle(obstacle) or bool(
                self._world_monitor.add_obstacle(obstacle)
            )
        except ValueError:
            logger.exception("Rejected voxel map; planning continues on the previous one")
            return
        if not installed:
            # Silence here would leave the planner checking against a map that
            # no longer describes the workspace, with nothing to say so.
            logger.warning(
                "Planning world refused the voxel map; planning continues on the previous one"
            )

    @rpc
    def update_obstacle_pose(self, name: str, pose: Pose) -> bool:
        """Update only an obstacle pose while preserving all other properties."""
        if self._world_monitor is None:
            return False
        return self._world_monitor.update_obstacle_pose(
            name,
            PoseStamped(position=pose.position, orientation=pose.orientation),
        )

    @rpc
    def attach_obstacle(
        self, obstacle_id: str, link: str, touch_links: list[str] | None = None
    ) -> bool:
        """Carry an obstacle on a robot link. Attach only after lifting it clear.

        Without ``touch_links``, a group's tip link allows that group's hand.
        """
        if self._world_monitor is None:
            return False
        if touch_links is None:
            touch_links = self._hand_links(link)
        return self._world_monitor.attach_obstacle(obstacle_id, link, touch_links)

    @rpc
    def remove_obstacle(self, obstacle_id: str) -> bool:
        """Remove an obstacle from the planning world."""
        if self._world_monitor is None:
            return False
        return self._world_monitor.remove_obstacle(obstacle_id)

    @rpc
    def ignore_object(self, box: ObjectBox) -> str:
        """Cut the object about to be grasped from the voxel map, one at a time."""
        if self._box_filter is None:
            return "ignore_object needs a voxel map box filter in the blueprint"
        pose, size = self._object_cut(box, self.config.object_cut_margin_m)
        self._box_filter.set_box(TARGET, pose, Vector3(*size))
        with self._held_lock:
            self._ignored = box
        center = box.center
        return (
            f"object left out of the planner's map: a {size[0]:.2f} x {size[1]:.2f} x "
            f"{size[2]:.2f} m box at ({center[0]:.3f}, {center[1]:.3f}, {pose.position.z:.3f})"
        )

    @rpc
    def hold_object(self, box: ObjectBox, planning_group: PlanningGroupID | None = None) -> str:
        """Carry the object a gripper has closed on.

        The planner carries it as a box on the group's tool tip. With a voxel map it also
        rides on the tip out of the map, and its old place stays cut until
        ``release_object``. ``planning_group`` names the arm when several have a gripper;
        their boxes are then ``scene/held/<group>`` and ``scene/target/<group>``.
        """
        if self._world_monitor is None:
            return "hold_object needs a motion planner in the blueprint"
        arms = [
            group
            for group in self.list_planning_groups()
            if group.has_gripper and group.tip_frame is not None
        ]
        named = [group for group in arms if planning_group in (None, group.id)]
        if len(named) != 1:
            names = ", ".join(str(group.id) for group in arms) or "none"
            if planning_group is not None:
                return (
                    f"hold_object: no arm {planning_group!r} with a gripper; the arms are {names}"
                )
            return (
                f"hold_object needs exactly one arm with a gripper, not {len(arms)}; "
                f"name the planning_group ({names})"
            )
        arm = named[0]
        tip = arm.tip_frame
        assert tip is not None
        tip_pose = self._world_monitor.get_link_pose(tip)
        if tip_pose is None:
            return f"hold_object: no pose of {tip} yet"
        with self._held_lock:
            previous = self._held.pop(arm.id, None)
            ignored = self._ignored
        if previous is not None:
            self._drop_boxes(previous)
        name, place = (
            (HELD, TARGET) if len(arms) == 1 else (f"{HELD}/{arm.id}", f"{TARGET}/{arm.id}")
        )
        record = _Held(
            holding=previous is not None and previous.holding,
            width=None if previous is None else previous.width,
        )
        mapped = ""
        if self._box_filter is not None and self._riding is not None:
            cut, size = self._object_cut(box, self.config.object_hold_margin_m)
            world_to_tip = np.linalg.inv(pose_to_matrix(tip_pose))
            riding = matrix_to_pose(world_to_tip @ pose_to_matrix(cut))
            if place != TARGET and ignored == box:
                # Its cut moves from "about to be grasped" to this arm's.
                self._box_filter.clear_box(TARGET)
            self._box_filter.set_box(place, cut, Vector3(*size))
            self._riding.ride_box(name, riding, Vector3(*size), tip)
            record.riding, record.place = name, place
            mapped = f"it rides on {tip}, out of the map; "
        carried, how = self._carry(box, tip, name)
        record.carried = name if carried else None
        with self._held_lock:
            self._held[arm.id] = record
        holder = "" if len(arms) == 1 else f" in {arm.id}"
        return f"holding the object{holder}: {mapped}{how}"

    def _object_cut(self, box: ObjectBox, margin: float) -> tuple[Pose, list[float]]:
        """An object's voxel map cut: its box ``margin`` wider, with the bottom kept
        ``margin`` above the surface under it, when there is one."""
        center = np.asarray(box.center, dtype=np.float64)
        size = np.asarray(box.size, dtype=np.float64) + 2 * margin
        if box.surface_top is not None:
            center[2] += margin / 2
            size[2] -= margin
        pose = Pose(position=Vector3(*center), orientation=_yaw(box.yaw_deg))
        return pose, [float(v) for v in size]

    def _carry(self, box: ObjectBox, link: str, name: str) -> tuple[bool, str]:
        """Attach the object's box to a link as obstacle ``name``: whether it is attached,
        and what the planner checks. A failure leaves no box behind."""
        half = np.asarray(box.size, dtype=np.float64) / 2.0
        low, high = np.asarray(box.center) - half, np.asarray(box.center) + half
        if box.surface_top is not None:
            low[2] = min(box.surface_top + self.config.object_hold_clearance_m, high[2])
        self.remove_obstacle(name)
        pose = Pose(position=Vector3(*((low + high) / 2.0)), orientation=_yaw(box.yaw_deg))
        try:
            if self.add_obstacle(name, pose, "box", [float(v) for v in high - low]):
                if self.attach_obstacle(name, link):
                    if box.surface_top is None:
                        return True, "no surface under it, so the planner checks only its top"
                    return True, "the planner keeps it clear of obstacles"
        except (ValueError, RuntimeError) as error:
            logger.warning("hold_object could not attach the object", error=str(error))
        self.remove_obstacle(name)
        return False, "the planner does not check it, so lift it clear before moving sideways"

    def _drop_boxes(self, record: _Held) -> bool:
        """Take a held object's boxes out of the planner and the voxel map: whether any was in."""
        dropped = False
        if record.riding is not None and self._riding is not None:
            dropped = self._riding.drop_box(record.riding) or dropped
        if record.carried is not None:
            dropped = self.remove_obstacle(record.carried) or dropped
        if record.place is not None and self._box_filter is not None:
            dropped = self._box_filter.clear_box(record.place) or dropped
        return dropped

    @rpc
    def release_object(self, planning_group: PlanningGroupID | None = None) -> str:
        """Let the held or ignored object back into the voxel map, and out of the planner.

        Call it after opening the gripper and moving up off the object; released with
        the fingers round it, the next move starts in collision. ``planning_group``
        releases only what that arm holds; by default every arm's object and the
        ignored one. The arm no longer counts as holding (``gripper_holding``).
        """
        with self._held_lock:
            groups = list(self._held) if planning_group is None else [planning_group]
            records = [self._held.pop(group) for group in groups if group in self._held]
            if planning_group is None:
                self._ignored = None
        released = False
        for record in records:
            released = self._drop_boxes(record) or released
        if planning_group is None:
            # Main's HELD names, in case a box outlived its record (a restarted module).
            if self._riding is not None:
                released = self._riding.drop_box(HELD) or released
            released = self.remove_obstacle(HELD) or released
            if self._box_filter is not None:
                released = self._box_filter.clear_box(TARGET) or released
        return "released" if released else "nothing held or ignored"

    @rpc
    def set_gripper_position(
        self,
        position: float,
        planning_group: PlanningGroupID | None = None,
        settle: bool = False,
    ) -> CommandResult:
        """Set normalized gripper opening for one planning group.

        With ``settle`` it waits until the jaws stop and reports where
        (``gripper_position``) and whether they stopped on an object (``holding``, see
        ``grasp_verification``); a later guarded move of the group stops if that object
        slips out.
        """
        if not math.isfinite(position) or not 0.0 <= position <= 1.0:
            return CommandResult(
                CommandStatus.REJECTED,
                "position must be finite and between 0.0 (closed) and 1.0 (open)",
            )
        group = self._resolve_gripper_group(planning_group)
        if isinstance(group, CommandResult):
            return group
        task_name = self._group_gripper_task(group)
        if task_name is None:
            return CommandResult(CommandStatus.REJECTED, "No unique gripper task for this group")
        if not self._control_coordinator.task_invoke(
            task_name,
            "set_normalized",
            {"values": [float(position)]},
        ):
            return CommandResult(CommandStatus.FAILED, "Failed to set gripper position")
        if not settle:
            return CommandResult(CommandStatus.SUCCEEDED, f"Gripper set to {position:.0%} open")
        settled = self._settle_gripper(task_name, float(position))
        width = settled.position
        verification = self.config.grasp_verification
        if verification.enabled:
            holding = (
                width is not None
                and settled.settled
                and stopped_on_object(float(position), width, verification)
            )
        else:
            # Unverified, a settled full close is taken to hold what it closed on.
            holding = settled.settled and float(position) <= verification.closed_position
        problem = self._gripper_problem(float(position), settled)
        if problem is None or float(position) < verification.open_position:
            # An open that did not open may still have the object in its jaws: kept held.
            self._set_holding(group.id, holding, width)
        if width is None:
            message = f"Gripper set to {position:.0%} open; no position readback"
        elif not settled.settled:
            message = f"Gripper had not settled after {settled.elapsed:.1f} s, at {width:.0%} open"
        else:
            message = f"Gripper settled at {width:.0%} open" + (", holding" if holding else "")
        return CommandResult(
            CommandStatus.SUCCEEDED,
            message,
            settle=settled,
            holding=holding,
            problem=problem,
        )

    def _gripper_problem(self, target: float, settled: GripperSettle) -> str | None:
        """Why a settled full close holds nothing, or a full open did not open; None when it
        did, for any other target, or with grasp verification off."""
        config = self.config.grasp_verification
        if not config.enabled:
            return None
        if target <= config.closed_position:
            return grasp_failure(settled, config)
        if target >= config.open_position:
            return open_failure(settled, config)
        return None

    def _set_holding(self, group_id: PlanningGroupID, holding: bool, width: float | None) -> None:
        """Record whether a group's jaws hold an object and where they settled; a group that
        lets go keeps the boxes ``hold_object`` put in until ``release_object``."""
        with self._held_lock:
            record = self._held.get(group_id)
            if record is None:
                if not holding:
                    return
                record = self._held[group_id] = _Held()
            record.holding, record.width = holding, width if holding else None
            if record.empty:
                del self._held[group_id]

    def _holding(self, group: PlanningGroup) -> bool:
        """Whether the group's gripper holds an object (``_held_width``), or, without a
        width, its last settled close was taken to."""
        if self._held_width(group) is not None:
            return True
        with self._held_lock:
            record = self._held.get(group.id)
            return record is not None and record.holding

    def _held_width(self, group: PlanningGroup) -> float | None:
        """Where the group's gripper settled on the object it holds; None when it holds none
        or its width is unknown.

        A gripper that has since opened well past that width (opened by another command,
        or a robot reset) holds nothing any more.
        """
        with self._held_lock:
            record = self._held.get(group.id)
            width = None if record is None or not record.holding else record.width
        if width is None:
            return None
        position = self._get_group_gripper_position(group)
        if position is not None and position > width + _HELD_OPEN_MARGIN:
            self._set_holding(group.id, False, None)
            return None
        return width

    def _settle_gripper(self, task_name: str, target: float) -> GripperSettle:
        """Wait for a gripper command to settle: where the normalized readback stopped.

        A task that tracks settling itself (each tick a reading, as on a lockstep
        coordinator) says when; otherwise the readback is polled until it stops changing.
        An open counts as arrived within ``open_tolerance``: jaws at the open stop halt
        short of the commanded extreme.
        """
        config = self.config.grasp_verification
        coordinator = self._control_coordinator

        def read() -> float | None:
            values = coordinator.task_invoke(task_name, "get_normalized", {})
            return float(values[0]) if values else None

        if coordinator.task_invoke(task_name, "settled", {}) is None:
            arrival = config.open_tolerance if target >= config.open_position else None
            return await_gripper_settle(read, target, config, arrival_tolerance=arrival)
        start = time.monotonic()
        while not (state := coordinator.task_invoke(task_name, "settled", {})).settled:
            if time.monotonic() > start + config.timeout:
                logger.warning("Gripper did not settle in time", task=task_name)
                break
            time.sleep(min(config.poll_interval, 0.02))
        return GripperSettle(state.settled, read(), state.moved, time.monotonic() - start)

    def _resolve_pose_group(
        self, planning_group: PlanningGroupID | None
    ) -> PlanningGroup | CommandResult:
        return self._resolve_group_with_capability(planning_group, "pose")

    def _resolve_any_group(
        self, planning_group: PlanningGroupID | None
    ) -> PlanningGroup | CommandResult:
        """The named group of any kind, or the only pose-targetable one."""
        if planning_group is None or self._world_monitor is None:
            return self._resolve_pose_group(planning_group)
        try:
            return self._world_monitor.planning_groups.get(planning_group)
        except KeyError:
            return CommandResult(CommandStatus.REJECTED, f"Unknown group: {planning_group}")

    def _resolve_gripper_group(
        self, planning_group: PlanningGroupID | None
    ) -> PlanningGroup | CommandResult:
        return self._resolve_group_with_capability(planning_group, "gripper")

    def _resolve_group_with_capability(
        self,
        planning_group: PlanningGroupID | None,
        capability: Literal["pose", "gripper"],
    ) -> PlanningGroup | CommandResult:
        if self._world_monitor is None:
            return CommandResult(CommandStatus.FAILED, "Planning is not initialized")
        groups = self._world_monitor.planning_groups.list()

        def is_capable(group: PlanningGroup) -> bool:
            if capability == "pose":
                return group.has_pose_target
            return self._group_gripper_task(group) is not None

        if planning_group is not None:
            try:
                group = self._world_monitor.planning_groups.get(planning_group)
            except KeyError:
                return CommandResult(CommandStatus.REJECTED, f"Unknown group: {planning_group}")
            if not is_capable(group):
                return CommandResult(
                    CommandStatus.REJECTED,
                    f"Planning group '{group.id}' is not {capability}-capable",
                )
            return group

        candidates = tuple(group for group in groups if is_capable(group))
        if len(candidates) != 1:
            return CommandResult(
                CommandStatus.REJECTED,
                f"Expected one {capability}-capable planning group, found {len(candidates)}",
            )
        return candidates[0]

    @rpc
    def stop(self) -> None:
        """Stop the manipulation module."""
        logger.info("Stopping ManipulationModule")

        with self._command_lock:
            with self._lock:
                self._started = False
                executing = self._state is OperationStatus.EXECUTING
            execution_manager = getattr(self, "_execution_manager", None)
            # The coordinator may already have closed its RPC service. Only
            # contact it when this module still owns active or uncertain motion.
            if execution_manager is not None and executing:
                cancellation = self.cancel()
                if cancellation.status in {
                    ExecutionStatus.UNCERTAIN,
                    ExecutionStatus.FAULT,
                    ExecutionStatus.TIMED_OUT,
                    ExecutionStatus.EXECUTING,
                }:
                    logger.error(
                        "Shutdown could not confirm coordinator trajectory safety: %s",
                        cancellation.message,
                    )
            else:
                epoch, _ = self._invalidate()
                self._dismiss_preview()
                self._finish(epoch, self.get_error(), expected=None)
            if execution_manager is not None:
                execution_manager.close()

        # Stop TF thread
        if self._tf_thread is not None:
            self._tf_stop_event.set()
            self._tf_thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
            self._tf_thread = None

        # Stop world monitor (includes visualization thread)
        if self._world_monitor is not None:
            self._world_monitor.stop_all_monitors()

        super().stop()
        self._started = False


def _move_failure(status: PlanStatus, message: str) -> MoveResult:
    return MoveResult(PlanResult(status, message), None, (0.0, 0.0, 0.0), True)


def _first_point(plan: GeneratedPlan) -> dict[str, float]:
    """Where a plan starts, by joint."""
    trajectory = plan.trajectory
    return dict(zip(trajectory.joint_names, trajectory.points[0].positions, strict=True))


def _pose_options(
    targets: Mapping[PlanningGroupID, Pose | Sequence[Pose]], world_frame: str
) -> dict[PlanningGroupID, list[PoseStamped]] | str:
    """Each group's candidate poses stamped in the world frame, or why they are invalid."""
    options: dict[PlanningGroupID, list[PoseStamped]] = {}
    for group_id, poses in targets.items():
        listed = [poses] if isinstance(poses, Pose) else list(poses)
        if not listed or any(getattr(p, "frame_id", "") not in ("", world_frame) for p in listed):
            return f"{group_id!r} needs at least one pose in {world_frame!r}"
        options[group_id] = [
            PoseStamped(frame_id=world_frame, position=p.position, orientation=p.orientation)
            for p in listed
        ]
    return options


def _last_point(plan: GeneratedPlan) -> dict[str, float]:
    """Where a plan ends, by joint."""
    trajectory = plan.trajectory
    return dict(zip(trajectory.joint_names, trajectory.points[-1].positions, strict=True))


def _matrix(pose: Pose | PoseStamped) -> np.ndarray:
    return pose_to_matrix(Pose(position=pose.position, orientation=pose.orientation))


def _relative(start: PoseStamped, target: PoseStamped) -> Transform:
    """The world-frame move from ``start`` to ``target``: the translation between them and
    the rotation that turns one into the other (the Cartesian planner's relative waypoint)."""
    begin, end = _matrix(start), _matrix(target)
    rotation = Rotation.from_matrix(end[:3, :3] @ begin[:3, :3].T).as_quat()
    return Transform(
        translation=Vector3(*(end[:3, 3] - begin[:3, 3]).tolist()),
        rotation=Quaternion(*rotation.tolist()),
    )


def _delta(start: PoseStamped, target: PoseStamped) -> tuple[float, float, float]:
    move = _matrix(target)[:3, 3] - _matrix(start)[:3, 3]
    return (float(move[0]), float(move[1]), float(move[2]))


def _pose_error(pose: PoseStamped, target: PoseStamped) -> tuple[float, float]:
    """Distance (m) and angle (rad) between two poses."""
    a, b = _matrix(pose), _matrix(target)
    distance = float(np.linalg.norm(a[:3, 3] - b[:3, 3]))
    angle = float(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude())
    return distance, angle


@dataclass
class _Held:
    """What one planning group's gripper holds.

    Attributes:
        holding: Its last settled close stopped on an object (``set_gripper_position``).
        width: Where its jaws settled on it, 0.0 closed .. 1.0 open; None when unknown.
        carried: The planner box ``hold_object`` attached to its tool tip.
        riding: The voxel map cut riding on its tool tip.
        place: The voxel map cut of the place the object left.
    """

    holding: bool = False
    width: float | None = None
    carried: str | None = None
    riding: str | None = None
    place: str | None = None

    @property
    def empty(self) -> bool:
        return (
            not self.holding
            and self.carried is None
            and self.riding is None
            and (self.place is None)
        )


def _yaw(degrees: float) -> Quaternion:
    """A turn about the world z axis."""
    x, y, z, w = Rotation.from_euler("z", degrees, degrees=True).as_quat()
    return Quaternion(float(x), float(y), float(z), float(w))


@dataclass(frozen=True)
class _MeasuredLink:
    """A ``tf_extra_links`` link a measured joint outside the model moves: the joint, the
    joint-state name measuring it, and how its position follows that reading."""

    joint: JointDescription
    source: str
    multiplier: float = 1.0
    offset: float = 0.0


def _measured_links(model: RobotModelConfig) -> dict[str, _MeasuredLink]:
    """Each ``tf_measured_joints`` joint by its child link, with the name measuring it; and
    each joint that mimics one of them (a second finger), following the same reading."""
    if not model.tf_measured_joints:
        return {}
    loaded = model.model.load()
    links: dict[str, _MeasuredLink] = {}
    for name, source in model.tf_measured_joints.items():
        joint = loaded.get_joint(name)
        if joint is None:
            raise ValueError(f"tf_measured_joints: the model has no joint {name!r}")
        links[joint.child_link] = _MeasuredLink(joint, source)
    for joint in loaded.joints:
        if joint.mimic is None or joint.name in model.tf_measured_joints:
            continue
        leader, multiplier, offset = joint.mimic
        if (reading := model.tf_measured_joints.get(leader)) is not None:
            links[joint.child_link] = _MeasuredLink(joint, reading, multiplier, offset)
    return links


def _floor(z: float) -> StaticObstacle:
    """A floor slab whose top is at height ``z``, keeping plans above the table."""
    thickness = 0.2
    return StaticObstacle(
        name="floor", position=(0.7, 0.0, z - thickness / 2), dimensions=(0.6, 1.2, thickness)
    )


def _world_edge(child: str, pose: Pose, stamp: float) -> Transform:
    """``child``'s pose in the world as a TF edge stamped ``stamp``."""
    return Transform(
        translation=pose.position,
        rotation=pose.orientation,
        frame_id="world",
        child_frame_id=child,
        ts=stamp,
    )
