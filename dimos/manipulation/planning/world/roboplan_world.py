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

"""RoboPlan-backed manipulation world implementation.

This adapter imports RoboPlan at module load time. The factory imports this module
only when the RoboPlan backend is requested, so default planning paths do not need
the optional dependency installed.
"""

from __future__ import annotations

from collections.abc import Sequence
from contextlib import contextmanager
from copy import deepcopy
from dataclasses import dataclass, field, replace
from pathlib import Path
from threading import RLock
from typing import TYPE_CHECKING, Any

import numpy as np

try:
    import roboplan.core as roboplan_core
except ImportError as exc:
    raise ImportError(
        "RoboPlanWorld requires the optional roboplan dependency. "
        "Install the manipulation extra before selecting the roboplan backend."
    ) from exc

from dimos.manipulation.planning.groups.models import PlanningGroup
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.groups.utils import joint_state_to_ordered_positions
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.enums import ObstacleType
from dimos.manipulation.planning.spec.joint_space import CoordinateTopology
from dimos.manipulation.planning.spec.models import (
    Obstacle,
    PlanningGroupID,
)
from dimos.manipulation.planning.spec.validation import (
    PreparedRobotModel,
    validate_obstacle,
)
from dimos.manipulation.planning.world.roboplan_model import (
    ROBOPLAN_WORLD_FRAME,
    RoboPlanGroup,
    RoboPlanModel,
    build_roboplan_model,
)
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.utils.logging_config import setup_logger
from dimos.utils.transform_utils import matrix_to_pose, pose_to_matrix

if TYPE_CHECKING:
    from collections.abc import Generator

    from numpy.typing import NDArray

logger = setup_logger()


@dataclass
class _RoboPlanRobotData:
    prepared: PreparedRobotModel
    lower_limits: NDArray[np.float64] | None = None
    upper_limits: NDArray[np.float64] | None = None

    @property
    def config(self) -> RobotModelConfig:
        return self.prepared.config


@dataclass
class RoboPlanContext:
    """DimOS context wrapper for RoboPlan world state."""

    q: NDArray[np.float64] = field(default_factory=lambda: np.empty(0, dtype=np.float64))
    native: roboplan_core.SceneContext | None = field(default=None, repr=False)


class RoboPlanWorld:
    """WorldSpec implementation backed by RoboPlan scene and collision queries."""

    def __init__(self, enable_viz: bool = False, **_: object) -> None:
        self._scene: Any | None = None
        self._model: RoboPlanModel | None = None
        self._enable_viz = enable_viz
        if enable_viz:
            logger.warning("RoboPlanWorld does not currently provide manipulation visualization")

        self._model_data: _RoboPlanRobotData | None = None
        self._planning_groups = PlanningGroupRegistry()
        self._obstacles: dict[str, Obstacle] = {}
        # Obstacles carried by a robot link, by id: the link and the obstacle's pose in it.
        self._attached: dict[str, tuple[str, NDArray[np.float64]]] = {}
        self._has_authoritative_state = False
        self._finalized = False
        self._usable = True
        self._live_context = RoboPlanContext()
        self._state_lock = RLock()
        self._lock = RLock()

    # Model Management

    def load_model(self, prepared: PreparedRobotModel) -> None:
        """Register the logical robot model for :meth:`finalize`."""
        if self._finalized:
            raise RuntimeError("Cannot load a model after the world is finalized")
        if self._model_data is not None:
            raise ValueError("A model is already loaded")
        config = prepared.config
        self._validate_planning_group_config(config)
        self._validate_model_config(config)
        self._model_data = _RoboPlanRobotData(prepared=prepared)
        self._planning_groups = PlanningGroupRegistry(config.planning_groups)
        self._live_context.q = np.zeros(len(config.joint_names), dtype=np.float64)

    def get_prepared_model(self) -> PreparedRobotModel:
        """Get the immutable prepared robot model."""
        return self._get_model_data().prepared

    def ordered_joint_positions(self, joint_state: JointState) -> NDArray[np.float64]:
        """Return a canonical joint state in configured model order."""
        return self._joint_state_to_q(joint_state)

    def is_ready(self) -> bool:
        """Return whether authoritative state is available for planning."""
        with self._state_lock:
            return self._model_data is not None and self._has_authoritative_state

    def planning_group(self, group_ids: Sequence[PlanningGroupID]) -> RoboPlanGroup | None:
        """Return the native group generated for a public group selection."""
        return self._require_model().groups.get(frozenset(group_ids))

    def all_planning_group(self) -> RoboPlanGroup:
        """Return the generated group spanning every canonical model joint."""
        return self._require_model().all_group

    def native_link_name(self, canonical_name: str) -> str:
        """Return a canonical model link name for the backend."""
        return canonical_name

    # Obstacle Management

    def add_obstacle(self, obstacle: Obstacle) -> str | None:
        """Add a supported obstacle to the RoboPlan scene."""
        with self._lock:
            self._require_finalized()
            self._validate_obstacle(obstacle, allow_empty_name=True)
            obstacle_id = obstacle.name
            if not obstacle_id:
                return None
            if obstacle_id in self._obstacles:
                return None
            snapshot = deepcopy(obstacle)
            self._add_obstacle_to_scene(snapshot, obstacle_id)
            self._obstacles[obstacle_id] = snapshot
            return obstacle_id

    def remove_obstacle(self, obstacle_id: str) -> bool:
        """Remove an obstacle from the RoboPlan scene."""
        with self._lock:
            self._require_finalized()
            if obstacle_id not in self._obstacles:
                return False
            scene = self._require_scene()
            if self._attached.pop(obstacle_id, None) is not None:
                scene.detachObject(obstacle_id)
            scene.removeGeometry(obstacle_id)
            del self._obstacles[obstacle_id]
            return True

    def attach_obstacle(self, obstacle_id: str, link: str, touch_links: Sequence[str] = ()) -> bool:
        """Carry an obstacle on a robot link, as it is now, e.g. an object in the gripper.

        From here it moves with ``link`` and is checked against every other obstacle
        (static obstacles are not checked against each other); it may touch ``link``
        and ``touch_links``, such as the fingers holding it. False if there is no such
        obstacle or it is already attached.

        Attach it only once it is clear of the other obstacles: an object still
        touching one puts every plan's start in collision.
        """
        with self._lock:
            self._require_finalized()
            if obstacle_id not in self._obstacles or obstacle_id in self._attached:
                return False
            links = self._robot_links()
            if unknown := sorted({link, *touch_links} - links):
                raise ValueError(f"attach_obstacle names links the robot does not have: {unknown}")
            scene = self._require_scene()
            with self._live_scratch_context() as ctx:
                live_q = self._full_scene_q(ctx)
                in_link = np.linalg.inv(self.get_link_pose(ctx, link)) @ pose_to_matrix(
                    self._obstacles[obstacle_id].pose
                )
            try:
                # attachObject keeps the object where it is relative to the link at the
                # scene's joint positions, which the last collision check or plan left
                # anywhere: put the scene at the live robot state first.
                scene.setJointPositions(live_q)
                scene.attachObject(obstacle_id, link, list(touch_links))
                if others := self._static_pairs(obstacle_id):
                    scene.setCollisions(others, True)
            except Exception:
                self._usable = False
                raise
            self._attached[obstacle_id] = (link, in_link)
            return True

    def detach_obstacle(self, obstacle_id: str) -> bool:
        """Leave an attached obstacle where it is now, a static obstacle again.

        The links that held it are checked against it again: a link still touching
        it puts every plan's start in collision. Back the link off with an unchecked
        move, or remove the obstacle.
        """
        with self._lock:
            self._require_finalized()
            if obstacle_id not in self._attached:
                return False
            scene = self._require_scene()
            with self._live_scratch_context() as ctx:
                live_q = self._full_scene_q(ctx)
                left_at = self._carried_pose(ctx, obstacle_id)
            try:
                # As in attach_obstacle: "where it is now" is at the live robot state.
                scene.setJointPositions(live_q)
                scene.detachObject(obstacle_id)
                # Static again: unchecked against the other static obstacles, still
                # checked against what a link carries.
                if others := self._static_pairs(obstacle_id):
                    scene.setCollisions(others, False)
            except Exception:
                self._usable = False
                raise
            del self._attached[obstacle_id]
            self._obstacles[obstacle_id] = replace(self._obstacles[obstacle_id], pose=left_at)
            return True

    def update_obstacle(self, obstacle: Obstacle) -> bool:
        """Atomically replace a complete obstacle. False while a link carries it."""
        with self._lock:
            self._require_finalized()
            self._validate_obstacle(obstacle)
            snapshot = deepcopy(obstacle)
            obstacle_id = snapshot.name
            if obstacle_id not in self._obstacles or obstacle_id in self._attached:
                return False
            scene = self._require_scene()
            try:
                scene.removeGeometry(obstacle_id)
                self._add_obstacle_to_scene(snapshot, obstacle_id)
            except Exception:
                self._usable = False
                raise
            self._obstacles[obstacle_id] = snapshot
            return True

    def update_obstacle_pose(self, obstacle_id: str, pose: PoseStamped) -> bool:
        """Atomically update only an obstacle pose. False while a link carries it."""
        with self._lock:
            self._require_finalized()
            replacement_pose = deepcopy(pose)
            matrix = pose_to_matrix(replacement_pose)
            if not np.isfinite(matrix).all():
                raise ValueError("Obstacle pose must contain only finite values")
            if obstacle_id not in self._obstacles or obstacle_id in self._attached:
                return False
            scene = self._require_scene()
            try:
                scene.updateGeometryPlacement(obstacle_id, ROBOPLAN_WORLD_FRAME, matrix)
            except Exception:
                self._usable = False
                raise
            self._obstacles[obstacle_id] = replace(
                self._obstacles[obstacle_id],
                pose=replacement_pose,
            )
            return True

    def clear_obstacles(self) -> None:
        """Remove all tracked obstacles."""
        with self._lock:
            self._require_finalized()
            for obstacle_id in list(self._obstacles.keys()):
                self.remove_obstacle(obstacle_id)

    def get_obstacles(self) -> list[Obstacle]:
        """Get all obstacles currently tracked by DimOS, carried ones where they are now."""
        with self._lock:
            self._require_finalized()
            obstacles = deepcopy(self._obstacles)
            for obstacle_id in self._attached:
                pose = self.get_obstacle_pose(obstacle_id)
                assert pose is not None
                obstacles[obstacle_id] = replace(obstacles[obstacle_id], pose=pose)
            return list(obstacles.values())

    def get_obstacle_pose(self, obstacle_id: str) -> PoseStamped | None:
        """Where an obstacle is now; one a link carries is at the live robot state."""
        with self._lock:
            self._require_finalized()
            if obstacle_id not in self._obstacles:
                return None
            if obstacle_id not in self._attached:
                return deepcopy(self._obstacles[obstacle_id].pose)
            with self._live_scratch_context() as ctx:
                return self._carried_pose(ctx, obstacle_id)

    def attached_obstacles(self) -> set[str]:
        """The ids of the obstacles a robot link carries."""
        with self._lock:
            return set(self._attached)

    # Lifecycle

    def finalize(self) -> None:
        """Build one immutable robot model and materialize pending obstacles."""
        with self._lock:
            self._require_usable()
            if self._finalized:
                return
            model = build_roboplan_model(
                self.get_prepared_model(),
                self._planning_groups,
                _create_scene,
            )
            self._model = model
            self._scene = model.scene
            try:
                robot = self._get_model_data()
                lower, upper = robot.prepared.joint_space.position_limits()
                robot.lower_limits = lower
                robot.upper_limits = upper
                for obstacle_id, obstacle in self._obstacles.items():
                    self._add_obstacle_to_scene(obstacle, obstacle_id)
            except BaseException:
                self._scene = None
                self._model = None
                raise
            self._finalized = True

    @property
    def is_finalized(self) -> bool:
        """Check whether the scene is finalized."""
        return self._finalized

    # Context Management

    def get_live_context(self) -> RoboPlanContext:
        """Get the live context that mirrors robot state."""
        self._require_finalized()
        return self._live_context

    @contextmanager
    def scratch_context(self) -> Generator[RoboPlanContext, None, None]:
        """Create a per-consumer context with independent collision scratch."""
        with self._state_lock:
            self._require_finalized()
            ctx = RoboPlanContext(q=self._live_context.q.copy())
        yield ctx

    def sync_from_joint_state(self, joint_state: JointState) -> None:
        """Sync live context from a driver joint-state message."""
        if not self._finalized:
            return
        q = self._joint_state_to_q(joint_state)
        with self._state_lock:
            self._live_context.q = q
            self._has_authoritative_state = True

    # State Operations

    def set_joint_state(self, ctx: RoboPlanContext, joint_state: JointState) -> None:
        """Set robot joint state in a context."""
        self._require_finalized()
        ctx.q = self._joint_state_to_q(joint_state)

    def get_joint_state(self, ctx: RoboPlanContext) -> JointState:
        """Get robot joint state from a context."""
        model_data = self._get_model_data()
        q = ctx.q
        if not len(q):
            q = np.zeros(len(model_data.config.joint_names), dtype=np.float64)
        return JointState(name=model_data.config.joint_names, position=q.astype(float).tolist())

    # Collision Checking

    def is_collision_free(self, ctx: RoboPlanContext) -> bool:
        """Check if the robot configuration in a context is collision-free."""
        self._require_finalized()
        return not self._has_collisions(ctx, ctx.q)

    def get_min_distance(self, ctx: RoboPlanContext) -> float:
        """Get minimum signed distance.

        RoboPlan signed-distance semantics are not verified yet, so do not return
        a misleading approximation.
        """
        raise NotImplementedError("RoboPlanWorld.get_min_distance is not implemented")

    def check_config_collision_free(self, joint_state: JointState) -> bool:
        """Check a joint state using a scratch collision context."""
        with self.scratch_context() as ctx:
            self.set_joint_state(ctx, joint_state)
            return self.is_collision_free(ctx)

    def check_edge_collision_free(
        self,
        start: JointState,
        end: JointState,
        step_size: float = 0.05,
    ) -> bool:
        """Check if an interpolated edge is collision-free."""
        self._require_finalized()
        q_start = self._joint_state_to_q(start)
        q_end = self._joint_state_to_q(end)
        with self.scratch_context() as ctx:
            return not self._call_path_collision_checker(ctx, q_start, q_end, step_size)

    # Forward Kinematics

    def get_ee_pose(self, ctx: RoboPlanContext) -> PoseStamped:
        """Get end-effector pose if RoboPlan exposes FK."""
        model_data = self._get_model_data()
        group_id = self._primary_pose_group_id_for_config(model_data.config)
        if group_id is None:
            raise ValueError("Model has no pose-targetable planning group")
        return self.get_group_ee_pose(ctx, group_id)

    def get_group_ee_pose(self, ctx: RoboPlanContext, group_id: PlanningGroupID) -> PoseStamped:
        """Get planning-group tip pose if RoboPlan exposes FK."""
        group = self._planning_group_from_id(group_id)
        if group.tip_link is None:
            raise ValueError(f"Planning group '{group_id}' has no tip link")
        mat = self.get_link_pose(ctx, group.tip_link)
        pose = matrix_to_pose(mat)
        return PoseStamped(
            frame_id="world",
            position=[pose.position.x, pose.position.y, pose.position.z],
            orientation=[
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ],
        )

    def get_link_pose(self, ctx: RoboPlanContext, link_name: str) -> NDArray[np.float64]:
        """Get link pose as a 4x4 homogeneous transform."""
        q = ctx.q
        with self._lock:
            scene_q = self._full_scene_q(ctx, overlay=q)
            result = self._query_context(ctx).forwardKinematics(
                scene_q,
                link_name,
                "",
            )
        return np.asarray(result, dtype=np.float64)

    def get_jacobian(self, ctx: RoboPlanContext) -> NDArray[np.float64]:
        """Get end-effector Jacobian if RoboPlan exposes a compatible API."""
        model_data = self._get_model_data()
        group_id = self._primary_pose_group_id_for_config(model_data.config)
        if group_id is None:
            raise ValueError("Model has no pose-targetable planning group")
        return self.get_group_jacobian(ctx, group_id)

    def get_group_jacobian(
        self, ctx: RoboPlanContext, group_id: PlanningGroupID
    ) -> NDArray[np.float64]:
        """Get a planning-group Jacobian in planning-group joint order."""
        group = self._planning_group_from_id(group_id)
        if group.tip_link is None:
            raise ValueError(f"Planning group '{group_id}' has no tip link")
        scene = self._require_scene()
        with self._lock:
            scene_q = self._full_scene_q(ctx)
            scene.setJointPositions(scene_q)
            result = scene.computeFrameJacobian(
                scene_q,
                group.tip_link,
                True,
            )
        arr = np.asarray(result, dtype=np.float64)
        if arr.shape[0] != 6:
            raise ValueError(f"Unexpected RoboPlan Jacobian shape: {arr.shape}; expected 6 x n")
        scene_joint_order = list(scene.getJointNames())
        if arr.shape[1] == len(scene_joint_order):
            return arr[:, [scene_joint_order.index(name) for name in group.joint_names]]
        raise ValueError(
            f"Unexpected RoboPlan Jacobian shape: {arr.shape}; cannot project group '{group_id}'"
        )

    # PlannerSpec for native RoboPlan planning

    def _validate_model_config(self, config: RobotModelConfig) -> None:
        if not config.joint_names:
            raise ValueError("RoboPlanWorld requires explicit joint_names")
        if config.base_pose.frame_id not in ("", "world"):
            raise ValueError("RoboPlanWorld base_pose frame_id must be empty or 'world'")

    def _validate_planning_group_config(self, config: RobotModelConfig) -> None:
        """Validate planning groups before mutating backend state."""
        PlanningGroupRegistry(config.planning_groups)

    def _planning_group_from_id(self, group_id: PlanningGroupID) -> PlanningGroup:
        return self._planning_groups.get(group_id)

    def _primary_pose_group_id_for_config(self, config: RobotModelConfig) -> PlanningGroupID | None:
        return self._planning_groups.primary_pose_group_id()

    def _get_model_data(self) -> _RoboPlanRobotData:
        if self._model_data is None:
            raise RuntimeError("Model is not loaded")
        return self._model_data

    def _joint_state_to_q(self, joint_state: JointState) -> NDArray[np.float64]:
        model_data = self._get_model_data()
        return joint_state_to_ordered_positions(
            joint_state,
            joint_names=model_data.config.joint_names,
        )

    def _require_finalized(self) -> None:
        self._require_usable()
        if not self._finalized:
            raise RuntimeError("World must be finalized first")

    def _require_usable(self) -> None:
        if not self._usable:
            raise RuntimeError("Planning world is invalid and must be reconstructed")

    def _require_scene(self) -> Any:
        self._require_usable()
        if self._scene is None:
            raise RuntimeError("RoboPlan scene is not initialized; finalize the world first")
        return self._scene

    def _require_model(self) -> RoboPlanModel:
        self._require_usable()
        if self._model is None:
            raise RuntimeError("RoboPlan model is not initialized; finalize the world first")
        return self._model

    @contextmanager
    def parametrization_model(self) -> Generator[RoboPlanModel, None, None]:
        """Yield the finalized trajectory model under the world scene lock."""
        with self._lock:
            yield self._require_model()

    def _query_context(self, ctx: RoboPlanContext) -> roboplan_core.SceneContext:
        """Refresh consumer scratch after geometry edits, under the scene lock.

        The lock also excludes concurrent geometry placement updates. Native
        planners and the Python Jacobian/path bindings still require Scene and
        retain the same lock until upstream exposes context overloads.
        """
        scene = self._require_scene()
        if ctx.native is not None and ctx.native.getScene() is not scene:
            raise ValueError("RoboPlan context belongs to another world")
        if ctx.native is None or not ctx.native.isGeometryCurrent():
            ctx.native = roboplan_core.SceneContext(scene)
        return ctx.native

    def _full_scene_q(
        self,
        ctx: RoboPlanContext,
        overlay: NDArray[np.float64] | None = None,
    ) -> NDArray[np.float64]:
        group = self._require_model().all_group
        positions = self._current_positions(ctx, overlay)
        circle_names = {
            coordinate.name
            for coordinate in self.get_prepared_model().joint_space.coordinates
            if coordinate.topology is CoordinateTopology.CIRCLE
        }
        group_positions: list[float] = []
        for name in group.public_names:
            value = positions[name]
            if name in circle_names:
                group_positions.extend((float(np.cos(value)), float(np.sin(value))))
            else:
                group_positions.append(value)
        q = np.asarray(group_positions, dtype=np.float64)
        return np.asarray(
            self._query_context(ctx).toFullJointPositions(group.name, q), dtype=np.float64
        )

    @contextmanager
    def _live_scratch_context(self) -> Generator[RoboPlanContext, None, None]:
        """A scratch context at the live robot state; raises before the first joint state."""
        if not self._has_authoritative_state:
            raise RuntimeError("No live joint state yet: the robot pose is unknown")
        with self.scratch_context() as ctx:
            yield ctx

    def _carried_pose(self, ctx: RoboPlanContext, obstacle_id: str) -> PoseStamped:
        """The world pose of an attached obstacle with the robot as in ``ctx``."""
        link, in_link = self._attached[obstacle_id]
        pose = matrix_to_pose(self.get_link_pose(ctx, link) @ in_link)
        return PoseStamped(
            frame_id=self._obstacles[obstacle_id].pose.frame_id,
            position=pose.position,
            orientation=pose.orientation,
        )

    def _static_pairs(self, obstacle_id: str) -> list[tuple[str, str]]:
        """An obstacle paired with every other obstacle that no link carries."""
        return [
            (obstacle_id, other)
            for other in self._obstacles
            if other != obstacle_id and other not in self._attached
        ]

    def _robot_links(self) -> set[str]:
        joints = self.get_prepared_model().description.joints
        return {link for joint in joints for link in (joint.parent_link, joint.child_link)}

    def _current_positions(
        self,
        ctx: RoboPlanContext | None = None,
        overlay: NDArray[np.float64] | None = None,
    ) -> dict[str, float]:
        context = ctx if ctx is not None else self._live_context
        model_data = self._get_model_data()
        q = overlay if overlay is not None else context.q
        if len(q) != len(model_data.config.joint_names):
            raise RuntimeError("Missing authoritative model state")
        return dict(zip(model_data.config.joint_names, map(float, q), strict=True))

    def _has_collisions(
        self,
        ctx: RoboPlanContext,
        q: NDArray[np.float64],
    ) -> bool:
        with self._lock:
            scene_q = self._full_scene_q(ctx, overlay=q)
            return bool(self._query_context(ctx).hasCollisions(scene_q))

    def _call_path_collision_checker(
        self,
        ctx: RoboPlanContext,
        q_start: NDArray[np.float64],
        q_end: NDArray[np.float64],
        step_size: float,
    ) -> bool:
        with self._lock:
            scene = self._require_scene()
            scene_q_start = self._full_scene_q(ctx, overlay=q_start)
            scene_q_end = self._full_scene_q(ctx, overlay=q_end)
            scene.setJointPositions(scene_q_start)
            return bool(
                roboplan_core.hasCollisionsAlongPath(
                    scene,
                    scene_q_start,
                    scene_q_end,
                    step_size,
                    False,
                    True,
                )
            )

    def _add_obstacle_to_scene(self, obstacle: Obstacle, obstacle_id: str) -> None:
        scene = self._require_scene()
        self._add_geometry(scene, obstacle, obstacle_id)
        # Obstacles are not checked against each other: they never move, and an
        # overlap (the object and the scene at its edge) would put every robot pose
        # in collision. The robot is still checked against every obstacle.
        # An attached obstacle moves with the robot, so it is still checked against
        # this one.
        pairs = self._static_pairs(obstacle_id)
        pairs += [(obstacle_id, link) for link in obstacle.touch_links]
        if pairs:
            scene.setCollisions(pairs, False)

    def _add_geometry(self, scene: Any, obstacle: Obstacle, obstacle_id: str) -> None:
        matrix = pose_to_matrix(obstacle.pose)
        color = np.asarray(obstacle.color, dtype=np.float64)
        if obstacle.obstacle_type == ObstacleType.BOX:
            self._require_dimensions(obstacle, 3)
            width, height, depth = obstacle.dimensions
            scene.addBoxGeometry(
                obstacle_id,
                ROBOPLAN_WORLD_FRAME,
                roboplan_core.Box(width, height, depth),
                matrix,
                color,
            )
            return
        if obstacle.obstacle_type == ObstacleType.SPHERE:
            self._require_dimensions(obstacle, 1)
            (radius,) = obstacle.dimensions
            scene.addSphereGeometry(
                obstacle_id, ROBOPLAN_WORLD_FRAME, roboplan_core.Sphere(radius), matrix, color
            )
            return
        if obstacle.obstacle_type == ObstacleType.CYLINDER:
            self._require_dimensions(obstacle, 2)
            radius, length = obstacle.dimensions
            scene.addCylinderGeometry(
                obstacle_id,
                ROBOPLAN_WORLD_FRAME,
                roboplan_core.Cylinder(radius, length),
                matrix,
                color,
            )
            return
        if obstacle.obstacle_type == ObstacleType.MESH:
            if not obstacle.mesh_path:
                raise ValueError("MESH obstacle requires mesh_path")
            scene.addMeshGeometry(
                obstacle_id,
                ROBOPLAN_WORLD_FRAME,
                roboplan_core.Mesh(obstacle.mesh_path),
                matrix,
                color,
            )
            return
        if obstacle.obstacle_type == ObstacleType.OCTREE:
            scene.addOcTreeGeometry(
                obstacle_id,
                ROBOPLAN_WORLD_FRAME,
                _octree(obstacle),
                matrix,
                color,
            )
            return
        raise ValueError(f"Unsupported obstacle type: {obstacle.obstacle_type}")

    def _validate_obstacle(self, obstacle: Obstacle, *, allow_empty_name: bool = False) -> None:
        validate_obstacle(
            obstacle, pose_to_matrix(obstacle.pose), allow_empty_name=allow_empty_name
        )
        if unknown := sorted(set(obstacle.touch_links) - self._robot_links()):
            raise ValueError(f"Obstacle touch_links name links the robot does not have: {unknown}")

    def _require_dimensions(self, obstacle: Obstacle, n_dims: int) -> None:
        if len(obstacle.dimensions) != n_dims:
            raise ValueError(
                f"{obstacle.obstacle_type.name} obstacle requires {n_dims} dimensions, "
                f"got {len(obstacle.dimensions)}"
            )


def _octree(obstacle: Obstacle) -> Any:
    """Build a roboplan octree from an obstacle's occupied cell centers.

    Coal describes an octree cell as six numbers: center, edge length, cost and
    occupancy threshold. Every cell is occupied here, so cost is 1.0 against the
    default 0.5 threshold.
    """
    if obstacle.octree_resolution is None:
        raise ValueError("OCTREE obstacle requires octree_resolution")
    resolution = float(obstacle.octree_resolution)
    boxes = [
        np.array((x, y, z, resolution, 1.0, 0.5), dtype=np.float64) for x, y, z in obstacle.points
    ]
    return roboplan_core.OcTree(boxes, resolution)


def _create_scene(
    *, name: str, urdf: str, srdf: str, package_paths: Sequence[str], joint_limits: Path
) -> Any:
    description = roboplan_core.loadUrdfSceneDescriptionFromXml(urdf, package_paths)
    scene = roboplan_core.Scene(name, description)
    scene.importSrdf(srdf)
    scene.importJointLimitsFromConfig(roboplan_core.loadJointLimitsConfig(joint_limits))
    # Joints outside the planning groups retain this default. Zero can be
    # outside their URDF limits, as with OpenYAM's prismatic gripper.
    scene.setJointPositions(scene.clampToValidConfiguration(scene.getCurrentJointPositions()))
    return scene
