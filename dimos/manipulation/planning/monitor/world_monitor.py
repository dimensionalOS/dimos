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

"""World Monitor - keeps a motion backend in step with the real robot state and obstacles."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import replace
import threading
from typing import TYPE_CHECKING, Any

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.manipulation.planning.groups.identifiers import assert_valid_group_id
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.groups.utils import filter_joint_state_to_selected_joints
from dimos.manipulation.planning.monitor.robot_state_monitor import RobotStateMonitor
from dimos.manipulation.planning.monitor.world_obstacle_monitor import WorldObstacleMonitor
from dimos.manipulation.planning.spec.models import (
    PlanningSceneInfo,
    VisualizationSession,
    VisualizationStateFrame,
)
from dimos.manipulation.planning.spec.protocols import VisualizationSpec
from dimos.manipulation.planning.spec.validation import PreparedRobotModel, prepare_robot_model
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Sequence

    from dimos.manipulation.planning.backends.motion_backend import MotionBackend
    from dimos.manipulation.planning.spec.config import RobotModelConfig
    from dimos.manipulation.planning.spec.models import (
        CollisionObjectMessage,
        Obstacle,
        PlanningGroupID,
    )
    from dimos.msgs.vision_msgs.Detection3D import Detection3D
    from dimos.perception.experimental.object import Object

logger = setup_logger()


class WorldMonitor:
    """Feed a motion backend the robot's joint state and obstacles, and mirror them in a viewer.

    Thread-safe via RLock. Obstacles reach the viewer only after the backend accepts them.
    """

    def __init__(
        self,
        backend: MotionBackend,
        visualization: VisualizationSpec | None = None,
        state_max_age: float = 1.0,
    ) -> None:
        """
        Args:
            backend: The motion backend fed the state and obstacles.
            visualization: A viewer to mirror them in, if any.
            state_max_age: How old (seconds, wall clock) the joint state may be before it is
                stale. A stepped simulator's last reading stays valid while it waits: inf.
        """
        self._backend = backend
        self._state_max_age = state_max_age
        self._visualization = visualization
        self._lock = threading.RLock()
        # Keep renderer mutations and periodic publishes ordered.  Cancellation is
        # deliberately issued outside this lock so it can interrupt an animation.
        self._visualization_lock = threading.RLock()
        self._prepared_model: PreparedRobotModel | None = None
        self._planning_groups = PlanningGroupRegistry()
        # Every obstacle the backend holds, by name, as it was handed over.
        self._obstacles: dict[str, Obstacle] = {}
        # Names of the obstacles a robot link carries.
        self._attached: set[str] = set()
        self._state_monitor: RobotStateMonitor | None = None
        self._latest_joint_state: JointState | None = None
        self._obstacle_monitor: WorldObstacleMonitor | None = None
        self._viz_thread: threading.Thread | None = None
        self._viz_stop_event = threading.Event()
        self._viz_rate_hz: float = 10.0

    # Model Management

    def load_model(self, config: RobotModelConfig) -> None:
        """Load the one robot model into the backend and register its planning groups."""
        with self._lock:
            if self._prepared_model is not None:
                raise ValueError("A model is already loaded")
            self._validate_planning_group_config(config)
            prepared = prepare_robot_model(config)
            self._backend.load_model(prepared)
            self._prepared_model = prepared
            self._planning_groups = PlanningGroupRegistry(config.planning_groups)

    @property
    def planning_groups(self) -> PlanningGroupRegistry:
        """Registered public planning groups."""
        return self._planning_groups

    def planning_scene_info(self) -> PlanningSceneInfo:
        """Return a stable metadata snapshot of the initialized planning scene."""
        with self._lock:
            return PlanningSceneInfo(
                model=self.get_prepared_model(),
                planning_groups=tuple(self._planning_groups.list()),
            )

    def get_model_config(self) -> RobotModelConfig:
        """Get the configured model."""
        with self._lock:
            if self._prepared_model is None:
                raise RuntimeError("Model is not loaded")
            return self._prepared_model.config

    def get_prepared_model(self) -> PreparedRobotModel:
        """Get the immutable prepared model."""
        with self._lock:
            if self._prepared_model is None:
                raise RuntimeError("Model is not loaded")
            return self._prepared_model

    # Obstacle Management

    def get_obstacles(self) -> list[Obstacle]:
        """Return every obstacle the backend holds, as it was handed over."""
        with self._lock:
            return deepcopy(list(self._obstacles.values()))

    def add_obstacle(self, obstacle: Obstacle) -> str:
        """Add an obstacle and show it; return its name, or "" if that name is taken.

        Raises:
            ValueError: The backend refuses the obstacle; nothing changes.
        """
        with self._lock:
            if not self._backend.add_obstacle(obstacle):
                return ""
            self._obstacles[obstacle.name] = deepcopy(obstacle)
            if self._visualization is not None:
                try:
                    self._visualization.add_vis_obstacle(obstacle.name, obstacle)
                except Exception:
                    logger.exception("Obstacle visualization add failed for '%s'", obstacle.name)
            return obstacle.name

    def remove_obstacle(self, obstacle_id: str) -> bool:
        """Remove the named obstacle; False if there is none."""
        with self._lock:
            removed = self._backend.remove_obstacle(obstacle_id)
            if not removed:
                return False
            self._obstacles.pop(obstacle_id, None)
            self._attached.discard(obstacle_id)
            if self._visualization is not None:
                try:
                    self._visualization.remove_vis_obstacle(obstacle_id)
                except Exception:
                    logger.exception("Obstacle visualization remove failed for '%s'", obstacle_id)
            return True

    def attach_obstacle(self, obstacle_id: str, link: str, touch_links: Sequence[str] = ()) -> bool:
        with self._lock:
            if not self._backend.attach_obstacle(obstacle_id, link, touch_links):
                return False
            self._attached.add(obstacle_id)
            return True

    def _show_obstacle_pose(self, obstacle_id: str) -> None:
        """Call under ``self._lock``."""
        if self._visualization is None:
            return
        try:
            pose = self._backend.get_obstacle_pose(obstacle_id)
            if pose is not None:
                self._visualization.update_vis_obstacle_pose(obstacle_id, pose)
        except Exception:
            logger.exception("Obstacle visualization update failed for '%s'", obstacle_id)

    def update_obstacle_pose(self, obstacle_id: str, pose: PoseStamped) -> bool:
        """Move the named obstacle, keeping its shape; False if there is none.

        Raises:
            ValueError: The backend refuses the moved obstacle; nothing changes.
        """
        with self._lock:
            current = self._obstacles.get(obstacle_id)
            if current is None:
                return False
            moved = replace(current, pose=pose)
            if not self._backend.replace_obstacle(moved):
                return False
            self._obstacles[obstacle_id] = deepcopy(moved)
            if self._visualization is not None:
                try:
                    self._visualization.update_vis_obstacle_pose(obstacle_id, pose)
                except Exception:
                    logger.exception("Obstacle visualization update failed for '%s'", obstacle_id)
            return True

    def update_obstacle(self, obstacle: Obstacle) -> bool:
        """Swap the obstacle with the same name for this one; False if there is none.

        Raises:
            ValueError: The backend refuses the new obstacle; the old one stays.
        """
        with self._lock:
            if not self._backend.replace_obstacle(obstacle):
                return False
            self._obstacles[obstacle.name] = deepcopy(obstacle)
            if self._visualization is not None:
                try:
                    self._visualization.update_vis_obstacle(obstacle)
                except Exception:
                    logger.exception("Obstacle visualization update failed for '%s'", obstacle.name)
            return True

    def clear_obstacles(self) -> None:
        """Remove all obstacles."""
        with self._lock:
            self._backend.clear_obstacles()
            self._obstacles.clear()
            self._attached.clear()
            if self._obstacle_monitor is not None:
                self._obstacle_monitor.clear_tracking()
            if self._visualization is not None:
                try:
                    self._visualization.clear_vis_obstacles()
                except Exception:
                    logger.exception("Obstacle visualization clear failed")

    def show_grasp_proposals(self, candidates: GraspCandidateArray) -> None:
        """Forward display-only grasp proposals to the visualization backend.

        Proposals are not planning geometry, so nothing reaches the world; the
        lock is still taken because the backend is shared with obstacle and
        preview rendering.
        """
        with self._lock:
            if self._visualization is None:
                return
            try:
                self._visualization.show_grasp_proposals(candidates)
            except Exception:
                logger.exception("Grasp proposal visualization failed")

    # Monitor Control

    def start_state_monitor(self) -> None:
        """Start monitoring canonical model joint state."""
        with self._lock:
            if self._state_monitor is not None:
                logger.warning("State monitor already started")
                return
            config = self.get_model_config()
            monitor = RobotStateMonitor(
                backend=self._backend,
                lock=self._lock,
                joint_names=config.joint_names,
            )
            self._latest_joint_state = None

            def record_state(state: JointState) -> None:
                # RobotStateMonitor invokes callbacks under our shared lock.
                self._latest_joint_state = JointState(state)

            monitor.add_state_callback(record_state)
            monitor.start()
            self._state_monitor = monitor

    def start_obstacle_monitor(self) -> None:
        """Start monitoring obstacle updates."""
        with self._lock:
            if self._obstacle_monitor is not None:
                logger.warning("Obstacle monitor already started")
                return

            self._obstacle_monitor = WorldObstacleMonitor(
                parent=self,
            )
            self._obstacle_monitor.start()
            logger.info("Obstacle monitor started")

    def stop_all_monitors(self) -> None:
        """Stop all monitors and visualization thread."""
        # Stop visualization thread first (outside lock to avoid deadlock)
        self.stop_visualization_thread()

        with self._lock:
            if self._state_monitor is not None:
                self._state_monitor.stop()
                self._state_monitor = None

            if self._obstacle_monitor is not None:
                self._obstacle_monitor.stop()
                self._obstacle_monitor = None

            logger.info("All monitors stopped")

        if self._visualization is not None:
            self._visualization.cancel_preview_animation()
            # Wait for cancelled animation cleanup before releasing renderer resources.
            with self._visualization_lock:
                self._visualization.close()

    # Message Handlers

    def on_joint_state(self, msg: JointState) -> None:
        """Handle a canonical model joint-state message."""
        try:
            if self._state_monitor is not None:
                self._state_monitor.on_joint_state(msg)
        except Exception as e:
            logger.error(f"[WorldMonitor] Exception in on_joint_state: {e}")
            import traceback

            logger.error(traceback.format_exc())

    def on_collision_object(self, msg: CollisionObjectMessage) -> None:
        """Handle collision object message."""
        if self._obstacle_monitor is not None:
            self._obstacle_monitor.on_collision_object(msg)

    def on_detections(self, detections: list[Detection3D]) -> None:
        """Handle perception detections (Detection3D from dimos.msgs.vision_msgs)."""
        if self._obstacle_monitor is not None:
            self._obstacle_monitor.on_detections(detections)

    def on_objects(self, objects: object) -> None:
        """Handle Object detections from ObjectDB (preserves object_id)."""
        if self._obstacle_monitor is not None and isinstance(objects, list):
            self._obstacle_monitor.on_objects(objects)

    def refresh_obstacles(self, min_duration: float = 0.0) -> list[dict[str, Any]]:
        """Refresh perception obstacles from cache. Returns list of added obstacles."""
        if self._obstacle_monitor is not None:
            return self._obstacle_monitor.refresh_obstacles(min_duration)
        return []

    def remove_object_obstacle(self, object_id: str) -> bool:
        """Remove a single object's obstacle from the planning world."""
        if self._obstacle_monitor is not None:
            return self._obstacle_monitor.remove_object_obstacle(object_id)
        return False

    def clear_perception_obstacles(self) -> int:
        """Remove all perception obstacles. Returns count removed."""
        if self._obstacle_monitor is not None:
            return self._obstacle_monitor.clear_perception_obstacles()
        return 0

    def get_perception_status(self) -> dict[str, int]:
        """Get perception obstacle status."""
        if self._obstacle_monitor is not None:
            return self._obstacle_monitor.get_perception_status()
        return {"cached": 0, "added": 0}

    def get_cached_objects(self) -> list[Object]:
        """Get cached Object instances from perception."""
        if self._obstacle_monitor is not None:
            return self._obstacle_monitor.get_cached_objects()
        return []

    def list_cached_detections(self) -> list[dict[str, Any]]:
        """List cached detections from perception."""
        if self._obstacle_monitor is not None:
            return self._obstacle_monitor.list_cached_detections()
        return []

    def list_added_obstacles(self) -> list[dict[str, Any]]:
        """List perception obstacles currently in the planning world."""
        if self._obstacle_monitor is not None:
            return self._obstacle_monitor.list_added_obstacles()
        return []

    # State Access

    def get_current_joint_state(self) -> JointState | None:
        """Get current joint state. Returns None if not yet received."""
        with self._lock:
            return JointState(self._latest_joint_state) if self._latest_joint_state else None

    def current_model_joint_state(self, max_age: float | None = None) -> JointState:
        """Return the fresh canonical model state (empty when stale)."""
        if self._state_monitor is not None and self.is_state_stale(max_age):
            return JointState()
        return self.get_current_joint_state() or JointState()

    def current_group_joint_state(
        self, group_id: PlanningGroupID, max_age: float | None = None
    ) -> JointState:
        """Return current joint state scoped and ordered for one planning group."""
        group = self._planning_groups.get(group_id)
        if self._state_monitor is not None and self.is_state_stale(max_age):
            raise ValueError("Current model state is stale")
        state = self.get_current_joint_state()
        if state is None:
            raise ValueError("Current model state is unavailable")
        return filter_joint_state_to_selected_joints(state, group.joint_names)

    def _validate_planning_group_config(self, config: RobotModelConfig) -> None:
        """Validate planning groups before mutating world/backend state."""
        seen_group_names: set[str] = set()
        model_joint_names = set(config.joint_names)
        for definition in config.planning_groups:
            group_id = definition.name
            assert_valid_group_id(group_id)
            if definition.name in seen_group_names:
                raise ValueError(f"Planning group '{group_id}' is already registered")
            unknown_joint_names = set(definition.joint_names) - model_joint_names
            if unknown_joint_names:
                raise ValueError(
                    f"Planning group '{group_id}' contains unknown model joints: "
                    f"{sorted(unknown_joint_names)}"
                )
            seen_group_names.add(definition.name)

    def get_current_velocities(self) -> JointState | None:
        """Get current joint velocities as JointState. Returns None if not available."""
        if self._state_monitor is not None:
            velocities = self._state_monitor.get_current_velocities()
            if velocities is not None:
                return JointState(
                    name=self.get_model_config().joint_names, velocity=velocities.tolist()
                )
        return None

    def wait_for_state(self, timeout: float = 1.0) -> bool:
        """Wait until state is received. Returns False on timeout."""
        if self._state_monitor is not None:
            return self._state_monitor.wait_for_state(timeout)
        return False

    def is_state_stale(self, max_age: float | None = None) -> bool:
        """Check if state is stale: older than ``max_age`` (default: the monitor's own)."""
        if self._state_monitor is not None:
            age = self._state_max_age if max_age is None else max_age
            return self._state_monitor.is_state_stale(age)
        return True

    # Collision Checking

    def is_state_valid(self, joint_state: JointState) -> bool:
        """Check that the robot touches neither itself nor an obstacle.

        Args:
            joint_state: Every model joint by name.
        """
        return self._backend.is_collision_free(joint_state)

    # Kinematics

    def get_group_ee_pose(
        self, group_id: PlanningGroupID, joint_state: JointState | None = None
    ) -> PoseStamped:
        """Find where a planning group's tip is, in the world frame.

        Args:
            group_id: A planning group with a tip link.
            joint_state: Every model joint by name. None uses the latest joint
                state, and raises ValueError if it is stale or missing.
        """
        group = self._planning_groups.get(group_id)
        if joint_state is None:
            if self._state_monitor is not None and self.is_state_stale():
                raise ValueError("Current model state is stale")
            joint_state = self.get_current_joint_state()
            if joint_state is None:
                raise ValueError("Current model state is unavailable")
        if group.tip_link is None:
            raise ValueError(f"Planning group '{group_id}' has no tip link")
        return self._backend.get_link_pose(group.tip_link, joint_state)

    def get_link_pose(
        self, link_name: str, joint_state: JointState | None = None
    ) -> PoseStamped | None:
        """Find where a robot link is, in the world frame; None for an unknown link or no state.

        Args:
            link_name: A link of the robot model.
            joint_state: Every model joint by name. None uses the latest joint state.
        """
        if joint_state is None:
            joint_state = self.get_current_joint_state()
        if joint_state is None:
            return None
        try:
            return self._backend.get_link_pose(link_name, joint_state)
        except KeyError:
            logger.warning("Link not found in model", link=link_name)
            return None

    # Lifecycle

    def finalize(
        self, visualization: VisualizationSpec | None = None, *, operator: object | None = None
    ) -> None:
        """Start the viewer on the loaded model and its planning groups.

        Args:
            visualization: Viewer to use; None keeps the one given at construction.
            operator: Plan and execute controls the viewer may call back into.
        """
        session: VisualizationSession | None = None
        attached_visualization: VisualizationSpec | None = None
        with self._lock:
            if visualization is not None:
                self._visualization = visualization
            attached_visualization = self._visualization
            if attached_visualization is not None:
                session = VisualizationSession(
                    scene=PlanningSceneInfo(
                        model=self.get_prepared_model(),
                        planning_groups=tuple(self._planning_groups.list()),
                    ),
                    operator=operator,
                )
        if attached_visualization is not None and session is not None:
            attached_visualization.initialize(session)

    # Visualization

    def get_visualization_url(self) -> str | None:
        """Get visualization URL or None if not enabled."""
        if self._visualization is not None:
            url = self._visualization.get_visualization_url()
            return str(url) if url else None
        return None

    def visualization_state_frame(self) -> VisualizationStateFrame:
        """Build a pushed visualization state frame without freshness policy."""
        return VisualizationStateFrame(joint_state=self.get_current_joint_state())

    def update_visualization_state(self) -> None:
        """Push current state to visualization."""
        if self._visualization is not None:
            with self._visualization_lock:
                self._visualization.update_state(self.visualization_state_frame())
            with self._lock:
                for obstacle_id in self._attached:
                    self._show_obstacle_pose(obstacle_id)

    def cancel_preview_animation(self) -> None:
        """Cancel active visualization preview animation."""
        if self._visualization is not None:
            self._visualization.cancel_preview_animation()

    def animate_trajectory(
        self, trajectory: JointTrajectory, duration: float | None = None
    ) -> None:
        """Animate a raw generated-plan trajectory if visualization is available."""
        if self._visualization is not None:
            self._visualization.cancel_preview_animation()
            with self._visualization_lock:
                self._visualization.animate_trajectory(trajectory, duration)

    def start_visualization_thread(self, rate_hz: float = 10.0) -> None:
        """Start background thread for visualization updates at given rate."""
        if self._viz_thread is not None and self._viz_thread.is_alive():
            logger.warning("Visualization thread already running")
            return

        if self._visualization is None:
            logger.warning("World does not support visualization")
            return

        self._viz_rate_hz = rate_hz
        self._viz_stop_event.clear()
        self._viz_thread = threading.Thread(
            target=self._visualization_loop,
            name="ManipulationVizThread",
            daemon=True,
        )
        self._viz_thread.start()
        logger.info(f"Visualization thread started at {rate_hz}Hz")

    def stop_visualization_thread(self) -> None:
        """Stop the visualization thread."""
        if self._viz_thread is None:
            return

        self._viz_stop_event.set()
        self._viz_thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        if self._viz_thread.is_alive():
            logger.warning("Visualization thread did not stop cleanly")
        self._viz_thread = None
        logger.info("Visualization thread stopped")

    def _visualization_loop(self) -> None:
        """Internal: Visualization update loop."""
        import time

        period = 1.0 / self._viz_rate_hz
        while not self._viz_stop_event.is_set():
            try:
                self.update_visualization_state()
            except Exception as e:
                logger.debug(f"Visualization publish failed: {e}")
            time.sleep(period)

    @property
    def visualization(self) -> VisualizationSpec | None:
        """Get optional visualization backend."""
        return self._visualization

    def get_state_monitor(self) -> RobotStateMonitor | None:
        """Get the state monitor (may be None)."""
        return self._state_monitor

    @property
    def obstacle_monitor(self) -> WorldObstacleMonitor | None:
        """Get obstacle monitor (may be None if not started)."""
        return self._obstacle_monitor
