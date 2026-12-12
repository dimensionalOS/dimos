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

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.manipulation.planning.backends.mock import MockMotionBackend
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.monitor import world_monitor as world_monitor_module
from dimos.manipulation.planning.monitor.world_obstacle_monitor import WorldObstacleMonitor
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.enums import ObstacleType
from dimos.manipulation.planning.spec.models import (
    CollisionObjectMessage,
    Obstacle,
    PlanningSceneInfo,
    VisualizationSession,
    VisualizationStateFrame,
)
from dimos.manipulation.planning.spec.protocols import VisualizationSpec
from dimos.manipulation.planning.utils import mesh_utils
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.perception.experimental.object import Object
from dimos.robot.assets.model import RobotModel


class FakeViz:
    def __init__(self) -> None:
        self.calls: list[tuple[Any, ...]] = []

    def get_visualization_url(self):
        return None

    def initialize(self, session: VisualizationSession) -> None:
        self.calls.append(("initialize", session))

    def update_state(self, frame: VisualizationStateFrame) -> None:
        self.calls.append(("update_state", frame))

    def animate_trajectory(self, trajectory, duration: float | None = None) -> None:
        self.calls.append(("animate_trajectory", trajectory, duration))

    def cancel_preview_animation(self) -> None:
        self.calls.append(("cancel_preview_animation",))

    def close(self) -> None:
        self.calls.append(("close", None))

    def add_vis_obstacle(self, obstacle_id: str, obstacle: object) -> None:
        self.calls.append(("add_vis_obstacle", obstacle_id, obstacle))

    def update_vis_obstacle(self, obstacle: object) -> None:
        self.calls.append(("update_vis_obstacle", obstacle))

    def update_vis_obstacle_pose(self, obstacle_id: str, pose: PoseStamped) -> None:
        self.calls.append(("update_vis_obstacle_pose", obstacle_id, pose))

    def remove_vis_obstacle(self, obstacle_id: str) -> None:
        self.calls.append(("remove_vis_obstacle", obstacle_id))

    def clear_vis_obstacles(self) -> None:
        self.calls.append(("clear_vis_obstacles",))

    def show_grasp_proposals(self, candidates):
        self.calls.append(("show_grasp_proposals", candidates))


def _robot_config() -> RobotModelConfig:
    model_path = Path("/tmp/dimos_world_monitor_test_arm.urdf")
    model_path.write_text(
        """
<robot name="arm">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="ee"/>
  <link name="ee1"/><link name="ee2"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1" acceleration="2"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <limit lower="-1" upper="1" effort="1" velocity="1" acceleration="2"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="ee"/>
    <limit lower="-1" upper="1" effort="1" velocity="1" acceleration="2"/></joint>
</robot>
"""
    )
    return RobotModelConfig(
        model=RobotModel.from_file(model_path),
        base_pose=PoseStamped(position=Vector3(), orientation=Quaternion([0, 0, 0, 1])),
        joint_names=["j1", "j2"],
        base_link="base",
        planning_groups=[
            PlanningGroupDefinition(
                name="manipulator", joint_names=("j1", "j2"), base_link="base", tip_link="ee"
            )
        ],
    )


def _robot_config_with_groups(groups: list[PlanningGroupDefinition]) -> RobotModelConfig:
    return _robot_config().model_copy(update={"planning_groups": groups})


def _three_joint_reordered_group_config() -> RobotModelConfig:
    return _robot_config().model_copy(
        update={
            "joint_names": ["j1", "j2", "j3"],
            "planning_groups": [
                PlanningGroupDefinition(
                    name="manipulator",
                    joint_names=("j2", "j1"),
                    base_link="base",
                    tip_link="ee",
                )
            ],
        }
    )


def _box(name: str = "box") -> Obstacle:
    return Obstacle(
        name=name,
        obstacle_type=ObstacleType.BOX,
        pose=PoseStamped(position=Vector3(1, 0, 0)),
        dimensions=(0.1, 0.1, 0.1),
    )


def test_world_monitor_load_model_records_scene_without_visualization_probe() -> None:
    backend = MockMotionBackend("world")
    fake_viz = FakeViz()

    monitor = world_monitor_module.WorldMonitor(backend, visualization=fake_viz)  # type: ignore[arg-type]

    config = _robot_config()
    monitor.load_model(config)
    assert backend.model is not None
    assert backend.model.config is config
    assert fake_viz.calls == []
    assert monitor.planning_scene_info().model.config is config


def test_world_monitor_syncs_planning_scene_to_visualization() -> None:
    fake_viz = FakeViz()

    monitor = world_monitor_module.WorldMonitor(MockMotionBackend("world"), visualization=fake_viz)  # type: ignore[arg-type]
    config = _robot_config()
    monitor.load_model(config)
    operator = object()
    monitor.finalize(fake_viz, operator=operator)  # type: ignore[arg-type]

    assert fake_viz.calls[0][0] == "initialize"
    session = fake_viz.calls[0][1]
    assert session.operator is operator
    scene = session.scene
    assert isinstance(scene, PlanningSceneInfo)
    assert scene.model.config is config
    assert scene.planning_groups[0].id == "manipulator"


def test_world_monitor_forwards_raw_trajectory_preview_protocol() -> None:
    fake_viz = FakeViz()
    monitor = world_monitor_module.WorldMonitor(MockMotionBackend("world"), visualization=fake_viz)  # type: ignore[arg-type]
    trajectory = JointTrajectory(joint_names=["j1"], points=[])

    assert isinstance(fake_viz, VisualizationSpec)
    monitor.cancel_preview_animation()
    monitor.animate_trajectory(trajectory, 2.0)

    assert fake_viz.calls == [
        ("cancel_preview_animation",),
        ("cancel_preview_animation",),
        ("animate_trajectory", trajectory, 2.0),
    ]


def test_world_monitor_draws_a_carried_obstacle_where_the_robot_has_it() -> None:
    visualization = FakeViz()
    backend = MockMotionBackend("world")
    monitor = world_monitor_module.WorldMonitor(backend, visualization=visualization)  # type: ignore[arg-type]
    monitor.load_model(_robot_config())
    backend.set_joint_state(JointState(name=["j1", "j2"], position=[0.0, 0.0]))
    monitor.get_current_joint_state = lambda: None  # type: ignore[method-assign]
    monitor.add_obstacle(_box("held"))

    def drawn() -> list[tuple[str, float]]:
        return [
            (call[1], call[2].position.x)
            for call in visualization.calls
            if call[0] == "update_vis_obstacle_pose"
        ]

    monitor.update_visualization_state()
    assert drawn() == []

    assert monitor.attach_obstacle("held", "ee")
    backend.link_poses["ee"] = PoseStamped(position=Vector3(0.3, 0, 0))
    assert monitor.get_obstacles()[0].pose.position.x == 1.3
    monitor.update_visualization_state()
    backend.link_poses["ee"] = PoseStamped(position=Vector3(0.5, 0, 0))
    assert monitor.get_obstacles()[0].pose.position.x == 1.5
    monitor.update_visualization_state()
    # The box sat 1 m ahead of the link when it was attached.
    assert drawn() == [("held", 1.3), ("held", 1.5)]

    assert monitor.remove_obstacle("held")
    monitor.update_visualization_state()
    assert drawn() == [("held", 1.3), ("held", 1.5)]


def test_obstacle_monitor_routes_mutations_through_parent_world_monitor(
    mocker: MockerFixture,
) -> None:
    parent = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    add_obstacle = mocker.patch.object(parent, "add_obstacle", return_value="parent-id")
    update_obstacle_pose = mocker.patch.object(parent, "update_obstacle_pose", return_value=True)
    remove_obstacle = mocker.patch.object(parent, "remove_obstacle", return_value=True)
    parent.start_obstacle_monitor()
    obstacle_monitor = parent.obstacle_monitor
    assert obstacle_monitor is not None

    pose = PoseStamped(position=Vector3(1, 2, 3), orientation=Quaternion([0, 0, 0, 1]))
    obstacle_monitor.on_collision_object(
        CollisionObjectMessage(
            id="source-id",
            operation="add",
            primitive_type="box",
            pose=pose,
            dimensions=(1.0, 2.0, 3.0),
        )
    )
    obstacle_monitor.on_collision_object(
        CollisionObjectMessage(id="source-id", operation="update", pose=pose)
    )
    obstacle_monitor.on_collision_object(CollisionObjectMessage(id="source-id", operation="remove"))

    added_obstacle = add_obstacle.call_args.args[0]
    assert added_obstacle.name == "source-id"
    update_obstacle_pose.assert_called_once_with("parent-id", pose)
    remove_obstacle.assert_called_once_with("parent-id")


def test_world_monitor_exposes_planning_groups_and_duplicate_names_do_not_mutate() -> None:
    backend = MockMotionBackend("world")
    monitor = world_monitor_module.WorldMonitor(backend)
    config = _robot_config()
    monitor.load_model(config)

    assert [group.id for group in monitor.planning_groups.list()] == ["manipulator"]
    with pytest.raises(ValueError, match="already loaded"):
        monitor.load_model(_robot_config())
    assert backend.model is not None
    assert backend.model.config is config


def test_world_monitor_invalid_duplicate_group_config_does_not_mutate_backend() -> None:
    backend = MockMotionBackend("world")
    monitor = world_monitor_module.WorldMonitor(backend)
    invalid_config = _robot_config_with_groups(
        [
            PlanningGroupDefinition(
                name="manipulator", joint_names=("j1",), base_link="base", tip_link="ee"
            ),
            PlanningGroupDefinition(
                name="manipulator", joint_names=("j2",), base_link="base", tip_link="ee"
            ),
        ]
    )

    with pytest.raises(ValueError, match="already registered"):
        monitor.load_model(invalid_config)

    assert backend.model is None


def test_world_monitor_invalid_group_joint_name_does_not_mutate_backend() -> None:
    backend = MockMotionBackend("world")
    monitor = world_monitor_module.WorldMonitor(backend)
    invalid_config = _robot_config_with_groups(
        [
            PlanningGroupDefinition(
                name="manipulator",
                joint_names=("j1", "bad/joint"),
                base_link="base",
                tip_link="ee",
            )
        ]
    )

    with pytest.raises(ValueError, match="unknown model joints"):
        monitor.load_model(invalid_config)

    assert backend.model is None


def test_current_group_joint_state_uses_public_names_in_group_order() -> None:
    monitor = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    monitor.load_model(_three_joint_reordered_group_config())
    monitor.start_state_monitor()
    monitor.on_joint_state(JointState(name=["j1", "j2", "j3"], position=[0.1, 0.2, 0.3]))

    state = monitor.current_group_joint_state("manipulator")

    assert state.name == ["j2", "j1"]
    assert state.position == [0.2, 0.1]


def test_current_model_joint_state_rejects_stale_state(mocker) -> None:
    monitor = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    monitor.load_model(_three_joint_reordered_group_config())
    monitor.start_state_monitor()
    monitor.on_joint_state(JointState(name=["j1", "j2", "j3"], position=[1.0, 2.0, 3.0]))
    mocker.patch.object(monitor, "is_state_stale", return_value=True)

    state = monitor.current_model_joint_state(max_age=0.5)

    assert state.name == []
    assert state.position == []


def test_current_group_joint_state_rejects_stale_state(mocker) -> None:
    stale_monitor = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    stale_monitor.load_model(_three_joint_reordered_group_config())
    stale_monitor.start_state_monitor()
    stale_monitor.on_joint_state(JointState(name=["j1", "j2", "j3"], position=[0.1, 0.2, 0.3]))
    mocker.patch.object(stale_monitor, "is_state_stale", return_value=True)

    with pytest.raises(ValueError, match="stale"):
        stale_monitor.current_group_joint_state("manipulator")


def test_group_ee_pose_uses_current_state_when_no_joint_state_is_provided(
    mocker: MockerFixture,
) -> None:
    backend = MockMotionBackend("world")
    backend.link_poses["ee"] = PoseStamped(position=Vector3(1, 2, 3))
    monitor = world_monitor_module.WorldMonitor(backend)
    monitor.load_model(_three_joint_reordered_group_config())
    monitor.start_state_monitor()
    monitor.on_joint_state(JointState(ts=123.5, name=["j1", "j2", "j3"], position=[0.1, 0.2, 0.3]))
    link_pose = mocker.spy(backend, "get_link_pose")

    pose = monitor.get_group_ee_pose("manipulator")

    link, state = link_pose.call_args.args
    assert link == "ee"
    assert state.name == ["j1", "j2", "j3"]
    assert state.position == [0.1, 0.2, 0.3]
    assert state.ts == 123.5
    assert pose.position.x == 1

    snapshot = monitor.get_current_joint_state()
    assert snapshot is not None
    snapshot.position[0] = 99.0
    assert monitor.get_current_joint_state().position == [0.1, 0.2, 0.3]
    monitor.stop_all_monitors()
    monitor.start_state_monitor()
    assert monitor.get_current_joint_state() is None


def test_group_ee_pose_without_joint_state_rejects_stale_state(mocker) -> None:
    stale_monitor = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    stale_monitor.load_model(_three_joint_reordered_group_config())
    stale_monitor.start_state_monitor()
    stale_monitor.on_joint_state(JointState(name=["j1", "j2", "j3"], position=[0.1, 0.2, 0.3]))
    mocker.patch.object(stale_monitor, "is_state_stale", return_value=True)

    with pytest.raises(ValueError, match="stale"):
        stale_monitor.get_group_ee_pose("manipulator")


def test_group_kinematics_with_full_state_does_not_require_current_state(
    mocker: MockerFixture,
) -> None:
    backend = MockMotionBackend("world")
    backend.link_poses["ee"] = PoseStamped(position=Vector3(1, 2, 3))
    monitor = world_monitor_module.WorldMonitor(backend)
    monitor.load_model(_three_joint_reordered_group_config())
    link_pose = mocker.spy(backend, "get_link_pose")

    pose = monitor.get_group_ee_pose(
        "manipulator",
        JointState(name=["j1", "j2", "j3"], position=[0.1, 0.2, 0.3]),
    )

    _, state = link_pose.call_args.args
    assert state.name == ["j1", "j2", "j3"]
    assert state.position == [0.1, 0.2, 0.3]
    assert pose.position.x == 1


def test_world_monitor_obstacle_mutations_cover_failure_and_visualization_errors(
    mocker: MockerFixture,
) -> None:
    viz = FakeViz()
    monitor = world_monitor_module.WorldMonitor(MockMotionBackend("world"), visualization=viz)  # type: ignore[arg-type]
    obstacle = _box()

    mocker.patch.object(viz, "add_vis_obstacle", side_effect=RuntimeError("renderer unavailable"))
    assert monitor.add_obstacle(obstacle) == "box"
    assert monitor.add_obstacle(obstacle) == ""

    mocker.patch.object(
        viz, "remove_vis_obstacle", side_effect=RuntimeError("renderer unavailable")
    )
    assert monitor.remove_obstacle("missing") is False
    assert monitor.remove_obstacle("box") is True
    assert monitor.get_obstacles() == []


def test_obstacle_changes_reach_the_viewer_only_after_the_backend_accepts_them() -> None:
    backend = MockMotionBackend("world")
    viz = FakeViz()
    monitor = world_monitor_module.WorldMonitor(backend, visualization=viz)  # type: ignore[arg-type]
    monitor.load_model(_robot_config())
    box = _box()
    monitor.add_obstacle(box)
    viz.calls.clear()

    with pytest.raises(ValueError, match="positive"):
        monitor.update_obstacle(replace(box, dimensions=(-1.0, 1.0, 1.0)))
    [kept] = monitor.get_obstacles()
    assert kept == box
    assert viz.calls == []

    pose = PoseStamped(position=Vector3(2, 0, 0))
    assert monitor.update_obstacle_pose("box", pose) is True
    [moved] = monitor.get_obstacles()
    assert moved.pose == pose
    assert moved.dimensions == box.dimensions
    assert backend.obstacles["box"] == moved
    assert viz.calls == [("update_vis_obstacle_pose", "box", pose)]
    assert monitor.update_obstacle_pose("missing", pose) is False

    assert monitor.get_link_pose("no_such_link", JointState(name=["j1", "j2"])) is None


def test_obstacle_monitor_routes_complete_and_rejects_incomplete_updates(
    mocker: MockerFixture,
) -> None:
    parent = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    add = mocker.patch.object(parent, "add_obstacle", return_value="world-id")
    full_update = mocker.patch.object(parent, "update_obstacle", return_value=True)
    pose_update = mocker.patch.object(parent, "update_obstacle_pose", return_value=True)
    parent.start_obstacle_monitor()
    monitor = parent.obstacle_monitor
    assert monitor is not None
    pose = PoseStamped(position=Vector3(1, 2, 3), orientation=Quaternion([0, 0, 0, 1]))

    monitor.on_collision_object(
        CollisionObjectMessage(
            id="source-id",
            operation="add",
            primitive_type="box",
            pose=pose,
            dimensions=(1.0, 1.0, 1.0),
        )
    )
    monitor.on_collision_object(
        CollisionObjectMessage(
            id="source-id",
            operation="update",
            primitive_type="sphere",
            pose=pose,
            dimensions=(0.4,),
            color=(0.0, 1.0, 0.0, 1.0),
        )
    )
    monitor.on_collision_object(
        CollisionObjectMessage(
            id="source-id",
            operation="update",
            pose=pose,
            dimensions=(2.0, 2.0, 2.0),
        )
    )
    monitor.on_collision_object(CollisionObjectMessage(id="unknown", operation="update", pose=pose))

    add.assert_called_once()
    replacement = full_update.call_args.args[0]
    assert replacement.name == "world-id"
    assert replacement.obstacle_type == ObstacleType.SPHERE
    assert replacement.dimensions == (0.4,)
    pose_update.assert_not_called()


def test_obstacle_monitor_adds_complete_unknown_update_and_stops_on_failed_updates(
    mocker: MockerFixture,
) -> None:
    parent = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    add = mocker.patch.object(parent, "add_obstacle", return_value="world-id")
    full_update = mocker.patch.object(parent, "update_obstacle", return_value=False)
    pose_update = mocker.patch.object(parent, "update_obstacle_pose", return_value=False)
    parent.start_obstacle_monitor()
    monitor = parent.obstacle_monitor
    assert monitor is not None
    pose = PoseStamped(position=Vector3(1, 2, 3), orientation=Quaternion([0, 0, 0, 1]))

    monitor.on_collision_object(
        CollisionObjectMessage(
            id="source-id",
            operation="update",
            primitive_type="box",
            pose=pose,
            dimensions=(1.0, 1.0, 1.0),
        )
    )
    monitor.on_collision_object(
        CollisionObjectMessage(
            id="source-id",
            operation="update",
            primitive_type="sphere",
            pose=pose,
            dimensions=(0.4,),
        )
    )
    monitor.on_collision_object(
        CollisionObjectMessage(id="source-id", operation="update", pose=pose)
    )
    monitor.on_collision_object(CollisionObjectMessage(id="source-id", operation="update"))

    add.assert_called_once()
    full_update.assert_called_once()
    pose_update.assert_called_once_with("world-id", pose)


def test_world_monitor_clear_updates_world_tracking_and_survives_visualization_error(
    mocker: MockerFixture,
) -> None:
    backend = MockMotionBackend("world")
    viz = FakeViz()
    monitor = world_monitor_module.WorldMonitor(backend, visualization=viz)  # type: ignore[arg-type]
    monitor.start_obstacle_monitor()
    obstacle_monitor = monitor.obstacle_monitor
    assert obstacle_monitor is not None
    pose = PoseStamped(position=Vector3(1, 2, 3), orientation=Quaternion([0, 0, 0, 1]))
    obstacle_monitor.on_collision_object(
        CollisionObjectMessage(
            id="source",
            operation="add",
            primitive_type="box",
            pose=pose,
            dimensions=(1.0, 2.0, 3.0),
        )
    )
    detection = SimpleNamespace(
        id="detection",
        bbox=SimpleNamespace(
            center=SimpleNamespace(position=Vector3(4, 5, 6), orientation=Quaternion([0, 0, 0, 1])),
            size=Vector3(1, 1, 1),
        ),
    )
    obstacle_monitor.on_detections([detection])  # type: ignore[arg-type]
    assert obstacle_monitor.get_obstacle_count() == 2
    mocker.patch.object(
        viz, "clear_vis_obstacles", side_effect=RuntimeError("renderer unavailable")
    )

    monitor.clear_obstacles()

    assert backend.obstacles == {}
    assert monitor.get_obstacles() == []
    assert obstacle_monitor.get_obstacle_count() == 0


def test_world_monitor_routes_obstacle_sources_and_empty_monitor_operations(
    mocker: MockerFixture,
) -> None:
    monitor = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    detections = [object()]
    objects = [object()]

    assert monitor.refresh_obstacles() == []
    assert monitor.remove_object_obstacle("missing") is False
    assert monitor.clear_perception_obstacles() == 0
    monitor.on_collision_object(CollisionObjectMessage(id="id", operation="add"))
    monitor.on_detections(detections)  # type: ignore[arg-type]
    monitor.on_objects(objects)

    monitor.start_obstacle_monitor()
    obstacle_monitor = monitor.obstacle_monitor
    assert obstacle_monitor is not None
    refresh = mocker.patch.object(obstacle_monitor, "refresh_obstacles", return_value=[{"id": "x"}])
    remove = mocker.patch.object(obstacle_monitor, "remove_object_obstacle", return_value=True)
    clear = mocker.patch.object(obstacle_monitor, "clear_perception_obstacles", return_value=2)
    on_detections = mocker.patch.object(obstacle_monitor, "on_detections")
    on_objects = mocker.patch.object(obstacle_monitor, "on_objects")

    assert monitor.refresh_obstacles(0.5) == [{"id": "x"}]
    assert monitor.remove_object_obstacle("object-id") is True
    assert monitor.clear_perception_obstacles() == 2
    monitor.on_detections(detections)  # type: ignore[arg-type]
    monitor.on_objects(objects)
    refresh.assert_called_once_with(0.5)
    remove.assert_called_once_with("object-id")
    clear.assert_called_once_with()
    on_detections.assert_called_once_with(detections)
    on_objects.assert_called_once_with(objects)


def test_world_obstacle_monitor_rejects_invalid_add_and_handles_update_and_callbacks(
    mocker: MockerFixture,
) -> None:
    parent = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    parent.start_obstacle_monitor()
    obstacle_monitor = parent.obstacle_monitor
    assert obstacle_monitor is not None
    add = mocker.patch.object(parent, "add_obstacle", return_value="obstacle-id")
    update = mocker.patch.object(parent, "update_obstacle_pose", return_value=True)
    remove = mocker.patch.object(parent, "remove_obstacle", return_value=True)
    callback = mocker.Mock(side_effect=RuntimeError("callback failed"))
    obstacle_monitor.add_obstacle_callback(callback)
    pose = PoseStamped(position=Vector3(1, 2, 3), orientation=Quaternion([0, 0, 0, 1]))

    obstacle_monitor.on_collision_object(CollisionObjectMessage(id="bad", operation="add"))
    assert obstacle_monitor.get_obstacle_count() == 0
    obstacle_monitor.on_collision_object(
        CollisionObjectMessage(
            id="source-id",
            operation="add",
            primitive_type="box",
            pose=pose,
            dimensions=(1.0, 2.0, 3.0),
        )
    )
    obstacle_monitor.on_collision_object(
        CollisionObjectMessage(id="source-id", operation="update", pose=pose)
    )
    obstacle_monitor.on_collision_object(CollisionObjectMessage(id="source-id", operation="remove"))

    add.assert_called_once()
    update.assert_called_once_with("obstacle-id", pose)
    remove.assert_called_once_with("obstacle-id")
    assert callback.call_count == 3


def test_world_obstacle_monitor_detection_add_update_and_stale_cleanup(
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    parent = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    parent.start_obstacle_monitor()
    obstacle_monitor = parent.obstacle_monitor
    assert obstacle_monitor is not None
    add = mocker.patch.object(parent, "add_obstacle", return_value="first-id")
    update = mocker.patch.object(parent, "update_obstacle_pose")
    remove = mocker.patch.object(parent, "remove_obstacle", return_value=False)
    timestamps = iter([1.0, 1.0, 1.0, 1.0, 1.0, 10.0])
    monkeypatch.setattr(
        "dimos.manipulation.planning.monitor.world_obstacle_monitor.time.time",
        lambda: next(timestamps, 10.0),
    )
    center = SimpleNamespace(position=Vector3(1, 2, 3), orientation=Quaternion([0, 0, 0, 1]))
    bbox = SimpleNamespace(center=center, size=Vector3(1, 2, 3))
    detection = SimpleNamespace(id="det-1", bbox=bbox)

    obstacle_monitor.on_detections([detection])  # type: ignore[arg-type]
    obstacle_monitor.on_detections([detection])  # type: ignore[arg-type]
    obstacle_monitor.on_detections([])

    assert add.call_count == 1
    update.assert_called_once_with("first-id", mocker.ANY)
    remove.assert_called_once_with("first-id")
    assert obstacle_monitor.get_obstacle_count() == 0


def _tilted_box_cloud() -> np.ndarray:
    """Single-view cloud of a 20x8x8 cm box tilted 30 degrees off the world axes."""
    rng = np.random.default_rng(0)
    length, width, height = 0.20, 0.08, 0.08
    u = rng.uniform(-0.5, 0.5, 4000)
    v = rng.uniform(-0.5, 0.5, 4000)
    # Two visible faces only, so the cloud mean sits off the box center.
    front = np.column_stack([u * length, np.full(u.size, -width / 2), v * height])
    top = np.column_stack([u * length, v * width, np.full(u.size, height / 2)])
    angle = np.deg2rad(30.0)
    rotation = np.array(
        [
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    return np.vstack([front, top]) @ rotation.T + np.array([1.0, 0.5, 0.9])


def test_mesh_obstacle_is_placed_at_the_hull_centroid_without_the_bbox_rotation(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    mocker: MockerFixture,
) -> None:
    monkeypatch.setattr(mesh_utils, "_CACHE_DIR", tmp_path / "derived" / "drake_meshes")
    parent = world_monitor_module.WorldMonitor(MockMotionBackend("world"))
    add_obstacle = mocker.patch.object(parent, "add_obstacle", return_value="parent-id")

    points = _tilted_box_cloud()
    cloud = PointCloud2.from_numpy(points, frame_id="world")
    # Mirrors Object.from_detections with use_aabb=False: pose carries the
    # oriented-box center and rotation.
    obb = cloud.pointcloud.get_oriented_bounding_box()
    obj = Object(
        object_id="tilted-box",
        name="box",
        center=Vector3(obb.center),
        size=Vector3(obb.extent),
        pose=PoseStamped(
            frame_id="world",
            position=Vector3(obb.center),
            orientation=Quaternion.from_rotation_matrix(np.asarray(obb.R)),
        ),
        pointcloud=cloud,
        bbox=(0.0, 0.0, 1.0, 1.0),
        track_id=0,
        class_id=0,
        confidence=1.0,
        ts=0.0,
        image=Image(),
    )

    monitor = WorldObstacleMonitor(parent=parent, use_mesh_obstacles=True)
    monitor.start()
    monitor.on_objects([obj])
    monitor.refresh_obstacles()

    obstacle = add_obstacle.call_args.args[0]
    centroid = points.mean(axis=0)
    assert obstacle.obstacle_type == ObstacleType.MESH
    np.testing.assert_allclose(
        [obstacle.pose.position.x, obstacle.pose.position.y, obstacle.pose.position.z],
        centroid,
        atol=1e-3,
    )
    np.testing.assert_allclose(
        [
            obstacle.pose.orientation.x,
            obstacle.pose.orientation.y,
            obstacle.pose.orientation.z,
            obstacle.pose.orientation.w,
        ],
        [0.0, 0.0, 0.0, 1.0],
        atol=1e-9,
    )
    assert obstacle.pose.frame_id == "world"

    # Teeth: the pose the old code used is a genuinely different placement, so
    # this cannot pass on the bug.
    assert np.linalg.norm(np.asarray(obb.center) - centroid) > 3e-3
    assert abs(Quaternion.from_rotation_matrix(np.asarray(obb.R)).w) < 0.999
