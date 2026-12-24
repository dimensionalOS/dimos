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

from collections.abc import Iterator, Mapping
import json
from pathlib import Path
import threading
import time
from uuid import uuid4

import pytest
from pytest_mock import MockerFixture

from dimos.autoresearch.mujoco.judge import BodyPose
from dimos.autoresearch.mujoco.world import MujocoWorld, PlacementBounds
from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.manipulation.code_policy.api import RunStoppedError
from dimos.manipulation.code_policy.backend import PENDING_BOX_SUFFIX, program_box
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.simulation.engines.protocols.sim_scene_spec import BodyPlacement

HOME = JointState(name=["j"], position=[0.5])
BOUNDS = PlacementBounds(x=(0.18, 0.30), y=(0.08, 0.20), z=0.02, yaw=(-0.7, 0.7))


class Bench:
    """The sim, the arm, the controller and the box filter as the world drives
    them; every call lands in ``events`` in the order it was made."""

    def __init__(self) -> None:
        self.events: list[str] = []
        self.placements: list[Mapping[str, BodyPlacement]] = []
        self.trajectories: list[tuple[list[str], list[float]]] = []
        self.boxes: set[str] = set()

    def reset(self, placements: Mapping[str, BodyPlacement] | None = None) -> bool:
        self.placements.append(dict(placements or {}))
        self.events.append("reset")
        return True

    def open_gripper(self) -> None:
        self.events.append("open")

    def cancel(self) -> None:
        self.events.append("cancel")

    def execute_trajectory(self, trajectory: JointTrajectory) -> TrajectoryExecutionResult:
        self.trajectories.append((trajectory.joint_names, trajectory.points[-1].positions))
        self.events.append("home")
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    def set_box(self, name: str, pose: object, size: object, frame_id: str | None = None) -> bool:
        self.boxes.add(name)
        return True

    def clear_box(self, name: str) -> bool:
        self.events.append(f"clear {name}")
        removed = name in self.boxes
        self.boxes.discard(name)
        return removed


class Feeder:
    """Publishes a still arm, two body poses and a map at 50 Hz through the world's handlers."""

    def __init__(self, world: MujocoWorld) -> None:
        self.world = world
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self) -> None:
        while not self.stop.is_set():
            self.world.on_joint_state(JointState(name=["j"], position=[0.5]))
            self.world.on_body_poses(
                TFMessage(
                    Transform(Vector3(0.2, 0.1, 0.02), Quaternion(), "world", "cube"),
                    Transform(
                        Vector3(0.36, 0.0, 0.0), Quaternion(0.0, 0.0, 1.0, 0.0), "world", "bowl"
                    ),
                )
            )
            self.world.on_voxel_map(PointCloud2(ts=time.time()))
            time.sleep(0.02)


@pytest.fixture
def world(tmp_path: Path) -> Iterator[tuple[MujocoWorld, Bench, threading.Event]]:
    bench, stop = Bench(), threading.Event()
    world = MujocoWorld(bench, bench, bench, bench, HOME, "cube", BOUNDS, stop, tmp_path)
    feeder = Feeder(world)
    feeder.thread.start()
    yield world, bench, stop
    feeder.stop.set()
    feeder.thread.join()


def test_snapshot_holds_every_body_pose_from_the_tf_stream(
    world: tuple[MujocoWorld, Bench, threading.Event],
) -> None:
    scene, bench, _ = world
    snapshot = scene.snapshot()
    assert snapshot.bodies == {
        "cube": BodyPose(position=(0.2, 0.1, 0.02), orientation=(0.0, 0.0, 0.0, 1.0)),
        "bowl": BodyPose(position=(0.36, 0.0, 0.0), orientation=(0.0, 0.0, 1.0, 0.0)),
    }
    assert bench.events == ["cancel"]


def _write_pending(session_dir: Path, trial_rel: str, run_id: str, names: list[str]) -> Path:
    trial_dir = session_dir / trial_rel
    trial_dir.mkdir(parents=True, exist_ok=True)
    path = trial_dir / f"{run_id}{PENDING_BOX_SUFFIX}"
    path.write_text(json.dumps(names))
    return path


def test_reset_places_the_body_then_homes_the_arm_without_the_planner_before_restoring_the_map(
    world: tuple[MujocoWorld, Bench, threading.Event],
) -> None:
    scene, bench, _ = world
    scene.reset(seed=3)
    assert bench.placements == [{"cube": BOUNDS.sample(3)}]
    assert bench.trajectories == [(["j"], [0.5])]
    assert bench.events == [
        "cancel",
        "reset",
        "home",
        "open",
        f"clear {program_box('bowl')}",
        f"clear {program_box('cube')}",
    ]


def test_reset_recovers_session_pending_exclusions_across_retries_and_candidates_only(
    world: tuple[MujocoWorld, Bench, threading.Event], tmp_path: Path
) -> None:
    scene, bench, _ = world
    run_retry = uuid4().hex
    run_other_candidate = uuid4().hex
    unrelated_program_box = program_box("cube", uuid4().hex)
    orphan_a = program_box("bowl", run_retry)
    orphan_b = program_box("cube", run_retry)
    orphan_c = program_box("cube", run_other_candidate)
    legacy = program_box("bowl")
    pending_a = _write_pending(
        tmp_path, "candidates/01/trials/dev-00-retry", run_retry, [orphan_a, orphan_b]
    )
    pending_b = _write_pending(
        tmp_path, "candidates/02/trials/dev-01", run_other_candidate, [orphan_c]
    )
    bench.boxes = {orphan_a, orphan_b, orphan_c, legacy, unrelated_program_box, "target"}

    scene.reset(seed=1)

    assert bench.boxes == {unrelated_program_box, "target"}
    assert not pending_a.exists()
    assert not pending_b.exists()


def test_reset_attempts_every_exclusion_and_retains_pending_records_on_failure(
    world: tuple[MujocoWorld, Bench, threading.Event], tmp_path: Path, mocker: MockerFixture
) -> None:
    scene, bench, _ = world
    run_id = uuid4().hex
    bowl = program_box("bowl", run_id)
    cube = program_box("cube", run_id)
    pending = _write_pending(tmp_path, "candidates/01/trials/dev-00", run_id, [bowl, cube])
    bench.boxes = {bowl, cube, "target"}

    orig_clear = bench.clear_box
    fail_bowl = True

    def flaky_clear(name: str) -> bool:
        nonlocal fail_bowl
        if name == bowl and fail_bowl:
            fail_bowl = False
            raise TimeoutError("lost reply clearing bowl")
        return orig_clear(name)

    mocker.patch.object(bench, "clear_box", side_effect=flaky_clear)

    with pytest.raises(TimeoutError, match="lost reply clearing bowl"):
        scene.reset(seed=0)
    assert bench.boxes == {bowl, "target"}
    assert pending.is_file()

    scene.reset(seed=0)
    assert bench.boxes == {"target"}
    assert not pending.exists()


def test_reset_preserves_pending_records_when_map_wait_times_out(
    world: tuple[MujocoWorld, Bench, threading.Event], tmp_path: Path, mocker: MockerFixture
) -> None:
    scene, bench, _ = world
    run_id = uuid4().hex
    cube = program_box("cube", run_id)
    pending = _write_pending(tmp_path, "candidates/01/trials/dev-00", run_id, [cube])
    bench.boxes = {cube}
    mocker.patch.object(scene, "_wait_for_map", side_effect=TimeoutError("no fresh map"))

    with pytest.raises(TimeoutError, match="no fresh map"):
        scene.reset(seed=0)
    assert not bench.boxes
    assert pending.is_file()


@pytest.mark.parametrize(
    ("filename", "contents"),
    [
        (f"not-a-uuid{PENDING_BOX_SUFFIX}", ["program/not-a-uuid/cube"]),
        (
            f"00000000-0000-0000-0000-000000000000{PENDING_BOX_SUFFIX}",
            [program_box("cube", "0" * 32)],
        ),
        (f"{'0' * 32}{PENDING_BOX_SUFFIX}", [program_box("cube", "1" * 32)]),
        (f"{'0' * 32}{PENDING_BOX_SUFFIX}", [f"program/{'0' * 32}/"]),
        (f"{'0' * 32}{PENDING_BOX_SUFFIX}", ["target"]),
    ],
)
def test_reset_rejects_invalid_pending_record_before_clearing_anything(
    world: tuple[MujocoWorld, Bench, threading.Event],
    tmp_path: Path,
    mocker: MockerFixture,
    filename: str,
    contents: list[str],
) -> None:
    scene, bench, _ = world
    trial_dir = tmp_path / "candidates/01/trials/dev-00"
    trial_dir.mkdir(parents=True)
    (trial_dir / filename).write_text(json.dumps(contents))
    clear_box = mocker.patch.object(bench, "clear_box", wraps=bench.clear_box)

    with pytest.raises(ValueError):
        scene.reset(seed=0)
    clear_box.assert_not_called()


def test_a_stopped_world_gives_up_its_waits(
    world: tuple[MujocoWorld, Bench, threading.Event],
) -> None:
    scene, _, stop = world
    stop.set()
    with pytest.raises(RunStoppedError):
        scene.snapshot()
