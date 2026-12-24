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

from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any, BinaryIO

import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

from dimos.core.introspection.module.info import StreamInfo
from dimos.manipulation.code_policy import backend, candidate, runner
from dimos.manipulation.code_policy._test_helpers import FAKE_BACKEND, FakeBackend
from dimos.manipulation.code_policy.api import Robot, RobotCallError, RunStoppedError, TraceLine
from dimos.manipulation.code_policy.backend import DimosBackend, MapStamps
from dimos.manipulation.code_policy.protocols.scene_spec import ObjectSceneSpec
from dimos.manipulation.code_policy.runner import _run_candidate, run_program
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    ManipulationSpec,
    MoveResult,
    PlanningGroupInfo,
    PlanningGroupState,
    PlanResult,
    PlanStatus,
)
from dimos.manipulation.planning.spec.models import GeneratedPlan
from dimos.manipulation.sdk import Arm, PlannedMotion
from dimos.mapping.pointclouds.box_filter_spec import PointCloudBoxFilterSpec
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory

LIFT = """
import math


def run(robot, task):
    cube = robot.scene.objects(["cube"])[0]
    x, y, z = cube.position
    robot.scene.clear(cube.id)
    robot.gripper.open()
    robot.arm.move_pose([x, y, z + 0.1], [math.pi, 0.0, 0.0])
    robot.gripper.close()
    try:
        robot.arm.move_pose([x, y, -0.2])
    except Exception as error:
        robot.log(f"could not go lower: {error}")
    robot.arm.move_linear(dz=0.1)
    robot.scene.restore()
    robot.observe()
"""


def run(tmp_path: Path, program: str, timeout_s: float = 60.0) -> tuple[Path, list[TraceLine]]:
    path = tmp_path / "program.py"
    path.write_text(program)
    run_program(path, tmp_path / "trial", "lift the cube", timeout_s, FAKE_BACKEND)
    trace = (tmp_path / "trial" / "trace.jsonl").read_text()
    return tmp_path / "trial", [TraceLine.model_validate_json(line) for line in trace.splitlines()]


def test_every_call_is_traced_with_keyframes_around_motion(tmp_path: Path) -> None:
    trial, lines = run(tmp_path, LIFT)
    assert [(line.call, line.status) for line in lines] == [
        ("scene.objects", "OK"),
        ("scene.clear", "OK"),
        ("gripper.open", "OK"),
        ("arm.move_pose", "OK"),
        ("gripper.close", "OK"),
        ("arm.move_pose", "PLANNING_FAILED"),
        ("log", "OK"),
        ("arm.move_linear", "OK"),
        ("scene.restore", "OK"),
        ("observe", "OK"),
    ]
    assert lines[0].result == [
        {"id": "0", "name": "cube", "position": [0.4, 0.0, 0.02], "size": [0.04, 0.04, 0.04]}
    ]
    assert lines[1].args == {"object_id": "0", "margin": 0.03}
    assert lines[3].args["orientation"] == pytest.approx([1.0, 0.0, 0.0, 0.0])
    assert lines[5].args == {"position": [0.4, 0.0, -0.2], "orientation": None}
    assert "below the table" in lines[5].result
    assert "below the table" in lines[6].args["text"]
    motion = [line for line in lines if line.before is not None]
    assert [line.call for line in motion] == [
        "gripper.open",
        "arm.move_pose",
        "gripper.close",
        "arm.move_pose",
        "arm.move_linear",
    ]
    for line in motion:
        assert line.after is not None
        assert (trial / line.before).is_file() and (trial / line.after).is_file()
    assert (trial / lines[-1].result).is_file()


def test_a_raising_program_reports_its_traceback(tmp_path: Path) -> None:
    path = tmp_path / "program.py"
    trace = tmp_path / "trial" / "trace.jsonl"
    path.write_text(
        "def run(robot, task):\n    robot.arm.joints()\n    raise ValueError(task.text)\n"
    )
    outcome = run_program(path, tmp_path / "trial", "lift the cube", 60.0, FAKE_BACKEND)
    assert outcome.status == "raised"
    assert outcome.error.rstrip().endswith("ValueError: lift the cube")
    assert len(trace.read_text().splitlines()) == 1

    path.write_text("os = __import__('os')\n\n\ndef run(robot, task):\n    pass\n")
    outcome = run_program(path, tmp_path / "trial", "lift the cube", 60.0, FAKE_BACKEND)
    assert outcome.status == "raised"
    assert outcome.error.rstrip().endswith("ValueError: line 1: a program may not use '__import__'")
    assert trace.read_text() == ""


@pytest.mark.parametrize(
    "escape",
    [
        "RobotCallError.__init__.__globals__",
        "robot.arm.home.func.__globals__",
        "getattr(robot.arm.home.func, '__glo' + 'bals__')",
        "vars(robot)",
        "().__class__.__base__.__subclasses__()",
        "(step for step in [0]).gi_frame.f_back.f_globals",
        "math.__loader__",
        "__builtins__",
        "eval('1')",
    ],
)
def test_a_program_cannot_reach_the_interpreter(tmp_path: Path, escape: str) -> None:
    program = f"import math\n\n\ndef run(robot, task):\n    robot.log(str({escape}))\n"
    with pytest.raises(ValueError, match="may not use"):
        runner.validate_program(program)
    path = tmp_path / "program.py"
    path.write_text(program)
    outcome = run_program(path, tmp_path / "trial", "lift the cube", 60.0, FAKE_BACKEND)
    assert outcome.status == "raised" and "may not use" in outcome.error
    assert (tmp_path / "trial" / "trace.jsonl").read_text() == ""


def test_a_program_cannot_read_attributes_through_a_class_pattern() -> None:
    program = (
        "def run(robot, task):\n"
        "    match robot.arm.home.func:\n"
        "        case object(__globals__=found):\n"
        "            robot.log(str(found))\n"
    )
    with pytest.raises(ValueError, match="class pattern"):
        runner.validate_program(program)


def test_a_program_catches_a_failed_move_by_the_documented_error(tmp_path: Path) -> None:
    path = tmp_path / "program.py"
    path.write_text(
        "def run(robot, task):\n"
        "    try:\n"
        "        robot.arm.move_pose([0.4, 0.0, -0.2])\n"
        "    except RobotCallError as error:\n"
        "        robot.log(error.status)\n"
        "        robot.arm.home()\n"
    )
    outcome = run_program(path, tmp_path / "trial", "lift the cube", 60.0, FAKE_BACKEND)
    assert outcome.status == "completed", outcome.error
    trace = (tmp_path / "trial" / "trace.jsonl").read_text()
    lines = [TraceLine.model_validate_json(line) for line in trace.splitlines()]
    assert [(line.call, line.status) for line in lines] == [
        ("arm.move_pose", "PLANNING_FAILED"),
        ("log", "OK"),
        ("arm.home", "OK"),
    ]


@pytest.mark.parametrize(
    ("running", "explicit", "expected"),
    [
        (["stack"], None, "stack"),
        (["stack"], "chosen", "chosen"),
        (["folder", "stack"], None, "folder"),
        ([], None, "folder"),
    ],
)
def test_a_program_run_from_any_folder_joins_the_running_stack(mocker, running, explicit, expected):
    config = SimpleNamespace(
        domain_id=explicit or "folder", model_fields_set={"domain_id"} if explicit else set()
    )
    mocker.patch.object(runner, "global_config", config)
    mocker.patch.object(runner, "adopt_workspace_pinned_domain")
    mocker.patch.object(
        runner, "list_runs", return_value=[mocker.Mock(domain_id=domain) for domain in running]
    )
    assert runner._stack_env()["DIMOS_DOMAIN_ID"] == expected


def test_a_program_run_does_not_guess_between_stacks(mocker):
    mocker.patch.object(runner, "adopt_workspace_pinned_domain")
    config = SimpleNamespace(domain_id="folder", model_fields_set=set())
    mocker.patch.object(runner, "global_config", config)
    mocker.patch.object(
        runner, "list_runs", return_value=[mocker.Mock(domain_id=name) for name in ("a", "b")]
    )
    with pytest.raises(SystemExit, match="DIMOS_DOMAIN_ID"):
        runner._stack_env()


def test_a_program_runs_only_on_a_stack_of_its_blueprint(mocker) -> None:
    mocker.patch.object(runner, "adopt_workspace_pinned_domain")
    config = SimpleNamespace(domain_id="folder", model_fields_set=set())
    mocker.patch.object(runner, "global_config", config)
    stack = mocker.Mock(domain_id="stack", blueprint="metal-sim")
    listed = mocker.patch.object(runner, "list_runs", return_value=[stack])
    assert runner._stack_env("metal-sim")["DIMOS_DOMAIN_ID"] == "stack"
    with pytest.raises(SystemExit, match="'real-arm', but domain 'stack' runs metal-sim"):
        runner._stack_env("real-arm")
    listed.return_value = []
    with pytest.raises(SystemExit, match="runs no stack"):
        runner._stack_env("metal-sim")


def test_a_program_is_killed_at_the_timeout(tmp_path: Path) -> None:
    path = tmp_path / "program.py"
    path.write_text("def run(robot, task):\n    while True:\n        pass\n")
    outcome = run_program(path, tmp_path / "trial", "lift the cube", 5.0, FAKE_BACKEND)
    assert outcome.status == "timeout"
    assert outcome.duration_s >= 5.0
    assert not (tmp_path / "trial" / "outcome.json").exists()


def test_a_stop_reaches_the_broker_without_waiting_for_the_next_poll(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(runner, "_EXIT_POLL_S", 10.0)
    path = tmp_path / "program.py"
    path.write_text("def run(robot, task):\n    pass\n")
    stop = threading.Event()
    timer = threading.Timer(0.2, stop.set)
    started = time.monotonic()
    timer.start()
    with pytest.raises(RunStoppedError):
        run_program(path, tmp_path / "trial", "lift", 60.0, FAKE_BACKEND, stop=stop)
    timer.join()
    assert time.monotonic() - started < 5.0


class Bench:
    """A scene holding a cube and a bowl, a box filter that keeps its boxes by
    name and, while ``mapping``, sends a map captured after each change."""

    info = PlanningGroupInfo("arm", ("j0",), "world", "tip", True, grasp_point=(0.0, 0.0, 0.08))

    def __init__(self) -> None:
        self.boxes: set[str] = set()
        self.maps = MapStamps()
        self.mapping = True

    def _send_map(self) -> None:
        if self.mapping:
            self.maps.on_map(PointCloud2(ts=time.time() + 1.0))

    def scan(self, names: list[str], window_s: float = 10.0) -> list[dict[str, Any]]:
        found = [("cube", 0.2), ("bowl", 0.36)]
        return [
            {"id": name, "label": name, "position": [x, 0.0, 0.02], "size": [0.04] * 3}
            for name, x in found
            if name in names
        ]

    def set_box(self, name: str, pose: object, size: object, frame_id: str | None = None) -> bool:
        self.boxes.add(name)
        self._send_map()
        return True

    def clear_box(self, name: str) -> bool:
        removed = name in self.boxes
        self.boxes.discard(name)
        self._send_map()
        return removed


def test_cleared_objects_stay_out_of_the_map_together_until_restore(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # The simulated map is stamped one second after each filter change.
    monkeypatch.setattr(time, "time", lambda: 100.0)
    bench = Bench()
    live = DimosBackend(bench, bench, bench, bench, bench.maps)
    live.objects(["cube", "bowl"])
    live.clear_object("cube", 0.03)
    live.clear_object("bowl", 0.03)
    assert {box.rsplit("/", 1)[1] for box in bench.boxes} == {"cube", "bowl"}
    other = DimosBackend(bench, bench, bench, bench, bench.maps)
    other.objects(["cube"])
    other.clear_object("cube", 0.03)
    assert len(bench.boxes) == 3
    live.restore()
    assert len(bench.boxes) == 1
    other.restore()
    assert bench.boxes == set()


def test_restore_attempts_every_box_and_retries_only_failed_clears(mocker: MockerFixture) -> None:
    bench = Bench()
    live = DimosBackend(bench, bench, bench, bench, bench.maps)
    live.objects(["cube", "bowl"])
    live.clear_object("cube", 0.03)
    live.clear_object("bowl", 0.03)
    bowl, cube = sorted(bench.boxes)
    rpc = mocker.patch.object(
        bench,
        "clear_box",
        wraps=bench.clear_box,
        side_effect=[TimeoutError("lost reply"), mocker.DEFAULT, mocker.DEFAULT],
    )
    wait = mocker.patch.object(bench.maps, "wait_newer", side_effect=[False, True])

    with pytest.raises(TimeoutError, match="lost reply"):
        live.restore()
    wait.assert_called_once()
    assert bench.boxes == {bowl}

    live.restore()
    assert rpc.call_args_list == [mocker.call(bowl), mocker.call(cube), mocker.call(bowl)]
    assert not bench.boxes


def test_restore_retry_rewaits_for_map_after_wait_timeout(mocker: MockerFixture) -> None:
    bench = Bench()
    live = DimosBackend(bench, bench, bench, bench, bench.maps)
    live.objects(["cube"])
    live.clear_object("cube", 0.03)
    rpc = mocker.patch.object(bench, "clear_box", wraps=bench.clear_box)
    wait = mocker.patch.object(bench.maps, "wait_newer", side_effect=[False, True])

    with pytest.raises(RobotCallError) as raised:
        live.restore()
    assert raised.value.status == "TIMEOUT"
    assert not bench.boxes

    live.restore()
    assert rpc.call_count == 1
    assert wait.call_count == 2


def test_restore_retry_waits_for_map_when_lost_reply_already_removed_the_box(
    mocker: MockerFixture,
) -> None:
    bench = Bench()
    live = DimosBackend(bench, bench, bench, bench, bench.maps)
    live.objects(["cube"])
    live.clear_object("cube", 0.03)
    [cube] = bench.boxes
    orig_clear = bench.clear_box
    first_call = True

    def clear_box(name: str) -> bool:
        nonlocal first_call
        removed = orig_clear(name)
        if first_call:
            first_call = False
            raise TimeoutError("lost reply after removal")
        return removed

    mocker.patch.object(bench, "clear_box", side_effect=clear_box)
    wait = mocker.patch.object(bench.maps, "wait_newer", side_effect=[False, True])

    with pytest.raises(TimeoutError, match="lost reply after removal"):
        live.restore()
    assert not bench.boxes

    # Retry sees clear_box return False (box already gone), so it must still require a fresh map.
    with pytest.raises(RobotCallError) as raised:
        live.restore()
    assert raised.value.status == "TIMEOUT"
    assert wait.call_count == 1

    live.restore()
    assert wait.call_count == 2
    assert cube not in bench.boxes


def test_pending_exclusion_record_persists_before_rpc_and_clears_only_after_map_confirmation(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    bench = Bench()
    live = DimosBackend(bench, bench, bench, bench, bench.maps, tmp_path)
    live.objects(["cube", "bowl"])

    seen_before_rpc: list[list[str]] = []
    orig_set_box = bench.set_box

    def capture_set_box(name: str, pose: object, size: object, frame_id: str | None = None) -> bool:
        pending_files = list(tmp_path.glob(f"*{backend.PENDING_BOX_SUFFIX}"))
        assert len(pending_files) == 1
        seen_before_rpc.append(json.loads(pending_files[0].read_text()))
        return orig_set_box(name, pose, size, frame_id)

    mocker.patch.object(bench, "set_box", side_effect=capture_set_box)
    live.clear_object("cube", 0.03)
    live.clear_object("bowl", 0.03)
    bowl, cube = sorted(bench.boxes)
    assert seen_before_rpc == [[cube], [bowl, cube]]
    [pending_file] = list(tmp_path.glob(f"*{backend.PENDING_BOX_SUFFIX}"))

    # Failed clear_box or map timeout keeps the pending record on disk.
    orig_clear = bench.clear_box
    first_call = True

    def clear_box(name: str) -> bool:
        nonlocal first_call
        if first_call:
            first_call = False
            raise TimeoutError("lost reply")
        return orig_clear(name)

    mocker.patch.object(bench, "clear_box", side_effect=clear_box)
    wait = mocker.patch.object(bench.maps, "wait_newer", side_effect=[True, False, True])

    with pytest.raises(TimeoutError, match="lost reply"):
        live.restore()
    assert pending_file.is_file()

    with pytest.raises(RobotCallError) as raised:
        live.restore()
    assert raised.value.status == "TIMEOUT"
    assert pending_file.is_file()

    live.restore()
    assert wait.call_count == 3
    assert not pending_file.exists()


def test_clear_object_does_not_dispatch_set_box_when_persistence_fails(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    bench = Bench()
    missing_dir = tmp_path / "missing"
    live = DimosBackend(bench, bench, bench, bench, bench.maps, missing_dir)
    live.objects(["cube"])
    set_box = mocker.patch.object(bench, "set_box", wraps=bench.set_box)

    with pytest.raises(OSError):
        live.clear_object("cube", 0.03)

    set_box.assert_not_called()
    assert not bench.boxes
    assert not live._boxes


def test_clearing_an_object_times_out_when_no_newer_map_arrives(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(backend, "MAP_TIMEOUT_S", 0.0)
    bench = Bench()
    bench.mapping = False
    live = DimosBackend(bench, bench, bench, bench, bench.maps)
    live.objects(["cube"])
    with pytest.raises(RobotCallError) as raised:
        live.clear_object("cube", 0.03)
    assert raised.value.status == "TIMEOUT"


@pytest.fixture
def motion_rpc(mocker):
    rpc = mocker.Mock(spec=ManipulationSpec)
    tip = PoseStamped(
        position=[0.3, 0.1, 0.2], orientation=Quaternion.from_euler(Vector3(2.5, 0.3, -0.7))
    )
    home = JointState(name=["j0"], position=[0.2])
    rpc.get_state.return_value = SimpleNamespace(
        groups={"arm": PlanningGroupState(None, tip, 1.0, {"home": home})}
    )
    plan = PlanResult(PlanStatus.SUCCEEDED, plan=GeneratedPlan(("arm",), JointTrajectory()))
    rpc.plan_to_joints.return_value = plan
    rpc.plan_to_poses.return_value = plan
    rpc.move_linear.return_value = MoveResult(plan, None, (0.0, 0.0, 0.1), True)
    rpc.execute.return_value = ExecutionResult(ExecutionStatus.ACCEPTED)
    rpc.wait_for_execution.return_value = ExecutionResult(ExecutionStatus.COMPLETED)
    rpc.cancel.return_value = ExecutionResult(ExecutionStatus.ABORTED)
    rpc.clear_planned_path.return_value = CommandResult(CommandStatus.SUCCEEDED)
    rpc.set_gripper_position.return_value = CommandResult(CommandStatus.SUCCEEDED)
    return rpc


@pytest.fixture
def live(motion_rpc):
    bench = Bench()
    return DimosBackend(Arm(motion_rpc, bench.info), bench, bench, FakeBackend(), bench.maps)


def test_poses_are_the_grasp_point_and_round_trip_to_the_same_tip_pose(live, motion_rpc):
    tip = motion_rpc.get_state.return_value.groups["arm"].end_effector_pose
    grasp = live.pose()
    expected = Rotation.from_quat(tip.orientation.to_tuple()).apply([0.0, 0.0, 0.08])
    assert grasp.position == pytest.approx(tuple(tip.position.to_tuple() + expected))
    live.move_pose((0.0, 0.0, 0.0), None)
    live.move_pose(grasp.position, grasp.orientation)
    target = motion_rpc.plan_to_poses.call_args.args[0]["arm"]
    assert target.position.to_tuple() == pytest.approx(tip.position.to_tuple())
    assert target.orientation.to_tuple() == pytest.approx(tip.orientation.to_tuple())


def test_live_backend_subscribes_to_the_map_from_the_filter_that_clears_objects(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    app = mocker.patch.object(backend.Dimos, "connect").return_value
    app.list_streams.return_value = [
        StreamInfo("color_image", "Image", "camera", "out"),
        StreamInfo("filtered_cloud", "PointCloud2", "wrist_filter", "out"),
        StreamInfo("filtered_cloud", "PointCloud2", "map_filter", "out"),
    ]
    bench = Bench()
    map_filter = mocker.Mock()
    app.find_module_by_spec.side_effect = {
        ObjectSceneSpec: bench,
        PointCloudBoxFilterSpec: map_filter,
    }.__getitem__
    mocker.patch.object(backend.Arm, "from_app", return_value=bench)
    mocker.patch.object(backend.atexit, "register")

    created = backend.backend(tmp_path)

    assert isinstance(created, DimosBackend)
    assert created._pending is not None and created._pending.parent == tmp_path
    map_filter.get_stream.assert_called_once_with("filtered_cloud")
    map_filter.get_stream.return_value.subscribe.assert_called_once()


@pytest.fixture
def control_pipe() -> Iterator[tuple[BinaryIO, BinaryIO]]:
    read, write = os.pipe()
    with os.fdopen(read, "rb") as control, os.fdopen(write, "wb") as caller:
        yield control, caller


@pytest.mark.parametrize(
    ("ending", "status"), [("pass", "completed"), ("raise ValueError('miss')", "raised")]
)
def test_broker_restores_exclusions_when_candidate_exits(tmp_path, control_pipe, ending, status):
    program = tmp_path / "program.py"
    program.write_text(f"def run(robot, task):\n    robot.scene.clear('cube')\n    {ending}\n")
    bench = FakeBackend()
    robot = Robot(bench, tmp_path)
    outcome = _run_candidate(program, "grasp", robot, bench, control_pipe[0])
    assert outcome is not None and outcome.status == status
    assert bench.cleared == {}
    assert (
        TraceLine.model_validate_json((tmp_path / "trace.jsonl").read_text()).call == "scene.clear"
    )


def test_interrupted_motion_is_stopped_before_the_map_is_restored(tmp_path, control_pipe):
    started, cancelled, settled = threading.Event(), threading.Event(), threading.Event()

    class MovingArm(FakeBackend):
        def move_linear(self, dx: float, dy: float, dz: float) -> None:
            started.set()
            if not cancelled.wait(10):
                raise TimeoutError("broker did not cancel remote motion")
            settled.set()

        def cancel(self) -> None:
            cancelled.set()

        def restore(self) -> None:
            assert settled.is_set()
            super().restore()

    program = tmp_path / "move.py"
    program.write_text(
        "def run(robot, task):\n    robot.scene.clear('cube')\n    robot.arm.move_linear(dz=0.1)\n"
    )
    bench = MovingArm()
    control, caller = control_pipe
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(
            _run_candidate, program, "lift", Robot(bench, tmp_path), bench, control
        )
        try:
            assert started.wait(10)
            assert bench.cleared == {"cube": 0.03}
        finally:
            caller.close()
        assert result.result(timeout=10) is None
    assert settled.is_set() and bench.cleared == {}


def test_broker_cancels_unconfirmed_arm_motion_after_gripper_success(
    tmp_path, control_pipe, live, motion_rpc
):
    motion_rpc.execute.side_effect = TimeoutError("lost arm reply")
    program = tmp_path / "recover.py"
    program.write_text(
        "def run(robot, task):\n"
        "    try:\n"
        "        robot.arm.move_linear(dz=0.1)\n"
        "    except RuntimeError:\n"
        "        robot.gripper.open()\n"
    )

    outcome = _run_candidate(program, "recover", Robot(live, tmp_path), live, control_pipe[0])

    assert outcome is not None and outcome.status == "completed"
    motion_rpc.set_gripper_position.assert_called_once_with(1.0, planning_group="arm")
    motion_rpc.cancel.assert_called_once_with()


@pytest.mark.parametrize("call", ["arm.move_linear(dz=0.1)", "arm.home()", "gripper.close()"])
def test_motion_waiting_for_its_keyframe_does_not_start_after_a_stop(
    tmp_path, control_pipe, mocker, motion_rpc, call
):
    capturing, cancelled = threading.Event(), threading.Event()

    class SlowCamera(FakeBackend):
        def capture(self, path: Path) -> None:
            capturing.set()
            assert cancelled.wait(10)
            super().capture(path)

    bench = Bench()
    live = DimosBackend(Arm(motion_rpc, bench.info), bench, bench, SlowCamera(), bench.maps)
    cancel = live.cancel

    def cancel_then_release_camera() -> None:
        cancel()
        cancelled.set()

    mocker.patch.object(live, "cancel", side_effect=cancel_then_release_camera)
    program = tmp_path / "move.py"
    program.write_text(f"def run(robot, task):\n    robot.{call}\n")
    control, caller = control_pipe
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(
            _run_candidate, program, "lift", Robot(live, tmp_path), live, control
        )
        try:
            assert capturing.wait(10)
        finally:
            caller.close()
        assert result.result(timeout=10) is None

    assert motion_rpc.method_calls == []
    line = TraceLine.model_validate_json((tmp_path / "trace.jsonl").read_text())
    assert line.status == "RAISED" and "stopped before" in line.result


@pytest.mark.parametrize(
    ("method", "args", "blocked_rpc"),
    [
        ("home", (), "get_state"),
        ("home", (), "plan_to_joints"),
        ("move_joints", ([0.1],), "plan_to_joints"),
        ("move_pose", ((0.1, 0.2, 0.3), None), "plan_to_poses"),
        ("move_linear", (0.0, 0.0, 0.1), "move_linear"),
    ],
)
def test_stop_during_preparation_prevents_execution(live, motion_rpc, method, args, blocked_rpc):
    entered, resume = threading.Event(), threading.Event()
    rpc = getattr(motion_rpc, blocked_rpc)

    def prepare(*args, **kwargs):
        entered.set()
        assert resume.wait(5)
        return rpc.return_value

    rpc.side_effect = prepare
    with ThreadPoolExecutor(max_workers=1) as worker:
        motion = worker.submit(getattr(live, method), *args)
        try:
            assert entered.wait(5)
            live.cancel()
        finally:
            resume.set()
        with pytest.raises(RunStoppedError):
            motion.result(timeout=5)

    motion_rpc.cancel.assert_called_once_with()
    motion_rpc.execute.assert_not_called()
    motion_rpc.clear_planned_path.assert_called_once_with()


def test_stop_after_planning_discards_the_plan_before_dispatch(live, motion_rpc, mocker):
    planned, resume = threading.Event(), threading.Event()
    plan_preset = live._arm.plan_preset

    def pause_after_planning(name: str) -> PlannedMotion:
        motion = plan_preset(name)
        planned.set()
        assert resume.wait(5)
        return motion

    mocker.patch.object(live._arm, "plan_preset", side_effect=pause_after_planning)
    with ThreadPoolExecutor(max_workers=1) as worker:
        motion = worker.submit(live.home)
        try:
            assert planned.wait(5)
            live.cancel()
        finally:
            resume.set()
        with pytest.raises(RunStoppedError):
            motion.result(timeout=5)

    motion_rpc.execute.assert_not_called()
    motion_rpc.clear_planned_path.assert_called_once_with()


@pytest.mark.parametrize("method", ["home", "move_linear"])
def test_stop_interrupts_active_execution_without_waiting_for_completion(live, motion_rpc, method):
    waiting, cancelled = threading.Event(), threading.Event()

    def wait_for_execution() -> ExecutionResult:
        waiting.set()
        assert cancelled.wait(5)
        return ExecutionResult(ExecutionStatus.ABORTED)

    def cancel() -> ExecutionResult:
        cancelled.set()
        return ExecutionResult(ExecutionStatus.ABORTED)

    motion_rpc.wait_for_execution.side_effect = wait_for_execution
    motion_rpc.cancel.side_effect = cancel
    with ThreadPoolExecutor(max_workers=1) as worker:
        args = () if method == "home" else (0.0, 0.0, 0.1)
        motion = worker.submit(getattr(live, method), *args)
        assert waiting.wait(5)
        live.cancel()
        with pytest.raises(RobotCallError) as error:
            motion.result(timeout=5)

    assert error.value.status == "EXECUTION_FAILED"
    motion_rpc.cancel.assert_called_once_with()
    motion_rpc.set_gripper_position.assert_not_called()


def test_home_executes_the_fresh_preset_and_waits_for_completion(live, motion_rpc):
    home = motion_rpc.get_state.return_value.groups["arm"].joint_presets["home"]

    live.home()
    live.cancel()

    motion_rpc.plan_to_joints.assert_called_once_with({"arm": home}, speed_scale=None)
    motion_rpc.execute.assert_called_once_with(
        blocking=False, plan_id=motion_rpc.plan_to_joints.return_value.plan.plan_id
    )
    motion_rpc.wait_for_execution.assert_called_once_with()
    motion_rpc.cancel.assert_not_called()


def test_rejected_dispatch_never_waits_for_an_old_execution(live, motion_rpc):
    motion_rpc.execute.return_value = ExecutionResult(ExecutionStatus.REJECTED)

    with pytest.raises(RobotCallError) as error:
        live.home()

    assert error.value.status == "EXECUTION_FAILED"
    motion_rpc.wait_for_execution.assert_not_called()


def test_execution_timeout_still_requires_cancellation(live, motion_rpc):
    motion_rpc.wait_for_execution.return_value = ExecutionResult(ExecutionStatus.TIMED_OUT)

    with pytest.raises(RobotCallError) as error:
        live.home()
    live.cancel()

    assert error.value.status == "TIMEOUT"
    motion_rpc.cancel.assert_called_once_with()


def test_linear_move_plans_without_dispatch_then_executes_by_id(live, motion_rpc):
    live.move_linear(0.0, 0.0, 0.1)

    motion_rpc.move_linear.assert_called_once_with(
        dx=0.0, dy=0.0, dz=0.1, planning_group="arm", plan_only=True
    )
    motion_rpc.execute.assert_called_once_with(
        blocking=False, plan_id=motion_rpc.move_linear.return_value.plan.plan.plan_id
    )
    motion_rpc.wait_for_execution.assert_called_once_with()


def test_stop_holds_an_active_gripper_once(tmp_path, control_pipe, live, motion_rpc, mocker):
    moving, held = threading.Event(), threading.Event()

    def set_gripper_position(position: float, planning_group: str) -> CommandResult:
        if position == 0.6:
            held.set()
        return CommandResult(CommandStatus.SUCCEEDED)

    def get_state() -> SimpleNamespace:
        opening = 0.6
        if not motion_rpc.set_gripper_position.called:
            opening = 1.0
        elif not moving.is_set():
            # Keep the first poll in flight while the broker reads and holds the jaw.
            moving.set()
            assert held.wait(5)
            opening = 0.9
        return SimpleNamespace(groups={"arm": PlanningGroupState(None, None, opening)})

    motion_rpc.set_gripper_position.side_effect = set_gripper_position
    motion_rpc.get_state.side_effect = get_state
    program = tmp_path / "program.py"
    program.write_text("def run(robot, task):\n    robot.gripper.close()\n")
    control, caller = control_pipe
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(
            _run_candidate, program, "grasp", Robot(live, tmp_path), live, control
        )
        try:
            assert moving.wait(10)
        finally:
            caller.close()
        assert result.result(timeout=10) is None

    assert motion_rpc.set_gripper_position.call_args_list == [
        mocker.call(0.0, planning_group="arm"),
        mocker.call(0.6, planning_group="arm"),
    ]
    line = TraceLine.model_validate_json((tmp_path / "trace.jsonl").read_text())
    assert line.status == "EXECUTION_FAILED" and "ABORTED" in line.result


def _jaw(opening: float) -> SimpleNamespace:
    return SimpleNamespace(groups={"arm": PlanningGroupState(None, None, opening)})


def test_stop_preserves_the_target_of_a_settled_grasp(live, motion_rpc):
    motion_rpc.get_state.side_effect = [_jaw(opening) for opening in (1.0, 0.6, 0.6, 0.6)]

    live.close_gripper()
    live.cancel()

    motion_rpc.set_gripper_position.assert_called_once_with(0.0, planning_group="arm")


def test_stop_before_the_jaw_opens_keeps_the_held_object(live, motion_rpc):
    motion_rpc.get_state.side_effect = [_jaw(opening) for opening in (1.0, 0.38, 0.38, 0.38)]
    live.close_gripper()
    polling, resume = threading.Event(), threading.Event()

    def get_state() -> SimpleNamespace:
        if motion_rpc.set_gripper_position.call_count == 2 and not polling.is_set():
            polling.set()
            assert resume.wait(5)
        return _jaw(0.38)

    motion_rpc.get_state.side_effect = get_state
    with ThreadPoolExecutor(max_workers=1) as worker:
        opening = worker.submit(live.open_gripper)
        try:
            assert polling.wait(5)
            live.cancel()
        finally:
            resume.set()
        with pytest.raises((RobotCallError, RunStoppedError)):
            opening.result(timeout=5)

    targets = [call.args[0] for call in motion_rpc.set_gripper_position.call_args_list]
    assert targets == [0.0, 1.0, 0.0]


def test_stop_ends_the_wait_for_the_jaw(live, motion_rpc):
    polling = threading.Event()

    def get_state() -> SimpleNamespace:
        if motion_rpc.set_gripper_position.called:
            polling.set()
        # A reading that never settles would otherwise hold the call for its whole timeout.
        return _jaw(0.5 + 0.02 * (motion_rpc.get_state.call_count % 2))

    motion_rpc.get_state.side_effect = get_state
    with ThreadPoolExecutor(max_workers=1) as worker:
        closing = worker.submit(live.close_gripper)
        assert polling.wait(5)
        live.cancel()
        with pytest.raises(RobotCallError, match="ABORTED"):
            closing.result(timeout=5)


@pytest.mark.parametrize(
    ("openings", "holds"),
    [
        # Before the command, then at the stop: still closing.
        ((1.0, 0.8, 0.6, 0.5), [0.5]),
        # Closed on an object while the reply was missing: the grip stays.
        ((1.0, 0.38, 0.38), []),
    ],
)
def test_stop_after_a_lost_gripper_reply_holds_only_a_moving_jaw(
    live, motion_rpc, mocker, openings, holds
):
    motion_rpc.set_gripper_position.side_effect = [TimeoutError("lost reply"), mocker.DEFAULT]
    motion_rpc.get_state.side_effect = [_jaw(opening) for opening in openings]

    with pytest.raises(TimeoutError, match="lost reply"):
        live.close_gripper()
    live.cancel()

    targets = [call.args[0] for call in motion_rpc.set_gripper_position.call_args_list]
    assert targets == [0.0, *holds]


def test_a_program_that_ends_on_a_lost_reply_is_cleaned_up_at_once(
    tmp_path, control_pipe, live, motion_rpc, mocker, monkeypatch
):
    monkeypatch.setattr(runner, "_STOP_POLL_S", 10.0)
    motion_rpc.set_gripper_position.side_effect = [TimeoutError("lost reply"), mocker.DEFAULT]
    program = tmp_path / "close.py"
    program.write_text("def run(robot, task):\n    robot.gripper.close()\n")
    started = time.monotonic()

    outcome = _run_candidate(program, "grasp", Robot(live, tmp_path), live, control_pipe[0])

    assert time.monotonic() - started < 5.0
    assert outcome is not None and outcome.status == "raised"
    assert motion_rpc.set_gripper_position.call_count == 2


def test_stop_cancels_the_arm_while_the_dispatch_reply_is_missing(live, motion_rpc, monkeypatch):
    monkeypatch.setattr(backend, "DISPATCH_TIMEOUT_S", 0.05, raising=False)
    dispatched, cancelled = threading.Event(), threading.Event()

    def lose_the_reply(**kwargs: object) -> ExecutionResult:
        dispatched.set()
        in_time = cancelled.wait(3)
        raise TimeoutError("lost reply" if in_time else "the arm was never cancelled")

    def cancel() -> ExecutionResult:
        cancelled.set()
        return ExecutionResult(ExecutionStatus.ABORTED)

    motion_rpc.execute.side_effect = lose_the_reply
    motion_rpc.cancel.side_effect = cancel
    with ThreadPoolExecutor(max_workers=1) as worker:
        motion = worker.submit(live.home)
        assert dispatched.wait(5)
        live.cancel()
        with pytest.raises(TimeoutError, match="lost reply"):
            motion.result(timeout=5)


def test_stop_holds_the_jaw_after_a_lost_gripper_reply(live, motion_rpc, mocker):
    motion_rpc.set_gripper_position.side_effect = [TimeoutError("lost reply"), mocker.DEFAULT]

    with pytest.raises(TimeoutError, match="lost reply"):
        live.close_gripper()
    live.cancel()

    assert motion_rpc.set_gripper_position.call_args_list == [
        mocker.call(0.0, planning_group="arm"),
        mocker.call(1.0, planning_group="arm"),
    ]


def test_candidate_os_profile_denies_opening_a_host_file(tmp_path):
    marker = tmp_path / "host-only.txt"
    marker.write_text("host data")
    check = """
import os, runpy, sys
from pathlib import Path
marker = Path(sys.argv[2])
assert marker.read_text() == 'host data'
runpy.run_path(sys.argv[1])['_confine'](os.environ.get('DIMOS_LIBSECCOMP', 'libseccomp.so.2'))
try:
    marker.read_bytes()
except PermissionError:
    sys.exit(0)
sys.exit(1)
"""
    subprocess.run(
        [sys.executable, "-I", "-S", "-c", check, candidate.__file__, str(marker)], check=True
    )


def test_unconfirmed_stop_restores_exclusions_and_fails_the_run(tmp_path, control_pipe, mocker):
    program = tmp_path / "move.py"
    program.write_text("def run(robot, task):\n    robot.scene.clear('cube')\n")
    bench = FakeBackend()
    mocker.patch.object(bench, "cancel", side_effect=RuntimeError("stop unconfirmed"))
    with pytest.raises(RuntimeError, match="stop unconfirmed"):
        _run_candidate(program, "grasp", Robot(bench, tmp_path), bench, control_pipe[0])
    assert bench.cleared == {}
