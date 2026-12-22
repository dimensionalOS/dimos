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

from collections import deque
from contextlib import closing
import gc
import json
from pathlib import Path
import sqlite3
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from dimos.e2e_tests.dimos_cli_call import DimosCliCall
from dimos.evals.constants import RAW_ARM_README, RAW_README
from dimos.evals.environments import mujoco_sim
from dimos.evals.environments.lib.recorded_poses import last_body_transform
from dimos.evals.environments.mujoco_sim import MujocoEnvironment
from dimos.evals.guide import PYTHON_API_GUIDE
from dimos.manipulation.manipulation_module import ManipulationModuleConfig
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.stream import Stream
from dimos.memory.type.observation import Observation
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


def environment(**kwargs):
    return MujocoEnvironment(blueprint=["xarm-perception-sim", "mcp-server"], **kwargs)


def _tf(ts: float, child: str, z: float) -> TFMessage:
    return TFMessage(
        Transform(translation=Vector3(0.4, 0.08, z), frame_id="world", child_frame_id=child, ts=ts)
    )


def test_launch_flags(monkeypatch):
    monkeypatch.delenv("MUJOCOSIMMODULE__HEADLESS", raising=False)
    env = environment(tracked_bodies=("apple", "cup"))
    proc = DimosCliCall()
    env.configure_launch(proc)
    assert proc.simulator == "mujoco"
    assert proc.extra_env["MUJOCOSIMMODULE__HEADLESS"] == "true"
    assert json.loads(proc.extra_env["MUJOCOSIMMODULE__TRACKED_BODIES"]) == ["apple", "cup"]
    assert proc.global_args == [
        "--record-topics",
        "color_image,camera_info,coordinator_joint_state,tf,body_poses,odom",
    ]

    proc = DimosCliCall()
    environment().configure_launch(proc)
    assert "MUJOCOSIMMODULE__TRACKED_BODIES" not in proc.extra_env

    proc = DimosCliCall()
    environment(scene=Path("scenes/table.xml")).configure_launch(proc)
    assert proc.extra_env["MUJOCOSIMMODULE__ADDRESS"] == str(Path("scenes/table.xml").resolve())
    assert "CONTROLCOORDINATOR__HARDWARE" not in proc.extra_env

    proc = DimosCliCall()
    environment(base_height=0.912).configure_launch(proc)
    assert json.loads(proc.extra_env["MANIPULATIONMODULE__MODEL__BASE_POSE"]) == {
        "frame_id": "world",
        "position": [0.0, 0.0, 0.912],
    }
    assert "--xarm7-sim-base-height" not in proc.global_args

    monkeypatch.setenv("MUJOCOSIMMODULE__HEADLESS", "false")
    proc = DimosCliCall()
    environment(module_env={"PERCEPTIONLOCALIZE__DETECTOR": "yoloe"}).configure_launch(proc)
    assert proc.extra_env["MUJOCOSIMMODULE__HEADLESS"] == "false"
    assert proc.extra_env["PERCEPTIONLOCALIZE__DETECTOR"] == "yoloe"


def test_module_env_reaches_blueprint_parser(monkeypatch):
    monkeypatch.delenv("MUJOCOSIMMODULE__HEADLESS", raising=False)
    from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
    from dimos.robot.manipulators.xarm.blueprints.simulation import xarm_perception_sim

    proc = DimosCliCall()
    environment(
        tracked_bodies=("apple", "cup"),
        base_height=0.912,
        module_env={
            "MANIPULATIONLOCALIZE__DETECTOR": "yoloe",
            "MANIPULATIONLOCALIZE__SEGMENTER": "yolo",
        },
    ).configure_launch(proc)
    parsed = BlueprintConfigParser(xarm_perception_sim.solidify()).parse(environ=proc.extra_env)
    perception = parsed.module_kwargs("manipulationlocalize")
    assert perception["detector"] == "yoloe"
    assert perception["segmenter"] == "yolo"
    sim = parsed.module_kwargs("mujocosimmodule")
    assert sim["headless"] is True
    assert sim["tracked_bodies"] == ["apple", "cup"]

    mounted = ManipulationModuleConfig(**parsed.module_kwargs("manipulationmodule"))
    assert mounted.model.base_pose.position.z == pytest.approx(0.912)
    defaults = BlueprintConfigParser(xarm_perception_sim.solidify()).parse(environ={})
    default = ManipulationModuleConfig(**defaults.module_kwargs("manipulationmodule"))
    assert default.model.base_pose.position.z == pytest.approx(0.12)
    assert mounted.model.joint_names == default.model.joint_names
    assert mounted.model.base_pose.orientation == default.model.base_pose.orientation


def test_latest_pose_needs_odom():
    env = environment()
    with MemoryStore() as store:
        with pytest.raises(LookupError):
            env.latest_pose(store)
        store.stream("odom", PoseStamped).append(PoseStamped(ts=5, frame_id="world"))
        assert env.latest_pose(store).ts == 5


def test_raw_arm_blueprint_configures_its_bridge():
    from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
    from dimos.robot.manipulators.xarm.blueprints.robot_simulation import xarm_sim

    env = MujocoEnvironment(
        blueprint=["xarm-sim", "mcp-server"], raw_bridge=True, raw_guide=RAW_ARM_README
    )
    assert env.provides_raw_robot
    parsed = BlueprintConfigParser(xarm_sim.solidify()).parse(
        environ={"RAWROBOTBRIDGE__ENDPOINT": "tcp/127.0.0.1:12345"}
    )
    bridge = parsed.module_kwargs("rawrobotbridge")
    assert bridge["ee_frame"] == "link_tcp" and bridge["gripper_joint"] == "arm/drive_joint"
    assert bridge["gripper_range"] == (0.85, 0.0)  # (closed, open) in rad
    assert bridge["endpoint"] == "tcp/127.0.0.1:12345"  # the per-run endpoint still applies
    tasks = parsed.module_kwargs("ControlCoordinator")["tasks"]
    assert any(task["type"] == "eef_twist" for task in tasks)


def test_suite_guide_becomes_robot_md(tmp_path):
    from dimos.evals.agents.pi import PiAdapter
    from dimos.evals.suites.mujoco_xarm_pick import SUITE
    from dimos.evals.types import RunningEnvironment

    env = RunningEnvironment(
        mcp_url="unused",
        streams=(),
        artifacts={},
        raw_endpoint="tcp/127.0.0.1:12345",
        raw_guide=SUITE[0].environment.config.raw_guide,
    )
    guide = PiAdapter(no_dimos=True)._no_dimos_files(env, tmp_path)["robot"].read_text()
    assert "tcp/127.0.0.1:12345" in guide
    assert "robot/arm/twist/json" in guide and "cmd_vel/json" not in guide
    assert "0.1 m/s" in guide and "0.5 rad/s" in guide  # limits filled in
    assert "xArm7" in guide  # suite notes appended


def test_no_dimos_run_without_a_guide_is_refused_before_launch():
    from dimos.evals.agents.pi import PiAdapter

    unguided = MujocoEnvironment(blueprint=["xarm-sim"], raw_bridge=True)
    with pytest.raises(ValueError, match="raw_guide"):
        PiAdapter(no_dimos=True).preflight(unguided)


def test_navigation_suites_keep_the_go2_guide():
    from dimos.evals.suites.belief_apartment_qa import SUITE as BELIEF
    from dimos.evals.suites.dimsim_apartment_qa import SUITE as DIMSIM

    for suite in (DIMSIM, BELIEF):
        assert {case.environment.config.raw_guide for case in suite} == {RAW_README}


def test_ready_needs_fresh_streams_and_tracked_body_poses():
    env = environment(tracked_bodies=("apple",))
    with MemoryStore() as store:
        with pytest.raises(TimeoutError, match="apple"):
            env.wait_ready(store, deadline=time.monotonic() + 0.3)
        now = time.time()
        store.stream("color_image", Image).append(
            Image(data=np.zeros((1, 1, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=now)
        )
        store.stream("coordinator_joint_state", JointState).append(
            JointState(ts=now, name=["j1"], position=[0.0], velocity=[0.0])
        )
        store.stream("body_poses", TFMessage).append(_tf(now, "apple", 0.17))
        env.wait_ready(store, deadline=time.monotonic() + 2.0)


def test_body_poses_are_read_from_body_poses_not_tf():
    with MemoryStore() as store:
        store.stream("tf", TFMessage).append(_tf(1.0, "apple", 0.17))
        store.stream("body_poses", TFMessage).append(_tf(1.0, "apple", 0.2))
        assert last_body_transform(store, "apple").translation.z == pytest.approx(0.2)


def test_settle_waits_for_joints_to_stop(monkeypatch: pytest.MonkeyPatch) -> None:
    elapsed = 0.0

    def advance(seconds: float) -> None:
        nonlocal elapsed
        elapsed += seconds

    clock = SimpleNamespace(monotonic=lambda: elapsed, sleep=advance)
    monkeypatch.setattr("dimos.evals.environments.live.time", clock)
    monkeypatch.setattr("dimos.evals.environments.mujoco_sim.time", clock)
    env = environment(at_rest_s=0.0, settle_poll_s=0.25)
    env.settle(1.0)
    with MemoryStore() as store:
        env._recording = store
        env.settle(1.0)
        joints = store.stream("coordinator_joint_state", JointState)
        env.settle(1.0)
        assert elapsed == 0.0
        joints.append(JointState(ts=1.0, name=["j1"], position=[0.0], velocity=[0.5]))
        env.settle(1.0)
        assert elapsed == 1.0

        joints.append(JointState(ts=2.0, name=["j1"], position=[0.0], velocity=[0.0]))
        env.settle(5.0)
        assert elapsed == 1.25


@pytest.fixture
def eager_recording(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> SqliteStore:
    """Reaching a row decodes it, and the row stamped 1000.25 cannot be decoded."""
    decode = JointState.lcm_decode

    def decode_unless_corrupt(raw: bytes) -> JointState:
        state = decode(raw)
        if state.ts == 1000.25:
            raise ValueError("Decode error")
        return state

    monkeypatch.setattr(JointState, "lcm_decode", decode_unless_corrupt)
    recording = SqliteStore(path=tmp_path / "joints.db")
    recording.stream("coordinator_joint_state", JointState, eager_blobs=True)
    return recording


def _settle_elapsed(
    monkeypatch: pytest.MonkeyPatch,
    samples: list[tuple[float, JointState]],
    budget_s: float = 4.25,
    recording: SqliteStore | None = None,
) -> float:
    """Release recorded samples at their arrival times as the evaluator sleeps."""
    elapsed = 0.0
    pending = deque(samples)
    with recording or MemoryStore() as store:
        joints = store.stream("coordinator_joint_state", JointState)

        def advance(seconds: float) -> None:
            nonlocal elapsed
            elapsed += seconds
            while pending and pending[0][0] <= elapsed:
                _, state = pending.popleft()
                joints.append(state, ts=state.ts)

        advance(0.0)
        clock = SimpleNamespace(monotonic=lambda: elapsed, sleep=advance)
        monkeypatch.setattr("dimos.evals.environments.live.time", clock)
        monkeypatch.setattr("dimos.evals.environments.mujoco_sim.time", clock)
        env = environment(at_rest_s=2.0, settle_poll_s=0.5)
        env._recording = store
        env.settle(budget_s)
    return elapsed


@pytest.mark.parametrize(
    ("event_s", "velocity", "expected_s"),
    [
        (1.5, [0.0, 0.1], 4.0),  # on a poll
        (1.75, [0.0, -0.1], 4.0),  # hidden by a quiet row at 2.0
        (0.25, [0.0, 0.1], 2.5),  # the first clean two-second window ends at 2.5
        (1.75, [0.0, 0.02], 2.0),  # exactly at the limit
        (1.75, [], 4.0),
        (1.75, [0.0], 4.0),
        (1.75, [0.0, float("nan")], 4.0),
    ],
)
def test_settle_requires_a_quiet_joint_window(
    monkeypatch: pytest.MonkeyPatch, event_s: float, velocity: list[float], expected_s: float
) -> None:
    samples = []
    for sample_index in range(17):
        elapsed_s = sample_index / 4
        speeds = velocity if elapsed_s == event_s else [0.0, 0.0]
        state = JointState(
            ts=1000 + elapsed_s, name=["a", "b"], position=[0.0, 0.0], velocity=speeds
        )
        samples.append((elapsed_s, state))

    assert _settle_elapsed(monkeypatch, samples) == expected_s


@pytest.mark.parametrize(("rate", "expected_s"), [(0.0, 4.25), (0.5, 4.0), (2.0, 2.0)])
def test_settle_needs_both_elapsed_time_and_new_joint_data(
    monkeypatch: pytest.MonkeyPatch, rate: float, expected_s: float
) -> None:
    # Even a full quiet history before settling cannot satisfy a new dwell.
    samples = [(0.0, JointState(ts=ts, name=["j"], velocity=[0.0])) for ts in (998, 999, 1000)]
    if rate:
        for sample_index in range(1, 9):
            elapsed_s = sample_index / 2
            samples.append(
                (elapsed_s, JointState(ts=1000 + rate * elapsed_s, name=["j"], velocity=[0.0]))
            )

    assert _settle_elapsed(monkeypatch, samples) == expected_s


@pytest.mark.parametrize("velocity", [None, [0.0], [0.0, float("nan")]])
def test_invalid_velocity_cannot_start_joint_rest(
    monkeypatch: pytest.MonkeyPatch, velocity: list[float] | None
) -> None:
    # The incomplete row has left the trailing window when the first good row arrives.
    samples = [(0.0, JointState(ts=999.875, name=["a", "b"], velocity=velocity))]
    for sample_index in range(4, 9):
        elapsed_s = sample_index / 2
        samples.append(
            (elapsed_s, JointState(ts=1000 + elapsed_s, name=["a", "b"], velocity=[0.0, 0.0]))
        )

    assert _settle_elapsed(monkeypatch, samples) == 4.0


@pytest.mark.parametrize(("resume", "expected_s"), [(False, 4.25), (True, 2.5)])
def test_joint_rest_needs_a_fresh_deciding_sample(
    monkeypatch: pytest.MonkeyPatch, resume: bool, expected_s: float
) -> None:
    # The backlog supplies a full quiet window, delivered newest first.
    samples = [(0.0, JointState(ts=998.0, name=["j"], velocity=[0.0]))]
    for sample_index in reversed(range(5)):
        samples.append((1.5, JointState(ts=999.5 + sample_index / 2, name=["j"], velocity=[0.0])))
    if resume:
        samples.append((2.5, JointState(ts=1002.5, name=["j"], velocity=[0.0])))

    assert _settle_elapsed(monkeypatch, samples) == expected_s


@pytest.mark.parametrize(
    ("early", "late", "expected_s"),
    [
        ((2.0,), (), 4.0),  # exactly one dwell between readings
        ((), (), 4.5),  # one row on the first poll after the gap
        ((2.49,), (), 4.5),  # two rows on that same poll
        ((0.49, 2.49), (), 4.5),  # the gap starts just outside the trailing window
        ((0.5, 2.49), (), 2.5),  # a shorter pause preserves the quiet interval
        ((2.25,), (0.25,), 4.5),  # the corrupt row leaves a gap of exactly one dwell
    ],
)
def test_joint_rest_restarts_after_a_full_dwell_without_samples(
    monkeypatch: pytest.MonkeyPatch,
    eager_recording: SqliteStore,
    early: tuple[float, ...],
    late: tuple[float, ...],
    expected_s: float,
) -> None:
    samples = [
        (elapsed_s, JointState(ts=1000 + elapsed_s, name=["j"], velocity=[0.0]))
        for elapsed_s in (0.0, *early, 2.5, 3.0, 3.5, 4.0, 4.5)
    ]
    for stamp_s in late:  # delivered after the 2.5 s poll has found the gap
        samples.append((3.0, JointState(ts=1000 + stamp_s, name=["j"], velocity=[0.0])))
    samples.sort(key=lambda item: item[0])

    assert _settle_elapsed(monkeypatch, samples, 5.25, eager_recording) == expected_s


@pytest.mark.parametrize(
    ("delayed", "expected_s"),
    [
        ([(0.49, [0.0])], 2.5),
        ([(0.49, None)], 4.5),
        ([(0.49, [-0.1])], 4.5),
        ([(0.48, [-0.1]), (0.49, [0.0])], 4.5),
        ([(0.49, [-0.1]), (0.50, [0.0])], 4.5),
    ],
)
def test_joint_rest_checks_the_predecessor_of_a_sparse_window(
    monkeypatch: pytest.MonkeyPatch,
    delayed: list[tuple[float, list[float] | None]],
    expected_s: float,
) -> None:
    # The recording window starts at 0.5 s, but elapsed time still counts from the
    # 0 s poll. After any motion in the burst the first fresh quiet poll is at 2.5 s.
    samples = [(0.0, JointState(ts=1000.0, name=["j"], velocity=[0.0]))]
    for elapsed_s, velocity in delayed:
        samples.append((2.48, JointState(ts=1000 + elapsed_s, name=["j"], velocity=velocity)))
    for elapsed_s in (2.48, 2.49, 2.5, 3.0, 3.5, 4.0, 4.5):
        samples.append((elapsed_s, JointState(ts=1000 + elapsed_s, name=["j"], velocity=[0.0])))

    assert _settle_elapsed(monkeypatch, samples, budget_s=5.25) == expected_s


@pytest.mark.parametrize(
    ("arrival_s", "speeds", "expected_s"),
    [
        (0.499, (-0.12,), 4.25),
        (0.501, (-0.12,), 4.25),
        (0.501, (0.0, -0.12), 4.25),
        (0.501, (0.0,), 2.5),
    ],
)
def test_joint_rest_checks_the_predecessor_across_polls(
    monkeypatch: pytest.MonkeyPatch, arrival_s: float, speeds: tuple[float, ...], expected_s: float
) -> None:
    # The 0.5 s poll sees 0.496 either way. At 2.5 s, 0.486 is the last stamp before
    # the 0.494 cutoff. With no more samples, a spike must exhaust the budget.
    samples = [
        (0.0, JointState(ts=1000.0, name=["j"], velocity=[0.0])),
        (0.496, JointState(ts=1000.496, name=["j"], velocity=[0.0])),
    ]
    for speed in speeds:
        samples.append((arrival_s, JointState(ts=1000.486, name=["j"], velocity=[speed])))
    samples.append((2.494, JointState(ts=1002.494, name=["j"], velocity=[0.0])))

    assert _settle_elapsed(monkeypatch, samples) == expected_s


def test_joint_rest_checks_motion_in_the_deciding_batch(monkeypatch: pytest.MonkeyPatch) -> None:
    samples = [
        (elapsed_s, JointState(ts=1000 + elapsed_s, name=["j"], velocity=[0.0]))
        for elapsed_s in (0.0, 0.5, 1.0, 1.5)
    ]
    # The 2 s poll sees motion followed by two full seconds of recorded quiet.
    samples.append((2.0, JointState(ts=1001.75, name=["j"], velocity=[0.1])))
    for stamp_s in range(2, 9):
        arrival_s = max(2.0, stamp_s / 2)
        samples.append((arrival_s, JointState(ts=1000 + stamp_s, name=["j"], velocity=[0.0])))

    assert _settle_elapsed(monkeypatch, samples) == 4.0


@pytest.mark.parametrize("arrival_s", [0.499, 0.501])
@pytest.mark.parametrize(
    ("stamp_s", "rate"),
    [
        (0.25, 1.0),  # inside the window checked at 2.0 s
        (0.5, 2.0),  # before that window, because the recorded clock runs fast
    ],
)
def test_joint_rest_ignores_when_motion_arrives(
    monkeypatch: pytest.MonkeyPatch, arrival_s: float, stamp_s: float, rate: float
) -> None:
    # The 0.5 s poll sees a newer quiet row either way, so the dwell counts from there.
    samples = [
        (
            sample_index / 4,
            JointState(ts=1000 + rate * sample_index / 4, name=["j"], velocity=[0.0]),
        )
        for sample_index in range(17)
        if sample_index != 1
    ]
    samples.append((arrival_s, JointState(ts=1000 + stamp_s, name=["j"], velocity=[0.1])))
    samples.sort(key=lambda item: item[0])

    assert _settle_elapsed(monkeypatch, samples) == 2.5


def test_joint_rest_reads_back_only_to_a_late_quiet_sample(
    monkeypatch: pytest.MonkeyPatch, eager_recording: SqliteStore
) -> None:
    # At 2.5 s the window starts at 0.4375 s. The late 0.375 s row sustains it.
    samples = [(0.0, JointState(ts=1000.0, name=["j"], velocity=[0.1]))]
    for arrival_s, stamp_s in [(0.25, 0.25), (0.5, 0.5), (0.625, 0.375)]:
        samples.append((arrival_s, JointState(ts=1000 + stamp_s, name=["j"], velocity=[0.0])))
    for elapsed_s in (1.0, 1.5, 2.0, 2.4375, 3.0):
        samples.append((elapsed_s, JointState(ts=1000 + elapsed_s, name=["j"], velocity=[0.0])))

    assert _settle_elapsed(monkeypatch, samples, recording=eager_recording) == 2.5


def test_joint_rest_skips_the_predecessor_when_its_query_exhausts_the_budget(
    monkeypatch: pytest.MonkeyPatch, eager_recording: SqliteStore
) -> None:
    before = Stream.before

    def slow_before(stream: Stream[JointState], ts: float) -> Stream[JointState]:
        mujoco_sim.time.sleep(0.125)
        return before(stream, ts)

    monkeypatch.setattr(Stream, "before", slow_before)
    # At 2.5 s the window starts at 0.375 s, so only the corrupt 0.25 s row could sustain it.
    samples = [
        (elapsed_s, JointState(ts=1000 + elapsed_s, name=["j"], velocity=[0.0]))
        for elapsed_s in (0.0, 0.25, 0.5, 1.0, 1.5, 2.375)
    ]

    with patch.object(Stream, "count", autospec=True, side_effect=Stream.count) as count:
        assert _settle_elapsed(monkeypatch, samples, 2.625, eager_recording) == 2.625
        count.assert_not_called()


def test_joint_rest_skips_window_when_latest_read_exhausts_budget(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    elapsed = 0.0

    def advance(seconds: float) -> None:
        nonlocal elapsed
        elapsed += seconds

    clock = SimpleNamespace(monotonic=lambda: elapsed, sleep=advance)
    monkeypatch.setattr("dimos.evals.environments.mujoco_sim.time", clock)
    env = environment(settle_poll_s=0.5)
    with MemoryStore() as store:
        env._recording = store
        joints = store.stream("coordinator_joint_state", JointState)

        def timed_last() -> Observation[JointState]:
            advance(0.125)
            ts = 1000 + elapsed

            def load() -> JointState:
                assert elapsed < 0.75
                return JointState(ts=ts, name=["j"], velocity=[0.0])

            return Observation(ts=ts, _loader=load)

        monkeypatch.setattr(joints, "last", timed_last)
        with patch.object(joints, "time_range") as window:
            env.settle(0.75)  # two reads and one sleep
            assert elapsed == 0.75
            window.assert_not_called()


def test_joint_rest_stops_decoding_when_the_scan_exhausts_the_budget(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    elapsed = 0.0
    interior_decodes = 0
    decode = JointState.lcm_decode

    def timed_decode(raw: bytes) -> JointState:
        nonlocal interior_decodes
        state = decode(raw)
        if 1000 < state.ts < 1002:
            interior_decodes += 1
        return state

    with SqliteStore(path=tmp_path / "joints.db") as store:
        # With eager blobs, even requesting the next row incurs a decode.
        joints = store.stream("coordinator_joint_state", JointState, eager_blobs=True)
        joints.append(JointState(ts=1000, name=["j"], velocity=[0.0]), ts=1000)

        def advance(seconds: float) -> None:
            nonlocal elapsed
            elapsed += seconds
            for sample_index in range(1, 17):
                stamp = 1000 + sample_index / 8
                joints.append(JointState(ts=stamp, name=["j"], velocity=[0.0]), ts=stamp)

        monkeypatch.setattr(JointState, "lcm_decode", timed_decode)
        clock = SimpleNamespace(
            monotonic=lambda: elapsed + interior_decodes / 256,
            sleep=advance,
        )
        monkeypatch.setattr("dimos.evals.environments.mujoco_sim.time", clock)
        env = environment(settle_poll_s=2.0)
        env._recording = store
        env.settle(2.0 + 8 / 256)
        assert interior_decodes == 8
        assert clock.monotonic() == 2.0 + 8 / 256


@pytest.mark.filterwarnings("error::pytest.PytestUnraisableExceptionWarning")
@pytest.mark.parametrize("split_eager", [False, True], ids=["default", "split-eager"])
def test_joint_rest_releases_scan_cursor_on_decode_error(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, split_eager: bool
) -> None:
    db_path = tmp_path / "joints.db"
    blob_path = tmp_path / "blobs.db" if split_eager else db_path
    elapsed = 0.0
    with (
        SqliteStore(path=db_path, page_size=1) as writer,
        closing(sqlite3.connect(db_path, timeout=0)) as control,
    ):
        joints = writer.stream(
            "coordinator_joint_state",
            JointState,
            eager_blobs=split_eager,
            blob_store=SqliteBlobStore(path=str(blob_path)) if split_eager else None,
        )
        joints.append(JointState(ts=1000.0, name=["j"], velocity=[0.0]), ts=1000.0)
        # Read the schema so control opens the recording's WAL before the checkpoint.
        control.execute("SELECT count(*) FROM sqlite_schema").fetchone()
        assert control.execute("PRAGMA journal_mode").fetchone() == ("wal",)

        def advance(seconds: float) -> None:
            nonlocal elapsed
            elapsed += seconds
            rows = [
                joints.append(JointState(ts=stamp, name=["j"], velocity=[0.0]), ts=stamp)
                for stamp in (1000.5, 1001.5, 1002.0)
            ]
            with closing(sqlite3.connect(blob_path)) as blobs, blobs:
                blobs.execute(
                    "UPDATE coordinator_joint_state_blob SET data = ? WHERE id = ?",
                    (b"bad-lcm", rows[1].id),
                )

        clock = SimpleNamespace(monotonic=lambda: elapsed, sleep=advance)
        monkeypatch.setattr("dimos.evals.environments.mujoco_sim.time", clock)
        with SqliteStore(path=db_path, read_only=True) as reader:
            env = environment(settle_poll_s=2.0)
            env._recording = reader
            env._resources.callback(reader.stop)
            checkpoint_during_unwind: tuple[int, int, int] | None = None
            with pytest.raises(ValueError, match="Decode error") as exc_info:
                try:
                    env.settle(4.25)
                finally:
                    checkpoint_during_unwind = control.execute(
                        "PRAGMA wal_checkpoint(TRUNCATE)"
                    ).fetchone()
                    env.stop()
            del exc_info
            gc.collect()
            assert checkpoint_during_unwind == (0, 0, 0)


def test_launch_and_cleanup(tmp_path, mocker):
    proc = mocker.patch("dimos.evals.environments.live.DimosCliCall").return_value
    mocker.patch(
        "dimos.evals.environments.live.launched_run",
        return_value=SimpleNamespace(mcp_url="http://x/mcp"),
    )
    mocker.patch("dimos.evals.environments.live.wait_connectable")
    proc.extra_env = {}
    proc.global_args = []
    mocker.patch(
        "dimos.evals.environments.live.McpAdapter"
    ).return_value.wait_for_ready.return_value = True
    store = mocker.Mock()
    env = environment(tracked_bodies=("apple",), disable=("rerun-bridge-module",))
    mocker.patch.object(env, "_wait_recording", return_value=(tmp_path / "memory.db", store))
    ready = mocker.patch.object(env, "wait_ready")
    try:
        result = env.start(("speak-skill",))
        assert proc.simulator == "mujoco"
        assert proc.global_args[0] == "--record-topics" and proc.global_args[-1] == "--record"
        assert proc.demo_args == [
            "run",
            "xarm-perception-sim",
            "mcp-server",
            "speak-skill",
            "--disable",
            "rerun-bridge-module",
        ]
        assert "MUJOCOSIMMODULE__HEADLESS" in proc.extra_env
        ready.assert_called_once()
        assert set(result.artifacts) == {"recording"}
    finally:
        env.stop()
    proc.stop.assert_called_once()
    store.stop.assert_called_once()


def test_launch_without_mcp_waits_for_the_coordinator(tmp_path, mocker):
    proc = mocker.patch("dimos.evals.environments.live.DimosCliCall").return_value
    proc.extra_env = {}
    proc.global_args = []
    mocker.patch(
        "dimos.evals.environments.live.launched_run", return_value=SimpleNamespace(mcp_url=None)
    )
    connectable = mocker.patch("dimos.evals.environments.live.wait_connectable")
    mcp = mocker.patch("dimos.evals.environments.live.McpAdapter")
    store = mocker.Mock()
    env = MujocoEnvironment(blueprint=["xarm-perception-sim"])
    mocker.patch.object(env, "_wait_recording", return_value=(tmp_path / "memory.db", store))
    mocker.patch.object(env, "wait_ready")
    try:
        result = env.start(())
        connectable.assert_called_once()
        mcp.assert_not_called()
        assert result.mcp_url == ""
        assert result.python_guide == PYTHON_API_GUIDE
    finally:
        env.stop()
