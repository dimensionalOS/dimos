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

"""Benchmark pub/sub pieces: odom recorder, odom-based completion, the flat
per-run recording round-trip, and an end-to-end in-process loop (RPP follower
driven against the FOPDT sim plant -> benchmark records odom -> completion fires
-> recording -> offline scoring)."""

from __future__ import annotations

from dataclasses import MISSING, asdict
from itertools import count
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
from pytest_mock import MockerFixture

from dimos.control.benchmarking.benchmark import (
    BATTERIES,
    Benchmarker,
    CompletionMonitor,
    OdomRecorder,
    RunRecording,
    path_set,
    shift_path_to_start_at_pose,
)
from dimos.control.benchmarking.paths import circle, straight_line, straight_rotate
from dimos.control.benchmarking.plant import (
    FopdtChannelParams,
    TwistBasePlantParams,
    TwistBasePlantSim,
)
from dimos.control.benchmarking.score import load_recordings, score_dir, score_recordings
from dimos.control.benchmarking.scoring import ExecutedTrajectory, TrajectoryTick, score_run
from dimos.control.benchmarking.tuning import OperatingPoint, TuningConfig, invert_tolerance
from dimos.control.task import CoordinatorState, JointStateSnapshot
from dimos.control.tasks.rpp_path_follower_task.rpp_path_follower_task import (
    DEFAULT_ARTIFACT_PATH,
    create_task,
)
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry

_JOINTS = ["go2/vx", "go2/vy", "go2/wz"]


def _pose(x=0.0, y=0.0, yaw=0.0) -> PoseStamped:
    return PoseStamped(
        position=Vector3(x, y, 0.0), orientation=Quaternion.from_euler(Vector3(0.0, 0.0, yaw))
    )


# Recording round-trip


def test_recording_round_trip(tmp_path):
    ref = straight_line(length=2.0)
    rec = RunRecording.from_path(
        robot="go2",
        path_name="straight_line",
        speed=0.5,
        reference=ref,
        goal_tolerance=0.25,
        velocity_threshold=0.05,
        timeout=60.0,
    )
    rec.arrived = True
    rec.reason = "goal+stop"
    rec.ticks = [[i * 0.1, i * 0.1, 0.0, 0.0, 0.5, 0.0, 0.0] for i in range(20)]
    out = tmp_path / "run.json"
    rec.to_json(out)

    back = RunRecording.from_json(out)
    assert back.robot == "go2"
    assert back.path == "straight_line"
    assert back.speed == 0.5
    assert back.arrived is True
    assert back.reason == "goal+stop"
    assert len(back.ticks) == 20
    # reference rebuilds into a Path matching the original pose count
    assert len(back.reference_path().poses) == len(ref.poses)


def _write_recording(path, *, name, ticks):
    rec = RunRecording.from_path(
        robot="go2",
        path_name=name,
        speed=0.5,
        reference=straight_line(length=2.0),
        goal_tolerance=0.25,
        velocity_threshold=0.05,
        timeout=60.0,
    )
    rec.arrived = True
    rec.reason = "goal+stop"
    rec.ticks = ticks
    rec.to_json(path)


def test_malformed_recording_is_skipped_not_fatal(tmp_path):
    """A stale-schema/partial recording (tick row not 7 values) must not abort
    the whole directory — the good runs still score."""
    _write_recording(
        tmp_path / "go2_good_v0.50_000.json",
        name="straight_line",
        ticks=[[i * 0.1, i * 0.1, 0.0, 0.0, 0.5, 0.0, 0.0] for i in range(20)],
    )
    # Malformed: 4-value tick rows (missing the three cmd columns).
    _write_recording(
        tmp_path / "go2_bad_v0.50_001.json",
        name="straight_line",
        ticks=[[i * 0.1, i * 0.1, 0.0, 0.0] for i in range(20)],
    )
    opm = score_dir(tmp_path, tolerances_cm=[10], plots=False)
    assert len(opm.points) == 1


def test_recommended_speed_must_pass_on_every_path() -> None:
    points = [
        OperatingPoint("line", 0.3, 0.08, 0.0, True),
        OperatingPoint("line", 0.5, 0.0, 0.0, False),
        OperatingPoint("line", 0.7, 0.0, 0.0, True),
        OperatingPoint("bend", 0.3, 0.0, 0.0, True),
        OperatingPoint("bend", 0.5, 0.0, 0.0, True),
    ]
    strict, loose = invert_tolerance(points, [5, 10])
    assert strict.max_speed is None
    assert (loose.max_speed, loose.binding_path) == (0.3, "line")


def _recording(
    path_name: str,
    speed: float,
    *,
    arrived: bool = True,
    reason: str = "goal+stop",
    y_offset: float = 0.0,
) -> RunRecording:
    rec = RunRecording.from_path(
        robot="go2",
        path_name=path_name,
        speed=speed,
        reference=straight_line(length=2.0),
        goal_tolerance=0.25,
        velocity_threshold=0.05,
        timeout=60.0,
    )
    rec.arrived = arrived
    rec.reason = reason
    rec.ticks = [
        [tick_index * 0.1, tick_index * 0.1, y_offset, 0.0, speed, 0.0, 0.0]
        for tick_index in range(20)
    ]
    return rec


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize(
    ("reason", "bad_tick", "expected"),
    [
        ("timeout", None, (0.3, "straight_line")),
        ("timeout", 0, (0.3, "straight_line")),
        ("timeout", -1, (0.3, "straight_line")),
        ("operator_stopped", -1, (0.5, "bend")),
        ("goal+stop", -1, (None, None)),
    ],
)
def test_failed_repeat(
    reverse: bool,
    reason: str,
    bad_tick: int | None,
    expected: tuple[float | None, str | None],
) -> None:
    repeat = _recording("straight_line", 0.5, arrived=reason == "goal+stop", reason=reason)
    repeat.ticks[-2][1] = 0.125  # segment 2, before losing localization
    if bad_tick is not None:
        repeat.ticks[bad_tick][1] = math.nan
    recs = [
        _recording("straight_line", 0.5),
        repeat,
        _recording("bend", 0.5),
        _recording("straight_line", 0.3),
        _recording("bend", 0.3),
    ]
    if reverse:
        recs.reverse()

    opm, runs = score_recordings(recs, tolerances_cm=[10])
    (row,) = opm.tolerance_inversion
    assert (row.max_speed, row.binding_path) == expected
    timed_out = reason == "timeout"
    assert [(point.path, point.speed) for point in opm.points if not point.arrived] == (
        [("straight_line", 0.5)] if timed_out else []
    )
    assert all(math.isfinite(point.cte_rms) for point in opm.points)
    assert [run["reason"] for run in runs if not run["arrived"]] == (
        ["timeout"] if timed_out else []
    )


@pytest.mark.parametrize("reverse", [False, True])
def test_score_dir_logs_exact_speed(tmp_path: Path, mocker: MockerFixture, reverse: bool) -> None:
    recordings = [
        _recording(path, speed) for path in ("straight_line", "bend") for speed in (0.375, 0.38)
    ]
    failed = _recording("straight_line", 0.38, arrived=False, reason="timeout")
    recordings.append(failed)
    if reverse:
        recordings.reverse()
    for index, recording in enumerate(recordings):
        recording.to_json(tmp_path / f"{index}.json")
    log = mocker.patch("dimos.control.benchmarking.score.logger.info")

    score_dir(tmp_path, tolerances_cm=[10], plots=False)
    saved = json.loads((tmp_path / "go2_benchmark_scores.json").read_text())
    (row,) = saved["tolerance_inversion"]
    assert row["max_speed"] == 0.375
    (recommendation,) = [call.args[0] for call in log.call_args_list if "run at " in call.args[0]]
    assert f"run at {row['max_speed']} m/s" in recommendation
    assert f"run at {failed.speed} m/s" not in recommendation


@pytest.mark.parametrize("ticks", [[], [[0.0, math.nan, 0.0, 0.0, 0.5, 0.0, 0.0]]])
def test_unmeasurable_timeout_cannot_remove_a_required_path(
    tmp_path: Path, ticks: list[list[float]]
) -> None:
    _recording("bend", 0.5).to_json(tmp_path / "good.json")
    failed = _recording("straight_line", 0.5, arrived=False, reason="timeout")
    failed.ticks = ticks
    failed.to_json(tmp_path / "failed.json")
    (row,) = score_dir(tmp_path, tolerances_cm=[10], plots=False).tolerance_inversion
    assert (row.max_speed, row.binding_path) == (None, None)


def test_invalid_position_cannot_turn_into_a_pass(tmp_path: Path, mocker) -> None:
    invalid = asdict(_recording("straight_line", 0.5))
    invalid["ticks"][-1][1] = None
    (tmp_path / "invalid.json").write_text(json.dumps(invalid))
    _recording("straight_line", 0.5, y_offset=0.04).to_json(tmp_path / "valid.json")
    log = mocker.patch("dimos.control.benchmarking.score.logger.info")

    score_dir(tmp_path, tolerances_cm=[10], plots=False)
    data = json.loads((tmp_path / "go2_benchmark_scores.json").read_text())
    (row,) = data["tolerance_inversion"]
    assert (row["max_speed"], row["binding_path"]) == (None, None)
    (point,) = data["points"]
    assert point["cte_max"] == pytest.approx(0.04)
    log.assert_any_call("  tolerance 10 cm: insufficient trial data to recommend a speed")


@pytest.mark.parametrize("reverse", [False, True])
def test_repeat_must_meet_each_tolerance(reverse: bool) -> None:
    recs = [
        _recording("straight_line", 0.5),
        _recording("straight_line", 0.5, y_offset=0.15),
        _recording("bend", 0.5),
    ]
    if reverse:
        recs.reverse()
    opm, _ = score_recordings(recs, tolerances_cm=[10, 20])
    strict, loose = opm.tolerance_inversion
    assert (strict.max_speed, strict.binding_path) == (None, None)
    assert (loose.max_speed, loose.binding_path) == (0.5, "bend")


def test_operator_stopped_run_is_excluded_from_scores(tmp_path, mocker):
    for reason, speed in (("goal+stop", 0.5), ("timeout", 0.7), ("operator_stopped", 0.3)):
        rec = _recording("straight_line", speed, arrived=reason == "goal+stop", reason=reason)
        data = asdict(rec)
        if reason == "operator_stopped":
            del data["reference"], data["ticks"]
        elif reason == "timeout":
            del data["schema"]
        (tmp_path / f"{reason}.json").write_text(json.dumps(data))

    log = mocker.patch("dimos.control.benchmarking.score.logger.info")
    saved = score_dir(tmp_path, tolerances_cm=[10], plots=False)
    log.assert_any_call(f"scored 2 run(s) -> {tmp_path / 'go2_benchmark_scores.json'}")

    # Reload the trials alongside the scorer's own JSON.
    recs = load_recordings(tmp_path)
    assert [rec.reason for rec in recs] == ["goal+stop", "operator_stopped", "timeout"]
    opm, runs = score_recordings(recs, tolerances_cm=[10])
    assert opm == saved
    assert [(point.speed, point.arrived) for point in opm.points] == [(0.5, True), (0.7, False)]
    assert [run["reason"] for run in runs] == ["goal+stop", "timeout"]
    assert opm.speeds == [0.5, 0.7]
    (row,) = opm.tolerance_inversion
    assert (row.max_speed, row.binding_path) == (0.5, "straight_line")


@pytest.fixture(params=["stream", "auto"])
def benchmark(mocker, request):
    bench = Benchmarker(speed_settle_s=0.0, gate_source=request.param)
    callbacks = {}
    for name, port in bench.inputs.items():
        mocker.patch.object(
            port,
            "subscribe",
            side_effect=lambda cb, name=name: (callbacks.update({name: cb}), mocker.Mock())[1],
        )
    mocker.patch.object(bench, "_run")
    mocker.patch.object(bench.speed, "publish")
    mocker.patch.object(bench.path, "publish")
    clock = mocker.patch("dimos.control.benchmarking.benchmark.time", autospec=True)
    clock.perf_counter.side_effect = count(step=0.05)
    bench.start()
    callbacks["odom"](_pose())
    yield bench, callbacks, clock
    bench.stop()


@pytest.mark.parametrize("operator_speed", [0.0, 0.3])
def test_operator_override_ends_run_without_waiting_for_timeout(benchmark, mocker, operator_speed):
    bench, callbacks, clock = benchmark
    mocker.patch.object(
        bench.path,
        "publish",
        side_effect=lambda path: callbacks["twist_command"](
            Twist(linear=Vector3(operator_speed, 0.0, 0.0))
        ),
    )

    rec = bench._run_one("go2", "straight_line", straight_line(), 0.5)

    assert (rec.arrived, rec.reason) == (False, "operator_stopped")
    # Only the pre-path speed-settling sleep, no polling until the run timeout.
    clock.sleep.assert_called_once_with(0.0)


def test_previous_operator_override_and_controller_stop_do_not_interrupt_new_run(benchmark, mocker):
    bench, callbacks, _ = benchmark
    callbacks["twist_command"](Twist())
    mocker.patch.object(
        bench.path, "publish", side_effect=lambda path: callbacks["cmd_vel"](Twist())
    )

    rec = bench._run_one("go2", "straight_line", straight_line(), 0.5)

    assert (rec.arrived, rec.reason) == (False, "timeout")


def test_operator_stop_during_speed_settling_cancels_run_before_path(benchmark):
    bench, callbacks, clock = benchmark

    def stop_during_settle(delay):
        callbacks["twist_command"](Twist())
        clock.sleep.side_effect = None

    clock.sleep.side_effect = stop_during_settle

    rec = bench._run_one("go2", "straight_line", straight_line(), 0.5)

    assert (rec.arrived, rec.reason) == (False, "operator_stopped")
    bench.path.publish.assert_not_called()


@pytest.mark.parametrize(
    ("field", "value", "expected"),
    [
        pytest.param("speed", "fast", (0.5, "straight_line"), id="string_speed"),
        pytest.param("speed", math.inf, (0.5, "straight_line"), id="inf_speed"),
        pytest.param("reference", [], (None, None), id="empty_reference"),
        pytest.param("ticks", [], (None, None), id="empty_ticks"),
        pytest.param("reference", MISSING, (None, None), id="omitted_reference"),
        pytest.param("ticks", MISSING, (None, None), id="omitted_ticks"),
        pytest.param("timeout", MISSING, (0.5, "straight_line"), id="missing_required_metadata"),
    ],
)
def test_unscoreable_recording_is_skipped(tmp_path, field, value, expected):
    """An empty repeat at a known speed withholds the recommendation."""
    _recording("straight_line", 0.5, y_offset=0.04).to_json(tmp_path / "good.json")
    bad = asdict(_recording("straight_line", 0.5))
    if value is MISSING:
        del bad[field]
    else:
        bad[field] = value
    (tmp_path / "bad.json").write_text(json.dumps(bad))

    score_dir(tmp_path, tolerances_cm=[10], plots=False)
    saved = json.loads((tmp_path / "go2_benchmark_scores.json").read_text())
    (point,) = saved["points"]
    assert point["cte_max"] == pytest.approx(0.04)
    (row,) = saved["tolerance_inversion"]
    assert (row["max_speed"], row["binding_path"]) == expected


@pytest.mark.parametrize("missing_reason", ["goal+stop", "timeout"])
def test_empty_repeat_withholds_slower_speed_after_timeout(
    tmp_path: Path, missing_reason: str
) -> None:
    _recording("straight_line", 0.3).to_json(tmp_path / "slow.json")
    _recording("straight_line", 0.5).to_json(tmp_path / "fast.json")
    failed = _recording("straight_line", 0.5, arrived=False, reason="timeout")
    failed.to_json(tmp_path / "timeout.json")
    if missing_reason == "timeout":
        missing = asdict(failed)
        del missing["reference"], missing["ticks"], missing["schema"]
        (tmp_path / "empty.json").write_text(json.dumps(missing))
    else:
        repeat = _recording("straight_line", 0.5)
        repeat.ticks = []
        repeat.to_json(tmp_path / "empty.json")

    opm = score_dir(tmp_path, tolerances_cm=[10], plots=False)
    assert sorted((point.speed, point.arrived) for point in opm.points) == [
        (0.3, True),
        (0.5, False),
        (0.5, True),
    ]
    (row,) = opm.tolerance_inversion
    assert (row.max_speed, row.binding_path) == (None, None)


def test_path_set_is_the_full_battery():
    names = set(path_set())
    assert names == {
        "straight_line",
        "single_corner",
        "smooth_corner",
        "square",
        "rounded_square",
        "circle",
    }


def test_battery_registry_selects_fullpose_paths():
    assert set(BATTERIES) == {"hardware", "fullpose", "all"}
    fullpose = BATTERIES["fullpose"]()
    assert set(fullpose) == {
        "straight_rotate_90",
        "strafe_left_2m",
        "circle_offset_45",
        "square_crab",
    }
    # The point of the battery: commanded yaw decoupled from the tangent.
    strafe = fullpose["strafe_left_2m"]
    assert all(abs(p.orientation.euler[2]) < 1e-9 for p in strafe.poses)
    assert strafe.poses[-1].position.y > 1.0  # travel is +y while yaw is 0
    # square_crab: square geometry, one held heading through all corners.
    crab = fullpose["square_crab"]
    assert all(abs(p.orientation.euler[2]) < 1e-9 for p in crab.poses)
    assert max(p.position.y for p in crab.poses) > 1.0
    # "all" = tangent-heading battery + full-pose battery.
    assert set(BATTERIES["all"]()) == set(path_set()) | set(fullpose)


@pytest.mark.parametrize("start", [_pose(), _pose(0.01, 0.01, 0.2)])
def test_square_scores_the_arrival_heading_at_the_shared_endpoint(start: PoseStamped) -> None:
    path = shift_path_to_start_at_pose(path_set()["square"], start)
    executed = ExecutedTrajectory(
        ticks=[
            TrajectoryTick(tick_index * 0.1, pose, Twist(), Twist())
            for tick_index, pose in enumerate(path.poses)
        ]
    )
    assert score_run(path, executed).heading_err_max == pytest.approx(0.0)
    executed.ticks[-1].pose = path.poses[0]
    assert score_run(path, executed).heading_err_max == pytest.approx(math.pi / 2)


def test_anchor_shifts_path_to_pose():
    ref = straight_line(length=2.0)
    anchored = shift_path_to_start_at_pose(ref, _pose(5.0, 3.0, 0.0))
    p0 = anchored.poses[0].position
    assert p0.x == 5.0 and p0.y == 3.0


# Odom recorder


def test_odom_recorder_differentiates_forward_velocity():
    rec = OdomRecorder(alpha=1.0)  # no smoothing -> exact diff
    rec.on_odom(_pose(0.0, 0.0, 0.0), now=0.0)
    rec.on_odom(_pose(0.1, 0.0, 0.0), now=0.1)  # 1 m/s forward
    lin, ang = rec.body_speed()
    assert lin == pytest.approx(1.0, abs=1e-6)
    assert ang == pytest.approx(0.0, abs=1e-6)
    assert len(rec.snapshot()) == 2


def test_odom_recorder_reset_clears_ticks():
    rec = OdomRecorder()
    rec.on_odom(_pose(0.0), now=0.0)
    rec.on_odom(_pose(0.1), now=0.1)
    assert rec.snapshot()
    rec.reset()
    assert rec.snapshot() == []
    assert rec.latest_pose() is not None  # latest pose is retained for warm-up


# Completion monitor (odom-only)


def _monitor(ref, dwell_s=0.3):
    return CompletionMonitor(
        ref,
        goal_tolerance=0.25,
        velocity_threshold=0.05,
        angular_threshold=0.1,
        dwell_s=dwell_s,
    )


def test_completion_fires_on_goal_and_stop():
    ref = straight_line(length=2.0)
    mon = _monitor(ref)
    t = 0.0
    done = False
    # drive to the goal (moving)
    for i in range(40):
        x = min(2.0, i * 0.1)
        done = mon.update(x, 0.0, 1.0, 0.0, t)  # moving -> not done
        t += 0.1
    assert not done
    # sit at goal, stopped, for the dwell
    for _ in range(10):
        done = mon.update(2.0, 0.0, 0.0, 0.0, t)
        t += 0.1
        if done:
            break
    assert done


def test_completion_does_not_fire_prematurely_on_closed_path():
    """A closed path (circle: goal == start) must not trip arrival at the start
    just because the robot is near the last pose and momentarily slow."""
    ref = circle(radius=1.0)
    mon = _monitor(ref)
    # robot sits at the start (== goal) and is stopped, but hasn't covered the
    # path yet -> not complete.
    done = False
    for i in range(10):
        done = mon.update(ref.poses[0].position.x, ref.poses[0].position.y, 0.0, 0.0, i * 0.1)
    assert not done


def test_completion_never_fires_when_robot_never_reaches_goal():
    ref = straight_line(length=2.0)
    mon = _monitor(ref)
    done = False
    for i in range(60):  # robot stuck at start, stopped
        done = mon.update(0.0, 0.0, 0.0, 0.0, i * 0.1)
    assert not done  # never covered the path -> would hit the per-run timeout


# End-to-end: RPP follower vs sim plant -> benchmark record -> score


def _state(task, x, y, yaw, t):
    task.on_odometry(
        Odometry(
            ts=t + 1.0, pose=Pose(Vector3(x, y, 0.0), Quaternion.from_euler(Vector3(0.0, 0.0, yaw)))
        ),
        t,
    )
    return CoordinatorState(
        joints=JointStateSnapshot(
            joint_velocities={_JOINTS[0]: 0.0, _JOINTS[1]: 0.0, _JOINTS[2]: 0.0},
        ),
        t_now=t,
        dt=0.1,
    )


def test_end_to_end_controller_benchmark_scoring(tmp_path):
    """Prove the full decoupled chain in-process against the in-repo FOPDT sim:
    the benchmark publishes a path+speed (here driven directly), the RPP follower
    tracks it against TwistBasePlantSim, the benchmark records the executed odom,
    odom-based completion fires, a run is written, and the offline scorer emits
    metrics."""
    art = TuningConfig.from_json(DEFAULT_ARTIFACT_PATH)
    task = create_task(
        SimpleNamespace(
            name="rpp_follower", joint_names=_JOINTS, priority=10, params={"speed": 0.5}
        ),
    )
    plant = TwistBasePlantSim(
        TwistBasePlantParams(
            vx=FopdtChannelParams(art.plant.vx.K, art.plant.vx.tau, art.plant.vx.L),
            vy=FopdtChannelParams(art.plant.vy.K, art.plant.vy.tau, art.plant.vy.L),
            wz=FopdtChannelParams(art.plant.wz.K, art.plant.wz.tau, art.plant.wz.L),
        )
    )
    plant.reset(0.0, 0.0, 0.0, 0.1)

    # Benchmark anchors the path to the robot's first odom (here the origin).
    ref = shift_path_to_start_at_pose(straight_line(length=2.0), _pose(plant.x, plant.y, plant.yaw))
    task.start_path(ref, _pose(plant.x, plant.y, plant.yaw))

    recorder = OdomRecorder()
    monitor = _monitor(ref, dwell_s=0.3)
    done = False
    for k in range(800):
        out = task.compute(_state(task, plant.x, plant.y, plant.yaw, t=k * 0.1))
        cvx, cvy, cwz = out.velocities if out is not None else (0.0, 0.0, 0.0)
        # Benchmark records what it sees over the transport: cmd_vel + odom.
        recorder.on_cmd_vel(Twist(linear=Vector3(cvx, cvy, 0.0), angular=Vector3(0.0, 0.0, cwz)))
        recorder.on_odom(_pose(plant.x, plant.y, plant.yaw), now=k * 0.1)
        lin, ang = recorder.body_speed()
        if monitor.update(plant.x, plant.y, lin, ang, k * 0.1):
            done = True
            break
        plant.step(cvx, cvy, cwz, 0.1)
    assert done, "odom-based completion never fired"

    # Write the run, then score it offline.
    rec = RunRecording.from_path(
        robot="go2",
        path_name="straight_line",
        speed=0.5,
        reference=ref,
        goal_tolerance=0.25,
        velocity_threshold=0.05,
        timeout=60.0,
    )
    rec.arrived = True
    rec.reason = "goal+stop"
    rec.ticks = recorder.snapshot()
    rec.to_json(tmp_path / "go2_straight_line_v0.50_000.json")

    opm = score_dir(tmp_path, tolerances_cm=[10, 15], plots=False)
    assert len(opm.points) == 1
    pt = opm.points[0]
    assert pt.arrived
    assert pt.path == "straight_line"
    # tracked a straight line reasonably well
    assert pt.cte_max < 0.3
    assert len(opm.tolerance_inversion) == 2


def test_end_to_end_fullpose_benchmark_scoring(tmp_path):
    """Same decoupled chain, full-pose flavor: the holonomic follower tracks a
    translate-while-rotating path against the FOPDT sim, completion fires from
    odom, and the offline scorer reports heading error against the COMMANDED
    yaw (which the tangent-facing followers could not keep small)."""
    from dimos.control.tasks.holonomic_pose_follower_task.holonomic_pose_follower_task import (
        create_task as create_holonomic_task,
    )

    art = TuningConfig.from_json(DEFAULT_ARTIFACT_PATH)
    task = create_holonomic_task(
        SimpleNamespace(
            name="holonomic_follower", joint_names=_JOINTS, priority=10, params={"speed": 0.5}
        ),
    )
    plant = TwistBasePlantSim(
        TwistBasePlantParams(
            vx=FopdtChannelParams(art.plant.vx.K, art.plant.vx.tau, art.plant.vx.L),
            vy=FopdtChannelParams(art.plant.vy.K, art.plant.vy.tau, art.plant.vy.L),
            wz=FopdtChannelParams(art.plant.wz.K, art.plant.wz.tau, art.plant.wz.L),
        )
    )
    plant.reset(0.0, 0.0, 0.0, 0.1)

    ref = shift_path_to_start_at_pose(
        straight_rotate(length=3.0), _pose(plant.x, plant.y, plant.yaw)
    )
    task.start_path(ref, _pose(plant.x, plant.y, plant.yaw))

    recorder = OdomRecorder()
    monitor = _monitor(ref, dwell_s=0.3)
    done = False
    for k in range(800):
        out = task.compute(_state(task, plant.x, plant.y, plant.yaw, t=k * 0.1))
        cvx, cvy, cwz = out.velocities if out is not None else (0.0, 0.0, 0.0)
        recorder.on_cmd_vel(Twist(linear=Vector3(cvx, cvy, 0.0), angular=Vector3(0.0, 0.0, cwz)))
        recorder.on_odom(_pose(plant.x, plant.y, plant.yaw), now=k * 0.1)
        lin, ang = recorder.body_speed()
        if monitor.update(plant.x, plant.y, lin, ang, k * 0.1):
            done = True
            break
        plant.step(cvx, cvy, cwz, 0.1)
    assert done, "odom-based completion never fired"

    rec = RunRecording.from_path(
        robot="go2",
        path_name="straight_rotate_90",
        speed=0.5,
        reference=ref,
        goal_tolerance=0.25,
        velocity_threshold=0.05,
        timeout=60.0,
    )
    rec.arrived = True
    rec.reason = "goal+stop"
    rec.ticks = recorder.snapshot()
    rec.to_json(tmp_path / "go2_straight_rotate_90_v0.50_000.json")

    opm = score_dir(tmp_path, tolerances_cm=[10, 15], plots=False)
    pt = opm.points[0]
    assert pt.arrived
    assert pt.cte_max < 0.3
    # Pose tracking is what gets measured: heading error vs the commanded yaw
    # stays small even though the commanded yaw diverges 90deg from the tangent.
    assert pt.heading_err_rms < 0.15
