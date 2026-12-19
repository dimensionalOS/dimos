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


"""Exercise the same G1 control graph and observation contract used by Desktop."""

from collections import deque
from collections.abc import Iterator
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.control.connection_source import ConnectionSource
from dimos.control.tasks.g1_sonic_wbc_task.dex1 import SonicDex1Task, create_task
from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import SonicControlState
from dimos.core.coordination.blueprints import ChoiceResolutionError
from dimos.core.transport import ZenohTransport, pZenohTransport
from dimos.mapping.relocalization.position_icp import PositionFix, PositionICP
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1 import packing_control, packing_skills as runtime
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.manipulation import (
    PoseProgram,
    PoseStage,
    ProgramExecution,
    ReferenceUpdate,
)
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, KeypointPoses
from dimos.robot.unitree.g1.packing import (
    InspectionPose,
    PackingFeedback,
    PackingProgram,
    PivotApproach,
)
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.packing_artifact import resolve_scene_model
from dimos.robot.unitree.g1.packing_control import PackingReference, PickupGuidance
from dimos.robot.unitree.g1.packing_sensors import (
    G1PackingSensors,
    PackingView,
    _imu,
    _joints,
    _register_worktops,
)
from dimos.robot.unitree.g1.packing_skills import (
    G1PackingSkills,
    _capture_time,
    _view_phase,
)
from dimos.robot.unitree.g1.pickup_policy import PickupRequest, PickupResponse
from dimos.robot.unitree.g1.pickup_worker import PickupWorker
from dimos.robot.unitree.g1.root_pose import ImuHistory
from dimos.robot.unitree.g1.survey_tracking import SurveyOdometry
from dimos.robot.unitree.g1.test_packing import (
    DELIVER,
    LOAD,
    POLICY,
    RECOVER,
    SITE,
    motor,
    observed,
    standing,
    worktops,
)
from dimos.robot.unitree.g1.test_pickup_worker import _MemoryRPC
from dimos.robot.unitree.g1.tote_walk import PlantedFeet
from dimos.robot.unitree.g1.whole_body_coordinator import (
    G1Dex1MotorCoordinator,
    G1Dex1MotorCoordinatorConfig,
)
from dimos.sim2 import clock as sim_time
from dimos.sim2.clock import SensorClock
from dimos.sim2.description import scene_revision
from dimos.sim2.scene import scene_usd
from dimos.simulation.scenes.surveyed_room import SurveyedRoomConfig

CHOICES = {"backend": "mujoco", "scene": "packing", "policy": "sonic"}
CONTROL = "main/ControlCoordinator"
SENSORS = "main/g1packingsensors"
SKILLS = "main/g1packingskills"
PICKUP = "main/pickupworker"


@pytest.mark.parametrize("recording", ["off", "on"])
def test_surveyed_packing_uses_measured_inputs_and_one_policy_owner(recording: str) -> None:
    bp = unitree_g1_sonic_wbc.solidify(choices={**CHOICES, "recording": recording})
    atoms = {atom.name: atom for atom in bp.blueprints}
    remap = bp.remapping_map
    assert atoms[CONTROL].module is G1Dex1MotorCoordinator
    assert atoms[SKILLS].module is G1PackingSkills
    assert atoms[PICKUP].module is PickupWorker
    assert atoms[PICKUP].module.dedicated_worker
    ports = {name: {s.name: s for s in atom.streams} for name, atom in atoms.items()}
    for source, sink, port, payload in (
        (CONTROL, SKILLS, "body_state", BodyState),
        (SKILLS, CONTROL, "body_target", BodyTarget),
        (SKILLS, PICKUP, "pickup_request", PickupRequest),
        (PICKUP, SKILLS, "pickup_response", PickupResponse),
    ):
        assert ports[source][port].direction == "out"
        assert ports[sink][port].direction == "in"
        assert ports[source][port].type is ports[sink][port].type is payload
        assert remap.get((source, port), port) == remap.get((sink, port), port)
    assert {
        "packing_capture",
        "packing_view",
        "left_motor_state",
        "right_motor_state",
        "depth_image",
        "pickup_request",
        "pickup_response",
    }.isdisjoint(ports[CONTROL])
    assert "depth_image" not in ports[SKILLS]
    assert atoms[SENSORS].module is G1PackingSensors
    assert "main/contextualskills" in atoms
    assert "main/humanoidwebxrteleopmodule" in atoms
    assert "main/workspacelocalizer" not in atoms
    assert "main/pointlio" not in atoms
    (task,) = atoms[CONTROL].kwargs["tasks"]
    assert task.type == "g1_sonic_wbc_dex1"
    assert not task.params["auto_arm"]
    assert task.name == "sonic" and task.params["simulation"]
    assert task.params["webxr_enabled"] and "variant" not in task.params
    assert atoms[CONTROL].kwargs["feedback_clock"] == "g1"
    assert atoms[CONTROL].kwargs["feedback_decimation"] == 10
    assert atoms[CONTROL].kwargs["tick_rate"] == 50
    assert atoms["main/lidar/livoxsim"].kwargs["rate_hz"] == 25
    assert remap["main/g1dex1bodysim", "odom"] == "main/comparison_odom"
    assert remap.get((SENSORS, "odom"), "odom") == remap[CONTROL, "g1_odom"] == "odom"
    for port in ("joint_state", "imu"):
        assert remap[SENSORS, port] == remap[CONTROL, "g1_" + port] == f"main/{port}"
    for port in ("packing_view", "packing_capture"):
        assert remap[SENSORS, port] == remap[SKILLS, port] == f"main/{port}"
    for side in ("left", "right"):
        wrist = f"main/{side}_hand/dex1sim"
        assert remap[SKILLS, f"{side}_motor_state"] == remap[wrist, "motor_state"]
        assert remap[CONTROL, f"{side}_dex1_position_command"] == remap[wrist, "position_command"]
    head = "main/camera/simcameramodule"
    assert atoms[head].kwargs["sensor"].depth
    assert len(atoms["main/camerarendermodule"].kwargs["cameras"]) == 3
    for port in ("color_image", "depth_image", "camera_info"):
        assert remap.get((SENSORS, port), port) == remap.get((head, port), port) == port
    assert remap.get((PICKUP, "depth_image"), "depth_image") == "depth_image"
    assert ("main/g1sonicrecorder" in atoms) == (recording == "on")
    if recording == "on":
        assert remap["main/g1sonicrecorder", "workspace_depth"] == "depth_image"


def test_recording_buffers_commands_only_on_the_recorder() -> None:
    bp = unitree_g1_sonic_wbc.solidify(choices={**CHOICES, "recording": "on"})
    recorder = next(a for a in bp.blueprints if a.name == "main/g1sonicrecorder")
    ports = ["motor_command", "policy_command_record"]
    assert recorder.kwargs["inline_streams"] == ports
    transports = {name: tr for (name, _), tr in bp.transport_map.items()}
    for port in ports:
        channel = bp.remapping_map[recorder.name, port]
        assert isinstance(channel, str) and channel == f"main/recording/{port}"
        subscriber = transports[channel]
        active = transports[f"main/{port}"]
        assert isinstance(subscriber, (ZenohTransport, pZenohTransport))
        assert isinstance(active, (ZenohTransport, pZenohTransport))
        assert active.cbor_encode()["queue_capacity"] == 1
        assert subscriber.cbor_encode() == {**active.cbor_encode(), "queue_capacity": 16}
    assert bp.remapping_map[CONTROL, "g1_motor_command"] == "main/motor_command"
    assert bp.remapping_map["main/g1dex1bodysim", "motor_command"] == "main/motor_command"


@pytest.mark.parametrize(
    ("backend", "policy"),
    [
        ("mujoco", "sonic"),
        ("mujoco", "humanoid_gpt"),
        ("mujoco", "holosoma_local"),
        ("mujoco", "holosoma_global_mocap"),
        ("mujoco", "holosoma_global_superodom"),
        ("real", "sonic"),
        ("real", "humanoid_gpt"),
        ("real", "holosoma_global_mocap"),
    ],
)
def test_normal_g1_recording_preserves_control_channels(backend: str, policy: str) -> None:
    bp = unitree_g1_sonic_wbc.solidify(
        choices={"backend": backend, "policy": policy, "recording": "on"}
    )
    recorder = next(a for a in bp.blueprints if a.name.endswith("g1sonicrecorder"))
    assert not recorder.kwargs["inline_streams"]
    transports = {name: tr for (name, _), tr in bp.transport_map.items()}
    for port in ("motor_command", "policy_command_record"):
        channel = bp.remapping_map.get((recorder.name, port), port)
        assert isinstance(channel, str)
        assert channel in {port, f"main/{port}"}
        subscriber = transports[channel]
        assert isinstance(subscriber, (ZenohTransport, pZenohTransport))
        assert subscriber.cbor_encode()["topic"] == f"dimos/g1/{port}"
        assert subscriber.cbor_encode()["queue_capacity"] == 1


@pytest.mark.parametrize(
    "changes",
    [
        {"backend": "real"},
        {"policy": "holosoma_global_mocap"},
        {"localization": "truth"},
        {"locomotion": "sonic"},
    ],
)
def test_no_hardware_or_substitute_policy_for_frozen_episode(changes: dict[str, str]) -> None:
    with pytest.raises(ChoiceResolutionError):
        unitree_g1_sonic_wbc.solidify(choices={**CHOICES, **changes})


def _state(heading: float = 0.0) -> BodyState:
    return BodyState(
        ts=10.0,
        odom=Odometry(ts=10.0, frame_id="workspace", pose=Pose(0, 0, 0.78, 0, 0, 0, 1)),
        encoder_q=np.zeros(29),
        default_q=np.zeros(29),
        planner_yaw_offset=heading,
        openings=(0.58, 0.58),
        blocking_reason=None,
        generation=0,
        cancelled_reason=None,
        previous_q=None,
    )


@pytest.fixture
def skills(tmp_path: Path, mocker: MockerFixture) -> Iterator[G1PackingSkills]:
    selected = tmp_path / "candidate.zip"
    selected.write_bytes(b"selected candidate")
    site = tmp_path / "site.json"
    site.write_text(SITE.model_dump_json())
    mocker.patch.object(
        runtime, "open_packing_candidate", return_value=nullcontext((POLICY, tmp_path))
    )
    instance = G1PackingSkills(
        site_file=site,
        packing_bundle=selected,
        packing_sha256=digest(selected),
        rpc_transport=_MemoryRPC,
    )
    try:
        yield instance
    finally:
        instance.stop()


def test_checks_selection_before_binding_skills(tmp_path: Path) -> None:
    selected = tmp_path / "candidate.zip"
    selected.write_bytes(b"another program")
    site = tmp_path / "site.json"
    site.write_text(SITE.model_dump_json())
    with pytest.raises(ValueError, match="archive differs"):
        G1PackingSkills(
            site_file=site,
            packing_bundle=selected,
            packing_sha256="b" * 64,
            rpc_transport=_MemoryRPC,
        )


def test_home_requires_live_owner_and_estop_always_wins(
    skills: G1PackingSkills,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(packing_control, "time", SimpleNamespace(perf_counter=lambda: 10.01))
    assert skills.get_arm_home_status() == {"state": "idle"}
    assert skills.home_arms()["state"] == "blocked"
    stop = replace(_state(), blocking_reason="Emergency stop")
    skills._reference.observe(stop)
    assert skills.home_arms() == {"state": "blocked", "reason": "Emergency stop"}
    skills._reference.observe(_state())
    assert skills.home_arms()["state"] == "blocked"  # No measured hand state yet.
    skills._feedback.hands(10.0, motor(10.0, "left", 3.34, 0), motor(10.0, "right", 3.34, 0))
    moving = skills.home_arms()
    assert moving["state"] == "moving"
    assert skills.get_arm_home_status() == moving
    skills.cancel_arm_home(moving["id"])
    assert skills.get_arm_home_status()["state"] == "cancelled"
    assert skills.home_arms()["state"] == "moving"
    skills._reference.observe(replace(stop, generation=1, cancelled_reason="Emergency stop"))
    assert skills.get_arm_home_status()["reason"] == "Emergency stop"
    assert skills._reference.step(10.02) is None


def test_repeated_or_previous_pick_decisions_do_not_change_active_command() -> None:
    guidance = PickupGuidance(lambda request: None)
    guidance.reset("pick-1", 0.9)
    first = PickupResponse("pick-1", 1, (0.01, -0.02), 0.4, 0.6)
    guidance.receive(first)
    guidance.receive(replace(first, rate=1.0))
    assert guidance.command.rate == 0.4
    guidance.reset("pick-2", 0.8)
    guidance.receive(replace(first, decision=2))
    assert guidance.decisions == 0
    assert guidance.command.opening == 0.8
    np.testing.assert_array_equal(guidance.command.xy, np.zeros(2))


def test_recompute_clock_offset_without_erasing_real_delay(monkeypatch: pytest.MonkeyPatch) -> None:
    clock = SimpleNamespace(perf_counter=lambda: 100.0, time=lambda: 1000.0)
    monkeypatch.setattr(runtime, "time", clock)
    assert _capture_time(999.99) == pytest.approx(99.99)
    clock.time = lambda: 1000.003
    assert _capture_time(1000.002) == pytest.approx(99.999)
    assert _capture_time(999.9) < 99.92
    with pytest.raises(ValueError, match="future"):
        _capture_time(1000.005)


@pytest.mark.parametrize("correction", [0.083232045, -0.256])
def test_clock_correction_keeps_gyro_samples_and_gripper_ages_aligned(
    correction: float, monkeypatch: pytest.MonkeyPatch
) -> None:
    elapsed = 0.0
    wall = 1000.0
    source = SimpleNamespace(
        time_ns=lambda: round(wall * 1e9),
        monotonic_ns=lambda: round((100 + elapsed) * 1e9),
        perf_counter=lambda: 100 + elapsed,
        time=lambda: wall,
    )
    monkeypatch.setattr(sim_time, "time", source)
    monkeypatch.setattr(runtime, "time", source)
    sensor = SensorClock.start()
    start = sensor.now()
    history = ImuHistory()
    for tick in range(21):
        elapsed = tick * 0.002
        wall = 1000 + elapsed + (correction if tick >= 10 else 0)
        history.add(Imu(ts=sensor.now(), angular_velocity=Vector3(0, 0, 1)))
    assert history.rotation(start, sensor.now()).magnitude() == pytest.approx(0.040)
    assert _capture_time(start, sensor) == pytest.approx(100.0)
    # A genuine stall still creates a gap and ages prior observations.
    elapsed += 0.083
    history.add(Imu(ts=sensor.now(), angular_velocity=Vector3(0, 0, 1)))
    with pytest.raises(ValueError, match="gyro capture gap"):
        history.rotation(start, sensor.now())
    assert source.perf_counter() - _capture_time(start, sensor) == pytest.approx(0.123)


def test_interpolate_at_scan_time_and_reject_discontinuous_encoders() -> None:
    first = JointState(ts=10, frame_id="body", name=["a", "b"], position=[1.0, 2.0])
    last = JointState(ts=10.01, frame_id="body", name=["a", "b"], position=[1.5, 3.0])
    records = deque([first, last])
    assert _joints(records, 10) is first
    assert _joints(records, 10.005).position == pytest.approx([1.25, 2.5])
    with pytest.raises(ValueError, match="Missing"):
        _joints(records, 10.03)
    last.name = ["b", "a"]
    with pytest.raises(ValueError, match="order"):
        _joints(records, 10.005)
    last.ts = 10.04
    with pytest.raises(ValueError, match="Discontinuous"):
        _joints(records, 10.005)
    frames = deque(
        Imu(
            ts=10 + i * 0.01,
            frame_id="body",
            orientation=Quaternion(Rotation.from_euler("z", i * 0.8).as_quat()),
            angular_velocity=Vector3(0, 0, i),
        )
        for i in [0, 1]
    )
    imu = _imu(frames, 10.005)
    assert tuple(imu.angular_velocity) == pytest.approx([0, 0, 0.5])
    np.testing.assert_allclose(
        tuple(imu.orientation), Rotation.from_euler("z", 0.4).as_quat(), atol=1e-8
    )


def test_walking_during_initial_raise_allows_a_new_load_after_fresh_measurements() -> None:
    inputs = PackingFeedback(SITE)
    actions = PackingActions(POLICY, "1" * 64, inputs)
    for t in (10, 10.12):
        inputs.count(t, observed(t))
    prior = actions.context(10.13, None, standing())
    program = actions.prepare(LOAD, 10.13, standing())
    actions.execution = ProgramExecution(program, "workspace", 10.13, actions.digest)
    assert actions.execution.advance(10.14, standing()) is not None
    assert program.phase == "raise"
    actions.execution.cancel("Operator selected walk", 10.15)
    assert _view_phase(actions) == "start"
    inputs.hands(10.16, motor(10.16, "left", 2.6, 0), motor(10.16, "right", 2.6, 0))
    menu = actions.context(10.17, None, standing())
    with pytest.raises(ValueError, match="recent"):
        menu.resolve(LOAD, menu.revision)
    for t in (10.18, 10.30):
        inputs.count(t, observed(t))
    inputs.hands(10.30, motor(10.30, "left", 2.6, -0.31), motor(10.30, "right", 2.6, 0))
    with pytest.raises(ValueError, match="under load"):
        actions.prepare(LOAD, 10.31, standing())
    inputs.hands(10.32, motor(10.32, "left", 2.6, 0), motor(10.32, "right", 2.6, 0))
    menu = actions.context(10.33, None, standing())
    assert menu.current and menu.current.state == "cancelled" and menu.state == "ready"
    with pytest.raises(ValueError, match="expired"):
        menu.resolve(LOAD, prior.revision)
    menu.resolve(LOAD, menu.revision)
    assert actions.prepare(LOAD, 10.33, standing()) is not program


def test_cancelled_pickup_requests_new_views_only_after_withdrawal() -> None:
    feedback = PackingFeedback(SITE)
    actions = PackingActions(POLICY, "1" * 64, feedback)
    for t in (10, 10.12):
        feedback.count(t, observed(t))
    program = actions.prepare(LOAD, 10.13, standing())
    assert isinstance(program, PackingProgram)
    actions.execution = ProgramExecution(program, "workspace", 10.13, actions.digest)
    assert actions.execution.advance(10.14, standing()) is not None
    actions.execution.cancel("Operator stopped motion", 10.15)
    assert _view_phase(actions) is None
    feedback.hands(10.2, motor(10.2, "left", 5.4, 0), motor(10.2, "right", 5.4, 0))
    recovery = actions.prepare(RECOVER, 10.21, standing())
    run = ProgramExecution(recovery, "workspace", 10.21, actions.digest)
    actions.execution = run
    assert run.advance(10.22, standing()) is None
    assert _view_phase(actions) is None
    feedback.hands(10.23, motor(10.23, "left", 5.4, 0), motor(10.23, "right", 5.4, 0))
    assert run.advance(10.24, standing()) is None
    feedback.hands(10.27, motor(10.27, "left", 5.4, 0), motor(10.27, "right", 5.4, 0))
    assert run.advance(10.28, standing()) is not None
    assert recovery.phase == "return"
    assert _view_phase(actions) is None
    for i in range(1, 171):
        t = 10.28 + i * 0.02
        feedback.hands(t, motor(t, "left", 5.4, 0), motor(t, "right", 5.4, 0))
        assert run.advance(t, standing()) is None
    assert _view_phase(actions) == "start"
    run.cancel("Operator stopped motion", 13.70)
    assert _view_phase(actions) is None


def test_camera_requests_follow_program_and_stop_with_episode() -> None:
    feedback = PackingFeedback(SITE)
    actions = PackingActions(POLICY, "1" * 64, feedback)
    assert _view_phase(actions) == "start"
    for ts in (10.0, 10.12):
        feedback.count(ts, observed(ts))
    program = actions.prepare(LOAD, 10.13, standing())
    assert isinstance(program, PackingProgram)
    run = ProgramExecution(program, "workspace", 10.13, actions.digest)
    actions.execution = run
    assert _view_phase(actions) is None
    program.index = next(i for i, s in enumerate(program.stages) if s.name == "retract")
    program.reference_end = 11.0
    program._previous_time = 10.2
    assert _view_phase(actions) is None
    program._previous_time = 10.8
    assert _view_phase(actions) == "retract"
    run.state = "completed"
    assert _view_phase(actions) is None
    program.verified = True
    assert _view_phase(actions) == "retract"
    run.state = "cancelled"
    assert _view_phase(actions) is None


@pytest.mark.asyncio
async def test_interleaved_wrist_delivery_preserves_each_capture(
    skills: G1PackingSkills, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        runtime, "time", SimpleNamespace(perf_counter=lambda: 100.0, time=lambda: 1000.0)
    )
    for stamp in (999.95, 999.97):
        await skills.handle_left_motor_state(motor(stamp, "left", 2.5, -0.23))
    await skills.handle_right_motor_state(motor(999.95, "right", 1.3, -0.12))
    assert skills.packing_status()["paired_shafts"] == 1
    assert skills.packing_status()["shaft_age_s"] == pytest.approx(0.05)
    await skills.handle_right_motor_state(motor(999.97, "right", 1.3, -0.12))
    assert skills.packing_status()["paired_shafts"] == 2
    assert skills.packing_status()["shaft_age_s"] == pytest.approx(0.03)


@pytest.mark.asyncio
async def test_stale_motors_or_views_from_another_station_cannot_authorize_motion(
    skills: G1PackingSkills, monkeypatch: pytest.MonkeyPatch
) -> None:
    clock = SimpleNamespace(perf_counter=lambda: 100.0, time=lambda: 1000.0)
    monkeypatch.setattr(runtime, "time", clock)
    await skills.handle_left_motor_state(motor(999.99, "left", 2.5, -0.23))
    await skills.handle_right_motor_state(motor(999.98, "right", 2.4, -0.12))
    assert skills.packing_status()["paired_shafts"] == 0
    await skills.handle_right_motor_state(motor(999.992, "right", 1.3, -0.12))
    assert skills.packing_status()["paired_shafts"] == 1
    assert skills._feedback.held(100.0, bottle=True)
    with pytest.raises(ValueError, match="expired"):
        skills._feedback.held(100.072, bottle=True)
    await skills.handle_packing_view(PackingView(SITE, observed(999.8)))
    other = SITE.model_copy(update={"scene_sha256": "e" * 64})
    await skills.handle_packing_view(PackingView(other, observed(999.95)))
    assert skills.packing_status()["views"] == 1
    with pytest.raises(ValueError, match="recent"):
        skills._feedback.stock(100, "ready")
    await skills.handle_packing_view(PackingView(SITE, observed(999.95)))
    assert skills.packing_status()["views"] == 2
    skills._feedback.stock(100, "ready")


def test_file_launch_checks_the_scene_and_preserves_a_direct_usd(tmp_path: Path) -> None:
    pytest.importorskip("pxr")
    path = tmp_path / "survey.usda"
    path.write_text("""#usda 1.0
(
    defaultPrim = "world"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "world" {
    def Xform "spawn" (prepend apiSchemas = ["DimosSpawnAPI"]) {
        def Cube "volume" {
            uniform token purpose = "guide"
            double size = 1
        }
    }
}
""")
    usd = scene_usd(path)
    revision = scene_revision(usd.with_hashes())
    # The scene is also a normal Python module. Direct model selection must still work.
    assert SurveyedRoomConfig.model_validate({"usd": usd}).usd.usd == usd.usd
    with pytest.raises(ValueError, match="both"):
        SurveyedRoomConfig.model_validate({"scene_file": path})
    selection = {"scene_file": str(path), "scene_sha256": revision}
    assert SurveyedRoomConfig.model_validate(selection).scene_file == path
    path.write_text(path.read_text().replace("size = 1", "size = 2"))
    with pytest.raises(ValueError, match="reviewed USD"):
        SurveyedRoomConfig.model_validate(selection)


def test_refuse_a_different_survey_before_localization(tmp_path: Path) -> None:
    source = tmp_path / "site.json"
    source.write_text(SITE.model_dump_json())
    cloud = tmp_path / "points.npy"
    np.save(cloud, np.zeros((8, 3)))
    with pytest.raises(ValueError, match="Point map differs"):
        G1PackingSensors(
            site_file=source, survey_file=cloud, optical_frame="camera", rpc_transport=_MemoryRPC
        )


def test_scene_model_is_selected_by_program_digest(tmp_path: Path) -> None:
    model = tmp_path / "scene.onnx"
    model.write_bytes(b"selected")
    selected = digest(model)
    assert resolve_scene_model(tmp_path, None) is None
    assert resolve_scene_model(tmp_path, selected) == model
    model.write_bytes(b"other")
    cloud = tmp_path / "survey.npy"
    np.save(cloud, np.zeros((8, 3)))
    source = tmp_path / "site.json"
    source.write_text(SITE.model_copy(update={"survey_sha256": digest(cloud)}).model_dump_json())
    with pytest.raises(ValueError, match="Scene network"):
        G1PackingSensors(
            site_file=source,
            survey_file=cloud,
            perception_sha256=selected,
            optical_frame="camera",
            rpc_transport=_MemoryRPC,
        )


def test_interrupted_registration_requires_two_complete_new_windows() -> None:
    feedback = PackingFeedback(SITE, register_heights=True)
    prior = worktops(0.762, 0.775)
    stamp = 1.0
    for _ in range(19):
        feedback = _register_worktops(feedback, stamp - 0.04, stamp, prior)
        stamp += 0.04
    assert feedback.survey and len(feedback.survey.windows) == 1
    with pytest.raises(ValueError, match="Repeated"):
        _register_worktops(feedback, stamp, stamp, prior)
    original = feedback
    stamp += 0.07
    updated = worktops(0.758, 0.780)
    feedback = _register_worktops(feedback, stamp - 0.11, stamp, updated)
    assert feedback is original
    assert feedback.survey and not feedback.survey.windows
    for i in range(1, 23):
        feedback = _register_worktops(feedback, stamp + 0.04 * (i - 1), stamp + 0.04 * i, updated)
    assert feedback.survey and feedback.survey.pending
    feedback = _register_worktops(feedback, stamp + 0.88, stamp + 0.92, updated)
    assert feedback.site.source.height == pytest.approx(0.758)
    assert feedback.site.destination.height == pytest.approx(0.780)
    assert _register_worktops(feedback, stamp + 0.92, stamp + 1.03, prior) is feedback


def test_registration_does_not_retry_rejected_geometry() -> None:
    feedback = PackingFeedback(SITE, register_heights=True)
    missing = np.array([[0.0, 0.0, 0.0]])
    for i in range(12):
        feedback = _register_worktops(feedback, 1 + i * 0.04, 1 + (i + 1) * 0.04, missing)
    assert feedback.survey and feedback.survey.failure
    fresh = worktops(0.762, 0.775)
    assert _register_worktops(feedback, 1.48, 1.59, fresh) is feedback
    with pytest.raises(ValueError, match="Too little registered"):
        feedback.stock(2.0, "ready")


@pytest.fixture
def reference() -> PackingReference:
    return PackingReference(PackingActions(POLICY, "1" * 64, PackingFeedback(SITE)))


@pytest.fixture
def motor_task() -> SonicDex1Task:
    bp = unitree_g1_sonic_wbc.solidify(choices=CHOICES)
    atom = next(atom for atom in bp.blueprints if atom.name == CONTROL)
    config = G1Dex1MotorCoordinatorConfig.model_validate(atom.kwargs)
    (task_config,) = config.tasks
    connections = {
        spec.source: ConnectionSource(
            spec,
            ["motor_command"] if spec.source == "g1" else ["position_command"],
            ["joint_state", "imu"] if spec.source == "g1" else ["joint_state"],
            config.reading_timeout_s,
        )
        for spec in config.connections
    }
    return create_task(task_config, connections)


def test_unarmed_packing_does_not_release_simulated_body(motor_task: SonicDex1Task) -> None:
    task = motor_task
    task._active = task._state_seen = True
    task._control_state = SonicControlState.UNARMED
    assert not task.can_command()
    task._control_state = SonicControlState.INITIALIZING
    assert task.can_command()
    task._control_state = SonicControlState.CONTROL
    assert task.can_command()
    task.latch_fault("test stop")
    assert not task.can_command()


def test_survey_predicts_from_a_planted_toe_even_when_the_swing_ankle_is_lower() -> None:
    survey = Mock(spec=PositionICP)
    survey.locate.side_effect = lambda points, seed: PositionFix(seed, 100.0, 0.001)
    tracking = SurveyOdometry(survey, SITE.frame, np.eye(4), "floor", registered=True)
    kinematics = Mock()
    tracking._kinematics = kinematics
    seeds = []
    for i, tilt in enumerate((0.25, 0.4)):
        pose = standing()
        turn = Rotation.from_euler("y", tilt)
        pose.orientations[3] = turn.as_quat(scalar_first=True)
        # Pelvis advances 20 mm. Left toe stays down while the right foot swings.
        pose.positions[3] = [0.12 - 0.02 * i, 0.10, -0.775] - turn.apply([0.12, 0, -0.03])
        pose.positions[2] = [0.05 * i, -0.10, -0.73]
        assert pose.positions[2, 2] < pose.positions[3, 2]
        kinematics.local.return_value = pose
        t = 10.0 + i / 25
        joints = JointState(ts=t, name=list(G1_JOINT_NAMES), position=[0.0] * 29)
        imu = Imu(ts=t, frame_id="pelvis", orientation=Quaternion(0, 0, 0, 1))
        tracking.observe(t, np.zeros((128, 3)), joints, imu)
        seeds.append(survey.locate.call_args.args[1])
    np.testing.assert_allclose(seeds[1] - seeds[0], [0.02, 0, 0], atol=1e-12)


def test_new_synchronized_scan_after_lost_packets_recovers_registration() -> None:
    survey = Mock(spec=PositionICP)
    survey.locate.side_effect = lambda points, seed: PositionFix(seed, 100.0, 0.001)
    tracking = SurveyOdometry(survey, SITE.frame, np.eye(4), "floor", registered=True)

    def observe(stamp: float) -> float:
        joints = JointState(ts=stamp, name=list(G1_JOINT_NAMES), position=[0.0] * 29)
        imu = Imu(ts=stamp, frame_id="pelvis", orientation=Quaternion(0, 0, 0, 1))
        return tracking.observe(stamp, np.zeros((128, 3)), joints, imu).root.ts

    assert observe(10.0) == 10.0
    assert observe(10.2) == 10.2
    with pytest.raises(ValueError, match="out-of-order"):
        observe(10.2)
    assert observe(10.24) == 10.24
    assert survey.locate.call_count == 3


@pytest.mark.parametrize("operator_stop", [False, True])
def test_rejected_view_holds_pose_and_only_operator_stop_releases_it(
    reference: PackingReference, operator_stop: bool, mocker: MockerFixture
) -> None:
    reference.observe(_state())
    actions = reference.packing
    assert actions
    for t in (10, 10.12):
        actions.feedback.count(t, observed(t))
    program = actions.prepare(LOAD, 10.13, standing())
    run = ProgramExecution(program, "workspace", 10.13, actions.digest)
    actions.execution = reference.execution = run
    reference.drive[0] = 0.2
    if operator_stop:
        reference.stop_motion()
    else:
        mocker.patch.object(program, "step", side_effect=ValueError("Inventory occluded"))
    target = reference.step(10.14)
    assert target is not None and not target.running
    np.testing.assert_array_equal(target.drive, np.zeros(3))
    assert target.wrists is None and target.openings == _state().openings
    assert actions.current
    if operator_stop:
        assert actions.current.state == "cancelled"
        assert target.cancelled_reason == "Operator stopped motion"
    else:
        assert actions.current.state == "failed"
        assert actions.current.detail == "Inventory occluded"
        assert target.cancelled_reason is None
        # A rejected Home request must not release the previously held pose.
        with pytest.raises(ValueError, match="Dex1"):
            reference.home_arms()
    assert reference.step(10.16) is None


def test_home_preserves_jaw_targets_and_never_steers(reference: PackingReference) -> None:
    state = _state()
    state.default_q[G1_JOINT_NAMES.index("g1/left_elbow")] = 0.3
    reference.observe(state)
    actions = reference.packing
    assert actions
    actions.feedback.hands(10.0, motor(10.0, "left", 3.34, 0), motor(10.0, "right", 3.34, 0))
    pose = reference._pose()
    neutral = reference.kinematics.local(state.default_q)
    program = actions.prepare_home(10.01, pose, pose, neutral, 0.25, 1.0)
    reference.execution = ProgramExecution(program, "workspace", 10.01, actions.digest)
    actions.start_home(reference.execution)
    target = reference.step(10.02)
    assert target is not None and target.running
    assert target.openings == state.openings
    assert target.wrists is not None
    np.testing.assert_array_equal(target.drive, np.zeros(3))
    # Home ends with an arm alignment. Only a walking alignment may omit wrists.
    assert program.phase == "align"
    for tick in range(1, round((program.reference_end - 10.02) * CONTROL_RATE) + 1):
        now = 10.02 + tick / CONTROL_RATE
        actions.feedback.hands(now, motor(now, "left", 3.34, 0), motor(now, "right", 3.34, 0))
        target = reference.step(now)
        assert target is not None and target.wrists is not None
        assert target.openings == state.openings
        np.testing.assert_array_equal(target.drive, np.zeros(3))
    assert target.wrists is not None
    np.testing.assert_allclose(target.wrists, neutral.positions[4:6], atol=1e-6)


def test_home_after_a_failed_rim_grasp_uses_new_views_for_delivery() -> None:
    feedback = PackingFeedback(SITE)
    actions = PackingActions(POLICY, "1" * 64, feedback)
    for stamp in (10, 10.12):
        feedback.count(stamp, observed(stamp, full=True))
    previous = actions.context(10.13, None, standing())
    original = actions.prepare(DELIVER, 10.13, standing())
    assert isinstance(original, PackingProgram)
    original.index = next(
        i for i, stage in enumerate(original.stages) if stage.name == "tote_lower"
    )
    actions.execution = ProgramExecution(original, "workspace", 10.13, actions.digest)
    actions.execution.cancel("Unable to grasp the rim", 10.14)
    feedback.hands(10.16, motor(10.16, "left", 3.34, 0), motor(10.16, "right", 3.34, 0))
    home = actions.prepare_home(10.17, standing(), standing(), standing(), 0.25, 1.0)
    run = ProgramExecution(home, "workspace", 10.17, actions.digest)
    actions.start_home(run)
    assert _view_phase(actions) is None
    run.state = "completed"
    run.finished_at = 10.20
    assert _view_phase(actions) == "start"
    assert actions.current and actions.current.state == "failed"
    with pytest.raises(ValueError, match="views"):
        actions.prepare(DELIVER, 10.21, standing())
    for stamp in (10.22, 10.34):
        feedback.count(stamp, observed(stamp, full=True))
    feedback.hands(10.35, motor(10.35, "left", 3.34, 0), motor(10.35, "right", 3.34, 0))
    menu = actions.context(10.36, None, standing())
    assert menu.state == "loaded"
    with pytest.raises(ValueError, match="expired"):
        menu.resolve(DELIVER, previous.revision)
    menu.resolve(DELIVER, menu.revision)
    assert actions.prepare(DELIVER, 10.36, standing()) is not original


def test_approach_accumulates_a_stalled_stride_and_resets_at_the_next_target(
    reference: PackingReference,
) -> None:
    reference.observe(_state(np.pi / 2))
    policy = POLICY.model_copy(update={"drive_brake_s": 0.2, "drive_smoothing_s": 0.1})
    delta = np.array([0.075, 0.0])
    heading = Rotation.from_euler("z", np.pi / 2)
    pose = standing()
    reference._steer(policy, pose, delta, heading, True, integral_gain=1.3)
    initial = reference.drive.copy()
    for _ in range(10):
        reference._steer(policy, pose, delta, heading, False, integral_gain=1.3)
    assert reference.drive[1] < initial[1] < 0
    np.testing.assert_allclose(reference.drive[[0, 2]], 0, atol=1e-10)
    stalled = reference.drive.copy()
    pose.positions[2:4, 0] += 0.03
    reference._steer(policy, pose, delta, heading, False, integral_gain=1.3)
    # Filtered ankle progress brakes the next command immediately.
    assert reference.drive[1] > stalled[1]
    reference._steer(policy, pose, delta, heading, True, integral_gain=1.3)
    np.testing.assert_allclose(reference.drive, initial)


def test_route_velocity_is_rotated_into_planner_heading_only_on_the_carry(
    reference: PackingReference,
) -> None:
    reference.observe(_state(np.pi / 2))
    facing = Rotation.from_euler("z", np.pi / 2)
    pose = standing()
    reference._steer(POLICY, pose, np.zeros(2), facing, True, feedforward=np.array([0.21, 0.09]))
    np.testing.assert_allclose(reference.drive, [0.09, -0.21, 0.0], atol=1e-10)
    reference._steer(POLICY, pose, np.zeros(2), facing, True)
    np.testing.assert_allclose(reference.drive, 0, atol=1e-10)


def test_planted_feet_do_not_freeze_a_last_stride_localization_error() -> None:
    def replay(rate: int, *, register: bool = True) -> float:
        survey = Mock(spec=PositionICP)
        tracking = SurveyOdometry(survey, SITE.frame, np.eye(4), "floor", registered=True)

        def read(stamp: float) -> float:
            joints = JointState(ts=stamp, name=list(G1_JOINT_NAMES), position=[0.0] * 29)
            imu = Imu(ts=stamp, frame_id="pelvis", orientation=Quaternion(0, 0, 0, 1))
            odom = tracking.observe(
                stamp, np.zeros((128, 3)), joints, imu, register_station=register
            ).root
            return float(odom.position.x)

        survey.locate.side_effect = lambda points, seed: PositionFix(seed, 100.0, 0.001)
        initial = read(10.0)
        target = survey.locate.call_args.args[1] + np.array([0.08, 0.0, 0.0])
        survey.locate.side_effect = lambda points, seed: PositionFix(target, 100.0, 0.001)
        for step in range(1, rate + 1):
            final = read(10.0 + step / rate)
        return abs(final - initial)

    assert replay(25, register=False) == pytest.approx(0.0)
    assert replay(25) == pytest.approx(replay(50))
    assert replay(25) == pytest.approx(0.08 * (1.0 - np.exp(-2)))


@pytest.mark.parametrize("offset, lengthens", [(0.235, True), (0.025, False)])
def test_receiving_reach_times_a_new_rim_offset_from_the_landing(
    reference: PackingReference, monkeypatch: pytest.MonkeyPatch, offset: float, lengthens: bool
) -> None:
    reference.observe(_state())
    start = reference._pose()
    indices = [4, 5, 1]
    goal = KeypointPoses(start.positions[indices], start.orientations[indices])
    goal.positions[:2, 0] += offset
    stage = PoseStage("center", goal, 1.65, 0.0)
    program = PoseProgram((stage,), settle_seconds=0.25)
    program.index = 0
    feet = PlantedFeet(np.zeros(2), 0.0, 0.20)
    update = ReferenceUpdate(goal, stage.duration, walk=feet)
    reference.execution = ProgramExecution(program, "workspace", 1.0, "1" * 64)
    monkeypatch.setattr(reference.execution, "advance", lambda now, actual: update)
    step = reference.step(2.0)
    assert step is not None and step.wrists is not None
    assert reference._trajectory is not None
    assert (program.reference_end > 2.0 + stage.duration) == lengthens
    assert reference._trajectory.duration == pytest.approx(program.reference_end - 2.0, abs=0.011)
    target = reference._trajectory.window(program.reference_end - 2.0, [0])
    np.testing.assert_allclose(target.positions[0, 4:6], goal.positions[:2], atol=1e-5)
    np.testing.assert_allclose(target.positions[0, 2:4, :2], feet.targets)


def test_pivot_uses_planner_heading_then_advances_and_releases(reference: PackingReference) -> None:
    pivot = PivotApproach(turn_rate_rad_s=0.6, advance_s=3.0)
    policy = POLICY.model_copy(update={"pivot": pivot})
    pose = standing()
    route = policy.walk.reference(pose, np.array([-0.95, 0.0]))
    reference.observe(_state(0.09))
    reference._carry_drive(policy, pose, route, 0, True)
    np.testing.assert_allclose(reference.drive, 0, atol=1e-10)
    reference._carry_drive(policy, pose, route, 1.0, False)
    np.testing.assert_allclose(reference.drive[:2], 0)
    assert reference.drive[2] < 0
    reference.observe(_state(-np.pi))
    reference._carry_drive(policy, pose, route, 8.0, False)
    assert reference.drive[0] > 0
    np.testing.assert_allclose(reference.drive[1:], 0, atol=1e-10)
    reference._carry_drive(policy, pose, route, policy.walk.walking_seconds, False)
    np.testing.assert_allclose(reference.drive, 0)


def test_moving_turn_translates_during_rotation_and_releases_at_arrival(
    reference: PackingReference,
) -> None:
    pivot = PivotApproach(
        turn_rate_rad_s=0.68,
        advance_start_s=0.38,
        advance_s=5.6,
        advance_settle_s=1.4,
        lateral_m=0.12,
        forward_only=False,
    )
    start = np.array([0.3, 0.1])
    end = np.array([0.3, -1.02])
    midpoint, velocity = pivot.path(start, end, 0.5)
    np.testing.assert_allclose(midpoint, [0.42, -0.46])
    np.testing.assert_allclose(velocity, [0.0, -0.20], atol=1e-12)

    policy = POLICY.model_copy(update={"pivot": pivot})
    pose = standing()
    route = policy.walk.reference(pose, np.array([-0.95, 0.0]))
    reference.observe(_state())
    reference._carry_drive(policy, pose, route, 0, True)
    reference._carry_drive(policy, pose, route, 0.6, False)
    np.testing.assert_allclose(reference.drive[:2], 0)
    assert reference.drive[2] < 0
    reference._carry_drive(policy, pose, route, 1.8, False)
    assert np.linalg.norm(reference.drive[:2]) > 0
    assert reference.drive[2] < 0
    reference.observe(_state(-np.pi))
    reference._carry_drive(policy, pose, route, 8.0, False)
    np.testing.assert_allclose(reference.drive, 0, atol=1e-10)


@pytest.mark.parametrize("heading", [-0.42, 0.27])
def test_final_view_keeps_both_hands_clear_of_the_landing(heading: float) -> None:
    start = standing()
    view = InspectionPose(left_wrist_m=(0.16, 0.32, 0.215), pitch_deg=6)
    turn = Rotation.from_euler("z", heading)
    path = view.trajectory(start, turn.apply([0.75, 0, 0]), view.duration_s)
    near = path.window(0.0, [0])
    far = path.window(view.duration_s, [0])
    np.testing.assert_allclose(near.positions[0, 4:6], start.positions[4:6], atol=1e-6)
    target = turn.inv().apply(far.positions[0, 4:6])
    np.testing.assert_allclose(target, [[0.16, 0.32, 0.215], [0.16, -0.32, 0.215]], atol=1e-6)
    chest = Rotation.from_quat(far.orientations[0, 1], scalar_first=True)
    np.testing.assert_allclose(
        (turn.inv() * chest).as_euler("xyz", degrees=True), [0, 6, 0], atol=1e-5
    )


@pytest.mark.parametrize("backend", ["real", "mujoco"])
@pytest.mark.parametrize("recording", ["off", "on", "calibration"])
def test_sonic_calibration_observes_each_driver_only_when_requested(
    backend: str, recording: str
) -> None:
    choices = {
        "backend": backend,
        "policy": "sonic",
        "manipulation": "bottle",
        "recording": recording,
    }
    if backend == "mujoco":
        choices["scene"] = "packing"
    bp = unitree_g1_sonic_wbc.solidify(choices=choices)
    atoms = {a.name: a for a in bp.blueprints}
    drivers = [
        a
        for a in atoms.values()
        if "record_motor_writes" in a.kwargs and not a.name.endswith("g1sonicrecorder")
    ]
    enabled = recording == "calibration"
    assert len(drivers) == 3
    assert all(a.kwargs["record_motor_writes"] is enabled for a in drivers)
    prefix = "main/" if backend == "mujoco" else ""
    if not enabled:
        return
    recorder = atoms[prefix + "g1sonicrecorder"]
    assert recorder.module.dedicated_worker
    assert recorder.kwargs["record_hand_writes"] and recorder.kwargs["record_workspace_images"]
    inline = set(recorder.kwargs["inline_streams"])
    assert {"motor_command", "motor_write", "policy_command_record", "joint_state", "imu"} <= inline
    for driver in drivers:
        side = driver.kwargs.get("side")
        port = f"{side}_motor_write" if side else "motor_write"
        assert bp.remapping_map.get(
            (driver.name, "motor_write"), "motor_write"
        ) == bp.remapping_map.get((recorder.name, port), port)
        if side:
            assert {port, f"{side}_motor_state", f"{side}_dex1_position_command"} <= inline
