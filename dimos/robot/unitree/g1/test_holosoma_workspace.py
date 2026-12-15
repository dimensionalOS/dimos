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

"""Tracker routing, lifecycle, sparse controller input and fail-closed output."""

from __future__ import annotations

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import importlib.util
import threading
from typing import Any

import numpy as np
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("onnx")

from dimos.control.holosoma.policy import MotorTargets
from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
from dimos.manipulation.grasping.tote import TableFixture
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1._test_holosoma import (
    CoordinatorFixture,
    coordinator as coordinator,
    feedback,
    learned_planner as learned_planner,
    tracker as tracker,
)
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import G1ControlError
from dimos.robot.unitree.g1.test_tote_actions import scene as tote_scene
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.robot.unitree.g1.workspace import (
    WorkspaceEstimate,
    WorkspaceVision,
    simulated_calibration,
)
from dimos.simulation.scenes.kitchen_living._test_optics import OverheadCamera
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.simulation.scenes.kitchen_living.optics import OpticalNoise
from dimos.simulation.scenes.kitchen_living.table import REHEARSAL


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"root_source": "workspace", "root_alignment_source": "survey"}], indirect=True
)
def test_operator_intent_does_not_block_pelvis_feedback(coordinator: CoordinatorFixture) -> None:
    c, _, clock, _, q = coordinator
    task = c.get_task("holosoma")
    assert isinstance(task, G1HolosomaTask)
    clock.return_value += 0.012
    with ThreadPoolExecutor(max_workers=1) as sensor, c._intent_lock:
        sensor.submit(feedback, c, q, stamp=1.012, position=(2.012, 3.0, 0.8)).result(timeout=2)
        assert task.localization.clock.capture == 1.012
        assert task.localization.gyro.latest_capture == 1.012
        assert task.localization.odom is not None
        assert task.localization.odom.ts == 1.012
    assert task.fault_reason is None


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"root_source": "workspace", "root_alignment_source": "survey"}], indirect=True
)
@pytest.mark.parametrize("imu_first", [False, True])
def test_independent_sensor_callbacks_wait_for_both_pelvis_samples(
    coordinator: CoordinatorFixture, imu_first: bool
) -> None:
    c, sent, clock, _, q = coordinator
    task = c.get_task("holosoma")
    assert isinstance(task, G1HolosomaTask)
    loop = c._tick_loop
    assert loop is not None
    clock.return_value += 0.006
    feedback(c, q, stamp=1.006, root=False)
    received = clock.return_value
    c.g1_odom.transport.publish(
        Odometry(
            ts=1.02,
            frame_id="episode",
            child_frame_id="pelvis",
            pose=Pose(position=[2.02, 3, 0.8]),
            twist=Twist(linear=[1, 0, 0]),
        )
    )
    assert task.localization.pending is not None
    joints = JointState(ts=1.021, name=G1_JOINT_NAMES, position=q.tolist(), velocity=[0.0] * 29)
    imu = Imu(ts=1.021, frame_id="pelvis")
    updates: list[Callable[[], None]] = [
        lambda: c.g1_joint_state.transport.publish(joints),
        lambda: c.g1_imu.transport.publish(imu),
    ]
    if imu_first:
        updates.reverse()
    clock.return_value += 0.014
    assert task.localization.odom is not None
    for publish in updates:
        assert task.localization.odom.ts == 1
        publish()
    assert task.localization.odom.ts == 1.02
    assert task.localization.received_at == received
    assert task.localization.pending is None
    before = len(sent)
    loop._tick()
    assert task.fault_reason is None
    assert len(sent) == before + 1


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [{"root_source": "pointlio", "root_alignment_source": "simulator_truth_once"}],
    indirect=True,
)
@pytest.mark.parametrize("fault", [None, "jump", "gap", "expired", "backlog"])
def test_root_can_precede_its_gyro_without_extending_freshness_or_bypassing_checks(
    coordinator: CoordinatorFixture, fault: str | None
) -> None:
    c, sent, clock, _, q = coordinator
    task = c.get_task("holosoma")
    assert isinstance(task, G1HolosomaTask)
    loop = c._tick_loop
    assert loop is not None
    clock.return_value += 0.018
    feedback(c, q, stamp=1.018, root=False)
    clock.return_value += 0.002
    received = clock.return_value
    root = Odometry(
        ts=1.02,
        frame_id="episode",
        child_frame_id="pelvis",
        pose=Pose(position=[2.5 if fault == "jump" else 2.02, 3, 0.8]),
        twist=Twist(linear=[1, 0, 0]),
    )
    c.g1_odom.transport.publish(root)
    assert task.localization.odom is not None and task.localization.odom.ts == 1.0
    assert task.localization.deferred == 1
    assert task.localization.max_gyro_lag_s == pytest.approx(0.002)
    before = len(sent)
    clock.return_value += 0.16 if fault == "expired" else 0.002
    if fault == "backlog":
        c.g1_odom.transport.publish(Odometry(ts=1.024, frame_id="episode", child_frame_id="pelvis"))
    else:
        c.g1_imu.transport.publish(Imu(ts=1.041 if fault == "gap" else 1.022, frame_id="pelvis"))
    loop._tick()
    if fault is None:
        assert task.localization.odom.ts == 1.02
        assert task.localization.received_at == received
        assert task.localization.pending is None
        assert task.fault_reason is None
        assert len(sent) == before + 1
        return
    assert task.fault_reason is not None
    assert {
        "jump": "discontinuity",
        "gap": "gyro capture gap",
        "expired": "expired",
        "backlog": "preceding root",
    }[fault] in (task.fault_reason or "")
    assert len(sent) == before


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [
        dict(
            with_grippers=True,
            interactive_kitchen=True,
            root_source="workspace",
            root_alignment_source="survey",
        )
    ],
    indirect=True,
)
def test_workspace_ignores_truth_even_during_sensor_loss(
    coordinator: CoordinatorFixture, mocker: MockerFixture
) -> None:
    c, _, clock, _, _ = coordinator
    task = c.get_task("holosoma")
    assert isinstance(task, G1HolosomaTask)
    loop = c._tick_loop
    assert loop is not None
    assert task.kitchen is not None
    totes = task.kitchen.totes
    wall = mocker.patch("time.time", return_value=100.0)
    truth = KitchenFrame(objects=(tote_scene(),))
    c.object_contacts.transport.publish(truth)
    assert totes.latest is None
    layout = TableFixture.model_validate_json(REHEARSAL.read_bytes())
    sample = WorkspaceEstimate(
        ts=99.99,
        frame_id="episode",
        position_m=(-0.47, 0.08, layout.surface.height),
        orientation_xyzw=(0, 0, 0, 1),
        velocity_m_s=(0, 0, 0),
        angular_speed_rad_s=0,
        grip_n=(0, 0),
        jaws_open=True,
        clearance_m=0,
        support="resting",
        layout=layout,
    )
    c.workspace_estimate.transport.publish(sample)
    observed = totes.latest
    assert observed is not None
    assert observed.observation.time == pytest.approx(clock.return_value - 0.01)
    assert observed.observation.support_force is None
    assert observed.observation.visual_support == "resting"
    task.on_object_contacts(truth, clock.return_value)
    assert totes.latest is observed
    c.workspace_estimate.transport.publish(sample.model_copy(update={"frame_id": "other"}))
    assert "different frames" in (totes.problem or "")
    wall.return_value += 0.25
    clock.return_value += 0.25
    c.workspace_estimate.transport.publish(sample.model_copy(update={"ts": 100.01}))
    c.object_contacts.transport.publish(truth)
    assert "Expired" in (totes.problem or "") and totes.latest is observed
    c.workspace_estimate.transport.publish(sample.model_copy(update={"ts": 100.25}))
    assert totes.problem is None and totes.latest is not observed


def _physical(mode: str) -> dict[str, Any]:
    return dict(
        with_grippers=True,
        simulation=False,
        commissioning=mode,
        root_source="workspace",
        root_alignment_source="survey",
        root_frame="workspace",
        pelvis_frame="pelvis",
        root_timeout=0.075,
        auto_arm=False,
        auto_dry_run=True,
        default_ramp_seconds=3.0,
    )


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [_physical("supported_stand"), _physical("shadow")], indirect=True
)
def test_commissioning_preview_cannot_move_the_g1(
    coordinator: CoordinatorFixture, mocker: MockerFixture
) -> None:
    c, sent, clock, tracker, q = coordinator
    task = c.get_task("holosoma")
    assert isinstance(c, G1Dex1MotorCoordinator)
    assert isinstance(task, G1HolosomaTask) and task.preview is not None
    loop = c._tick_loop
    assert loop is not None
    assert not task.can_command()
    assert not sent and not task.activate()
    assert not c.task_invoke("holosoma", "engage_policy")
    body = task.preview.body = mocker.Mock()
    stationary = MotorTargets(q, np.zeros(29), np.zeros(29), task.kp, task.kd)
    step = mocker.patch.object(tracker, "step", return_value=stationary)
    with pytest.raises(G1ControlError, match="operator Activate"):
        c.task_invoke("holosoma", "set_dry_run", {"enabled": False})
    with pytest.raises(ValueError, match="three-second"):
        c.task_invoke("holosoma", "arm", {"ramp_seconds": 0.0})
    assert c.task_invoke("holosoma", "arm")
    hands: list[JointState] = []
    with ExitStack() as cleanup:
        cleanup.callback(c.left_dex1_position_command.subscribe(hands.append))
        cleanup.callback(c.right_dex1_position_command.subscribe(hands.append))
        for i in range(1, 206):
            clock.return_value = 10 + i / 50
            feedback(c, q, stamp=1 + i / 50, speed=0.0)
            c.left_gripper_command.transport.publish(Float32(1.0))
            loop._tick()
            if i == 193:
                assert not c.task_invoke("holosoma", "activate")
                body.prepare_supported_stand.assert_not_called()
        assert step.call_count >= 50
        status = c.task_invoke("holosoma", "status")
        assert status["simulation"] is False
        assert status["preview"]["samples"] >= 50
        assert status["dry_run"] and not status["motor_output_enabled"]
        assert not hands and not sent
        if status["commissioning"] == "shadow":
            assert not c.task_invoke("holosoma", "activate")
            body.prepare_supported_stand.assert_not_called()
            assert "disabled at launch" in (task.reason or "")
            return
        reset = mocker.spy(tracker, "reset")
        assert c.task_invoke("holosoma", "activate")
        reset.assert_not_called()
        body.prepare_supported_stand.assert_called_once_with()
        assert not sent and task.can_command()
        assert not c.task_invoke("holosoma", "engage_policy")
        for i in range(206, 364):
            clock.return_value = 10 + i / 50
            feedback(c, q, stamp=1 + i / 50, speed=0.0)
            c.left_gripper_command.transport.publish(Float32(1.0))
            loop._tick()
            assert task.fault_reason is None
            assert np.allclose(sent[-1].q, q)
        assert not hands
        before = len(sent)
        clock.return_value += 0.02
        feedback(c, q, stamp=1 + 364 / 50, speed=0.35)
        loop._tick()
        assert "stationary" in (task.fault_reason or "")
        assert not task.can_command()
        assert len(sent) == before
        c.set_estop(True)
        assert not task.arm()
        assert not task.activate()


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize("coordinator", [_physical("supported_stand")], indirect=True)
@pytest.mark.parametrize("during", ["ticks", "stop", "stale", "reset"])
def test_ownership_check_preserves_feedback_and_never_resurrects_a_preview(
    coordinator: CoordinatorFixture, mocker: MockerFixture, during: str
) -> None:
    c, sent, clock, tracker, q = coordinator
    task = c.get_task("holosoma")
    assert isinstance(c, G1Dex1MotorCoordinator)
    assert isinstance(task, G1HolosomaTask) and task.preview is not None
    loop = c._tick_loop
    assert loop is not None
    preview = task.preview
    body = preview.body = mocker.Mock()
    stationary = MotorTargets(q, np.zeros(29), np.zeros(29), task.kp, task.kd)
    mocker.patch.object(tracker, "step", return_value=stationary)
    started, release = threading.Event(), threading.Event()

    def ownership() -> None:
        started.set()
        assert release.wait(5)

    def advance(i: int) -> None:
        clock.return_value = 10 + i / 50
        feedback(c, q, stamp=1 + i / 50, speed=0.0)
        loop._tick()

    body.prepare_supported_stand.side_effect = ownership
    assert c.task_invoke("holosoma", "arm")
    for i in range(1, 206):
        advance(i)
    assert preview.samples >= 50 and not sent
    with ThreadPoolExecutor(max_workers=2) as pool:
        activating = pool.submit(c.task_invoke, "holosoma", "activate")
        try:
            assert started.wait(2)
            if during == "stop":
                pool.submit(c.set_estop, True).result(timeout=2)
            elif during == "stale":
                clock.return_value += 0.1
            else:
                # More than the 40 ms freshness budget passes in the external
                # check. Feedback and operator cancellation must still run.
                for i in range(206, 211):
                    pool.submit(advance, i).result(timeout=2)
                assert not pool.submit(c.task_invoke, "holosoma", "activate").result(timeout=2)
                if during == "reset":
                    assert c.task_invoke("holosoma", "disarm")
                    assert c.task_invoke("holosoma", "arm")
                    for i in range(211, 420):
                        advance(i)
            assert not sent and not task.can_command()
        finally:
            release.set()
        assert activating.result(timeout=2) is (during == "ticks")
    body.prepare_supported_stand.assert_called_once_with()
    assert task.can_command() is (during == "ticks")
    assert not sent


@pytest.mark.self_hosted
@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{**_physical("supported_stand"), "real_checkpoint": True}], indirect=True
)
def test_native_stand_keeps_zero_padding_transient_off_the_wire(
    coordinator: CoordinatorFixture, mocker: MockerFixture
) -> None:
    """Run the shipped weights with a stationary measured fixture and an isolated motor bus."""
    c, sent, clock, _, q = coordinator
    task = c.get_task("holosoma")
    assert isinstance(c, G1Dex1MotorCoordinator)
    assert isinstance(task, G1HolosomaTask) and task.preview is not None
    loop = c._tick_loop
    assert loop is not None
    task.preview.body = mocker.Mock()
    assert c.task_invoke("holosoma", "arm")
    errors = []
    for i in range(1, 1531):
        clock.return_value = 10 + i / 50
        feedback(c, q, stamp=1 + i / 50, speed=0.0)
        loop._tick()
        assert task.fault_reason is None
        if i <= 230:
            assert not sent
            errors.append(np.max(np.abs(np.array(task.last_targets) - q)))
        if i == 230:
            assert c.task_invoke("holosoma", "activate"), task.status()
        if i == 1280:
            assert task.status()["preview"]["samples"] == 49
            assert not c.task_invoke("holosoma", "engage_policy")
        if i == 1281:
            status = task.status()["preview"]
            assert status["stage"] == "holding" and status["engagement_blocked"] is None
            assert c.task_invoke("holosoma", "engage_policy")
            assert not c.task_invoke("holosoma", "engage_policy")
    assert max(errors) > 0.45
    assert task.status()["preview"]["stage"] == "tracking"
    assert len(sent) == 1300
    assert np.allclose(sent[0].q, q)
    assert np.allclose(sent[1050].q, q)
    assert not np.allclose(sent[-1].q, q)
    assert np.max(np.abs(np.diff([cmd.q for cmd in sent], axis=0))) < 0.01
    assert np.max(np.abs(sent[-1].q - q)) < 0.45
    c.set_estop(True)
    assert not task.can_command()
    assert not task.activate()
    assert not task.engage_policy()


@pytest.mark.self_hosted
@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [
        {**_physical("shadow"), "real_checkpoint": True, "initial_root": False},
    ],
    indirect=True,
)
def test_native_shadow_uses_30hz_rgbd_localization_without_motion(
    coordinator: CoordinatorFixture,
) -> None:
    """Feed optical pelvis estimates to the real checkpoint over the isolated coordinator."""
    c, sent, clock, _, q = coordinator
    task = c.get_task("holosoma")
    assert isinstance(c, G1Dex1MotorCoordinator)
    assert isinstance(task, G1HolosomaTask) and task.preview is not None
    loop = c._tick_loop
    assert loop is not None
    layout = TableFixture.model_validate_json(REHEARSAL.read_bytes())
    rig = simulated_calibration(layout)
    camera = OverheadCamera(OpticalNoise(seed=36, missing_fraction=0.07, depth_sigma_m=0.0014))
    vision = WorkspaceVision(rig, layout, "pelvis", camera.info)
    pose = vision.tracker.fk.world(q, np.array([0.11, 0.07, 0.79]), np.array([1.0, 0, 0, 0]))
    torso = Rotation.from_quat(pose.orientations[1], scalar_first=True)
    tag = rig.torso
    marks = {tag.marker_id: (pose.positions[1] + torso.apply(tag.offset_m), torso)}
    hands: list[Any] = []
    with ExitStack() as cleanup:
        cleanup.callback(c.left_dex1_position_command.subscribe(hands.append))
        cleanup.callback(c.right_dex1_position_command.subscribe(hands.append))
        frame = -1
        for tick in range(1, 243):
            clock.return_value = 10 + tick / 50
            feedback(c, q, stamp=1 + tick / 50, root=False)
            # A separate 30 Hz imager contributes 20 ms after the exposure.
            number = (tick - 1) * 30 // 50
            if number > frame:
                frame = number
                stamp = 1 + number / 30
                rgb, depth = camera.capture(stamp, stamp - 1, marks)
                reading = vision.observe(
                    rgb,
                    depth,
                    Imu(ts=stamp, frame_id="pelvis"),
                    JointState(ts=stamp, name=G1_JOINT_NAMES, position=q.tolist()),
                    None,
                    None,
                )
                assert reading.odometry is not None, reading.rejected
                c.g1_odom.transport.publish(reading.odometry)
            loop._tick()
            if tick == 5:
                assert c.task_invoke("holosoma", "arm"), task.status()
            assert task.fault_reason is None, task.status()
        status = c.task_invoke("holosoma", "status")
        assert status["preview"]["samples"] >= 50, status["preview"]
        assert status["dry_run"] and not status["motor_output_enabled"]
        assert not c.task_invoke("holosoma", "activate")
        assert not sent and not hands


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [
        dict(
            _physical(mode),
            root_source="pointlio",
            root_alignment_source="odometry",
            root_frame="odom",
            learned_reference=True,
            initial_root=False,
        )
        for mode in ("operator", "shadow")
    ],
    indirect=True,
)
def test_onboard_drive_after_operator_engagement(
    coordinator: CoordinatorFixture, mocker: MockerFixture
) -> None:
    c, sent, clock, tracker, q = coordinator
    assert isinstance(c, G1Dex1MotorCoordinator)
    task = c.get_task("holosoma")
    assert isinstance(task, G1HolosomaTask) and task.preview and task.preview.stand
    body = task.preview.body = mocker.Mock()
    mocker.patch.object(
        tracker, "step", return_value=MotorTargets(q, np.zeros(29), np.zeros(29), task.kp, task.kd)
    )
    preview = mocker.Mock()
    unsubscribe = c.motor_preview.subscribe(preview)
    loop = c._tick_loop
    assert loop is not None

    # The suspended G1 starts outside both the posture tolerance and the
    # tracker target tolerance. Follow only the commands actually published.
    measured = q.copy()
    if task.preview.mode == "operator":
        measured[[0, 3, 17, 18]] = [0.229, 0.154, -0.658, 1.165]
    initial = measured.copy()

    def ticks(count: int) -> None:
        for _ in range(count):
            clock.return_value += 0.02
            if sent:
                measured[:] = sent[-1].q
            feedback(c, measured, stamp=clock.return_value - 9, speed=0, position=(0, 0, -0.41))
            loop._tick()
            assert not task.fault_reason

    try:
        ticks(1)
        assert c.task_invoke("holosoma", "arm")
        forward = Twist(linear=[0.18, 0, 0])
        c.twist_command.transport.publish(forward)
        ticks(207)
        assert not sent and not task.learned_active
        if task.preview.mode == "operator":
            assert not preview.called
            assert c.task_invoke("holosoma", "activate")
            body.prepare_supported_stand.assert_called_once()
            c.twist_command.transport.publish(forward)
            assert not task.learned_active and not c.task_invoke("holosoma", "engage_policy")
            ticks(1)
            np.testing.assert_allclose(sent[0].q, initial, atol=1e-6)
            ticks(task.preview.stand.steps)
            np.testing.assert_allclose(sent[-1].q, q, atol=1e-6)
            assert not c.task_invoke("holosoma", "engage_policy")
            ticks(51)
            assert sent and c.task_invoke("holosoma", "engage_policy")
            ticks(task.preview.stand.blend_steps + 2)
        else:
            assert preview.call_count >= 50 and not task.can_command()
            assert not c.task_invoke("holosoma", "activate")
            body.prepare_supported_stand.assert_not_called()
        c.twist_command.transport.publish(forward)
        ticks(1)
        assert task.learned_active and task.mode == "walk"
        assert task.learned is not None and task.learned.command[0] > 0
        ticks(9)
        assert not task.learned.command.any()
        assert bool(sent) == (task.preview.mode == "operator")
        before = len(sent), preview.call_count
        c.set_estop(True)
        loop._tick()
        assert (len(sent), preview.call_count) == before
    finally:
        unsubscribe()


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [
        dict(
            _physical("operator"),
            root_source="pointlio",
            root_alignment_source="odometry",
            root_frame="odom",
            learned_reference=True,
            initial_root=False,
            real_checkpoint=True,
        )
    ],
    indirect=True,
)
def test_operator_ramp_from_suspended_g1(
    coordinator: CoordinatorFixture, mocker: MockerFixture
) -> None:
    """Replay measured angles with the native checkpoint and ideal ramp tracking."""
    c, sent, clock, _, q = coordinator
    task = c.get_task("holosoma")
    assert isinstance(task, G1HolosomaTask) and task.preview and task.preview.stand
    task.preview.body = mocker.Mock()
    loop = c._tick_loop
    assert loop is not None
    start = np.array(
        [
            0.22926,
            0.07729,
            0.12246,
            0.15353,
            -0.3994,
            -0.09895,
            0.26197,
            -0.05393,
            -0.32134,
            0.21085,
            -0.47186,
            0.04802,
            0.07426,
            -0.03148,
            -0.02072,
            -0.04659,
            0.15993,
            -0.6575,
            1.16459,
            -0.13649,
            -0.03312,
            0.03214,
            0.00604,
            -0.18286,
            0.67828,
            1.16912,
            -0.15074,
            0.2043,
            -0.10894,
        ]
    )

    stand = task.preview.stand
    sample = mocker.spy(task.localization, "sample")

    def tick() -> None:
        clock.return_value += 0.02
        feedback(
            c,
            # Track the ramp in position, then remain stationary. The learned
            # targets encode torque and are not measured joint positions.
            q if stand.blend_step is not None else np.asarray(sent[-1].q) if sent else start,
            stamp=clock.return_value - 9,
            speed=0,
            position=(0, 0, -0.50),
        )
        if stand.step == 434:
            c.g1_imu.transport.publish(
                Imu(
                    ts=clock.return_value - 9,
                    frame_id="pelvis",
                    orientation=Quaternion(*Rotation.from_euler("y", 8.96, degrees=True).as_quat()),
                )
            )
        loop._tick()
        assert not task.fault_reason, task.status()

    for _ in range(55):
        tick()
    assert not sent and not task.can_command()
    assert task.status()["preview"]["direct_activation"]
    assert task.status()["preview"]["activation_blocked"] is None
    assert c.task_invoke("holosoma", "activate"), task.status()
    assert not c.task_invoke("holosoma", "activate")
    sample.reset_mock()
    for _ in range(task.preview.stand.steps + 1):
        tick()
    np.testing.assert_allclose(sent[0].q, start, atol=1e-6)
    np.testing.assert_allclose(sent[-1].q, q, atol=1e-6)
    assert not c.task_invoke("holosoma", "engage_policy")
    sample.assert_not_called()
    assert task.preview.stand.stage == "holding"
    tick()
    assert task.status()["preview"]["stage"] == "blending"
    for _ in range(task.preview.stand.blend_steps + 1):
        tick()
    assert task.status()["preview"]["stage"] == "tracking"
