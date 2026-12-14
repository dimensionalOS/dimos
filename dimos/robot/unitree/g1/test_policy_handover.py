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

"""Ownership transfer through the real tick/router/publisher, with inference mocked."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import hashlib
from pathlib import Path
import runpy
import threading
from types import SimpleNamespace
from unittest.mock import PropertyMock

import numpy as np
import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.humanoid_gpt.constants import DEFAULT_QPOS, TRACK_KD, TRACK_KP
from dimos.control.tick_loop import TickLoop
from dimos.core.introspection.module.info import describe_parameters
from dimos.hardware.hardware_module import Mount
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.policy_handover import SimulatorHandoverEvidence
from dimos.robot.unitree.g1.support import G1SupportState
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator, G1MotorCoordinator
from dimos.spec.actions import Action
from dimos.teleop.webxr.controller_types import Buttons


@pytest.fixture
def rig(mocker, tmp_path):
    clock = mocker.patch("time.perf_counter", return_value=10.0)
    mocker.patch("time.monotonic", side_effect=lambda: clock.return_value)
    mocker.patch("time.time", side_effect=lambda: 1000 + clock.return_value)
    mocker.patch.object(TickLoop, "start")
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    model = tmp_path / "model.onnx"
    model.touch()
    pipeline = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.SonicPipeline"
    ).return_value
    pipeline.step.return_value = DEFAULT_QPOS[7:].copy()
    pipeline.snapshot.return_value = {}
    tracker = mocker.Mock()
    tracker.get_inputs.return_value = [SimpleNamespace(name="obs", shape=[1, 16, 136])]
    tracker.run.return_value = [np.zeros((1, 29), dtype=np.float32)]
    walker = mocker.Mock()
    walker.run.return_value = [np.zeros((1, 12), dtype=np.float32)]
    mocker.patch("dimos.control.humanoid_gpt.policy.session", side_effect=[tracker, walker])
    c = G1MotorCoordinator(
        instance_name="main/ControlCoordinator",
        tick_rate=50,
        connections=[
            G1WholeBodyConnectionConfig(joint_commands={n: PD_INTERFACES for n in G1_JOINT_NAMES})
        ],
        tasks=[
            TaskConfig(
                name="control",
                type="g1_sonic_wbc",
                joint_names=G1_JOINT_NAMES,
                auto_start=True,
                params={
                    "simulation": True,
                    "auto_arm": True,
                    "auto_dry_run": False,
                    "default_ramp_seconds": 0,
                    "encoder_onnx": model,
                    "decoder_onnx": model,
                    "planner_onnx": model,
                },
            )
        ],
        standby_tasks=[
            TaskConfig(
                name="hgpt",
                type="g1_humanoid_gpt",
                joint_names=G1_JOINT_NAMES,
                params={"simulation": True, "model_directory": tmp_path},
            )
        ],
    )
    for port in [*c.inputs, *c.outputs]:
        c.set_transport(port, LocalTransport())
    sent = []
    records = []
    unsubscribe = c.g1_motor_command.subscribe(sent.append)
    unsubscribe_records = c.policy_command_record.subscribe(records.append)
    try:
        c.start()
        for _ in range(20):
            clock.return_value += 0.02
            c.g1_joint_state.transport.publish(
                JointState(
                    ts=1000 + clock.return_value,
                    name=G1_JOINT_NAMES,
                    position=DEFAULT_QPOS[7:].tolist(),
                    velocity=[0.0] * 29,
                )
            )
            c.g1_imu.transport.publish(Imu())
            c._tick_loop._tick()
        yield SimpleNamespace(
            c=c,
            clock=clock,
            tracker=tracker,
            walker=walker,
            source=c.get_task("control"),
            sent=sent,
            records=records,
            pipeline=pipeline,
        )
    finally:
        unsubscribe()
        unsubscribe_records()
        c.stop()


def queue(rig, **changes):
    evidence = SimulatorHandoverEvidence(
        captured_at=rig.clock.return_value,
        reference_qpos=tuple(DEFAULT_QPOS),
        root_height=float(DEFAULT_QPOS[2]),
        root_speed=0,
        left_support_n=150,
        right_support_n=150,
        nonfoot_contact_n=0,
    )
    rig.c.queue_simulator_handover("hgpt", replace(evidence, **changes))


def tick(rig):
    rig.clock.return_value += 0.02
    rig.c._tick_loop._tick()


def test_transfer_publishes_once_then_routes_controls_to_new_owner(rig):
    c = rig.c
    before = len(rig.sent)
    queue(rig)
    assert c.list_tasks() == ["control"]
    assert not rig.tracker.run.called
    assert c.task_invoke("control", "status")["control_state"] == "control"
    tick(rig)
    status = c.policy_handover_status()
    assert status["state"] == "committed", status
    assert status["primed_frames"] == 16
    assert status["active_policy"] == "g1_humanoid_gpt"
    assert len(rig.sent) == before + 1
    assert rig.sent[-1].kp == pytest.approx(TRACK_KP)
    assert rig.sent[-1].kd == pytest.approx(TRACK_KD)
    assert rig.tracker.run.call_count == 1
    assert c.get_task("control") is not rig.source
    assert not rig.source.is_active()
    assert rig.source.status()["fault_reason"] is None
    assert c.task_invoke("control", "status")["reference_mode"] == "hold"
    assert "set_mode" in c.describe_task("control")["commands"]
    assert c.control_history_status()["frames"] == 1
    assert [r.policy_type for r in rig.records] == ["g1_sonic_wbc"] * before + ["g1_humanoid_gpt"]
    assert rig.records[-1].task == "control"
    assert rig.records[-1].epoch == 1
    assert rig.records[-2].epoch == 0
    assert len({r.session for r in rig.records}) == 1
    for sequence, (record, command) in enumerate(zip(rig.records, rig.sent, strict=True), 1):
        assert record.sequence == sequence
        assert record.ts == command.timestamp
        assert record.command_sha256 == hashlib.sha256(command.lcm_encode()).hexdigest()
    c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    tick(rig)
    assert c.task_invoke("control", "status")["reference_mode"] == "walk"
    assert rig.walker.run.call_count == 1
    assert rig.pipeline.step.call_count == before  # 19 source steps + transfer step
    c.set_estop(True)
    tick(rig)
    assert len(rig.sent) == before + 2


@pytest.mark.parametrize(
    "change,reason",
    [
        ({"left_support_n": 0}, "both feet"),
        ({"nonfoot_contact_n": 5}, "contact load"),
        ({"captured_at": 0}, "stale"),
        ({"root_speed": 0.2}, "entry_root_speed"),
    ],
)
def test_rejected_evidence_leaves_source_and_its_command_intact(rig, change, reason):
    queue(rig, **change)
    before = len(rig.sent)
    tick(rig)
    assert rig.c.policy_handover_status()["state"] == "rejected"
    assert reason in rig.c.policy_handover_status()["reason"]
    assert rig.c.get_task("control") is rig.source
    assert len(rig.sent) == before + 1
    assert rig.sent[-1].q == pytest.approx(DEFAULT_QPOS[7:])
    assert not rig.tracker.run.called
    assert rig.records[-1].policy_type == "g1_sonic_wbc"
    assert rig.records[-1].epoch == 0


@pytest.mark.parametrize("action", ["drive", "arm", "dry_run", "stop", "rpc", "reset"])
def test_operator_mutation_cancels_pending_transfer(rig, action):
    queue(rig)
    if action == "drive":
        rig.c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    elif action == "arm":
        rig.c.set_activated(False)
    elif action == "dry_run":
        rig.c.set_dry_run(True)
    elif action == "reset":
        rig.c.reset_runtime_state()
    elif action == "rpc":
        rig.c.task_invoke("control", "stop_motion")
    else:
        rig.c.set_estop(True)
    tick(rig)
    assert rig.c.policy_handover_status()["state"] == "cancelled"
    assert rig.c.get_task("control") is rig.source
    assert not rig.tracker.run.called


@pytest.mark.parametrize("failure", ["inference", "jump", "slow"])
def test_bad_candidate_does_not_replace_source(rig, failure):
    if failure == "inference":
        rig.tracker.run.side_effect = RuntimeError("candidate failed")
    elif failure == "jump":
        # Within joint limits, but beyond the 0.2rad transfer threshold.
        action = np.zeros((1, 29), np.float32)
        action[0, 19] = 2
        rig.tracker.run.return_value = [action]
    else:

        def delayed(*args, **kwargs):
            rig.clock.return_value += 0.06
            return [np.zeros((1, 29), np.float32)]

        rig.tracker.run.side_effect = delayed
    queue(rig)
    before = len(rig.sent)
    tick(rig)
    assert rig.c.policy_handover_status()["state"] == "rejected"
    assert rig.c.get_task("control") is rig.source
    assert len(rig.sent) == before + (0 if failure == "slow" else 1)
    assert rig.source.status()["fault_reason"] is None


def test_failed_publication_never_switches_or_double_publishes(rig, mocker):
    queue(rig)
    before = len(rig.sent)
    publish = mocker.patch.object(
        rig.c.g1_motor_command, "publish", side_effect=RuntimeError("link failed")
    )
    tick(rig)
    publish.assert_called_once()
    assert len(rig.sent) == before
    assert len(rig.records) == before
    assert rig.c.get_task("control") is rig.source
    assert rig.c.policy_handover_status()["state"] == "fault"
    assert rig.c.control_history_status()["frames"] == 0
    assert "delivery uncertain" in rig.source.status()["fault_reason"]
    tick(rig)
    publish.assert_called_once()


def test_estop_during_inference_finishes_fenced_and_never_resumes(rig):
    entered, finish = threading.Event(), threading.Event()

    def infer(*args, **kwargs):
        entered.set()
        assert finish.wait(5)
        return [np.zeros((1, 29), np.float32)]

    rig.tracker.run.side_effect = infer
    queue(rig)
    with ThreadPoolExecutor(max_workers=2) as pool:
        step = pool.submit(tick, rig)
        try:
            assert entered.wait(5)
            stop = pool.submit(rig.c.set_estop, True)
        finally:
            finish.set()
        step.result(timeout=5)
        assert stop.result(timeout=5)
    count = len(rig.sent)
    tick(rig)
    assert len(rig.sent) == count
    assert rig.c.task_invoke("control", "status")["control_state"] == "fault"


def test_stopping_closes_source_and_standby_models(rig):
    candidate = rig.c._standby["hgpt"].task
    rig.c.stop()
    assert not rig.source.is_active()
    assert not candidate.is_active()
    assert candidate.tracker is None
    rig.pipeline.close.assert_called_once()


def test_source_removed_before_publication_cannot_commit_candidate(rig):
    queue(rig)
    assert rig.c.remove_task("control")
    tick(rig)
    assert rig.c.policy_handover_status()["state"] == "cancelled"
    assert rig.c.list_tasks() == []
    assert not rig.source.is_active()
    assert not rig.tracker.run.called
    rig.pipeline.close.assert_called_once()


def test_declared_effort_gate_detects_gain_change_with_identical_target(rig, mocker):
    # Measured joints differ from the still-continuous motor target, so changing
    # stiffness alone changes requested torque. Position continuity is not enough.
    shifted = DEFAULT_QPOS[7:].copy()
    shifted[0] += 0.1
    rig.c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=shifted.tolist(), velocity=[0.0] * 29)
    )
    kp = TRACK_KP.copy()
    kp[0] = 1000
    mocker.patch("dimos.control.tasks.g1_humanoid_gpt_task.g1_humanoid_gpt_task.TRACK_KP", kp)
    queue(rig)
    tick(rig)
    assert rig.c.policy_handover_status()["state"] == "rejected"
    assert "requested_torque_jump_fraction" in rig.c.policy_handover_status()["reason"]
    assert rig.c.get_task("control") is rig.source


def publish_support(rig, **changes):
    sample = G1SupportState(
        ts=1000 + rig.clock.return_value,
        entity="main",
        root_height=float(DEFAULT_QPOS[2]),
        root_speed=0,
        quaternion_wxyz=(1, 0, 0, 0),
        left_support_n=150,
        right_support_n=150,
        nonfoot_contact_n=0,
    )
    sample = sample.model_copy(update=changes)
    rig.c.g1_support_state.transport.publish(sample)
    return sample


def test_operator_rpc_uses_measured_support_and_survives_neutral_heartbeats(rig):
    publish_support(rig)
    before = len(rig.sent)
    assert (
        describe_parameters(rig.c.request_policy_switch)[0]["choices_from"] == "list_policy_choices"
    )
    assert rig.c.list_policy_choices() == ["hgpt"]
    assert rig.c.request_policy_switch("hgpt")
    rig.c.twist_command.transport.publish(Twist())
    rig.c.teleop_buttons.transport.publish(Buttons())
    tick(rig)
    result = rig.c.policy_handover_status()
    assert result["state"] == "committed", result
    assert result["support"]["capture_age_ms"] == pytest.approx(20)
    assert len(rig.sent) == before + 1
    assert rig.c.list_policy_choices() == []
    assert rig.c.task_invoke("control", "status")["reference_mode"] == "hold"


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("missing", "No measured simulator support"),
        ("delayed_capture", "capture"),
        ("future_capture", "ahead"),
        ("expired", "stale"),
        ("repeated_capture", "duplicated"),
        ("airborne", "Both feet"),
        ("root_disagreement", "orientations disagree"),
        ("loaded", "contact load"),
        ("tracking", "Leave XR pose tracking"),
        ("wrong_robot", "another simulated robot"),
    ],
)
def test_operator_rpc_rejects_invalid_support_without_changing_owner(rig, mocker, fault, reason):
    if fault != "missing":
        changes = {
            "delayed_capture": {"ts": 1000 + rig.clock.return_value - 0.1},
            "future_capture": {"ts": 1000 + rig.clock.return_value + 0.1},
            "airborne": {"root_height": None, "reason": "Both feet need measured upward support"},
            "root_disagreement": {"quaternion_wxyz": (0, 0, 0, 1)},
            "loaded": {"nonfoot_contact_n": 5},
            "wrong_robot": {"entity": "other"},
        }.get(fault, {})
        sample = publish_support(rig, **changes)
        if fault == "repeated_capture":
            rig.c.g1_support_state.transport.publish(sample)
        if fault == "expired":
            rig.clock.return_value += 0.06
        if fault == "tracking":
            status = rig.source.status()
            mocker.patch.object(
                rig.source, "status", return_value={**status, "reference_source": "webxr"}
            )
    rig.c.request_policy_switch("hgpt")
    tick(rig)
    result = rig.c.policy_handover_status()
    assert result["state"] == "rejected", result
    assert reason in result["reason"]
    assert rig.c.get_task("control") is rig.source
    assert not rig.tracker.run.called


def test_delaying_joint_and_support_together_cannot_refresh_capture_age(rig):
    captured = 1000 + rig.clock.return_value + 0.02
    rig.clock.return_value += 0.12
    rig.c.g1_joint_state.transport.publish(
        JointState(
            ts=captured,
            name=G1_JOINT_NAMES,
            position=DEFAULT_QPOS[7:].tolist(),
            velocity=[0.0] * 29,
        )
    )
    publish_support(rig, ts=captured)
    status = rig.c.policy_handover_status()
    assert status["support"]["capture_age_ms"] == pytest.approx(0)
    assert status["support"]["host_capture_age_ms"] == pytest.approx(100)
    rig.c.request_policy_switch("hgpt")
    tick(rig)
    result = rig.c.policy_handover_status()
    assert result["state"] == "rejected"
    assert "host-clock age" in result["reason"]
    assert rig.c.get_task("control") is rig.source
    assert not rig.tracker.run.called


def test_provenance_failure_does_not_repeat_or_reject_completed_motor_transfer(rig, mocker):
    before = len(rig.sent)
    metadata = mocker.patch.object(
        rig.c.policy_command_record, "publish", side_effect=RuntimeError("recording link failed")
    )
    queue(rig)
    tick(rig)
    assert rig.c.policy_handover_status()["state"] == "committed"
    assert len(rig.sent) == before + 1
    assert len(rig.records) == before
    status = rig.c.policy_recording_status()
    assert status["commands_observed"] == before + 1
    assert status["metadata_publication_failures"] == 1
    assert status["last_error"] == "recording link failed"
    metadata.side_effect = rig.records.append
    tick(rig)
    assert rig.records[-1].sequence == before + 2
    assert rig.records[-1].policy_type == "g1_humanoid_gpt"
    assert rig.c.policy_recording_status()["metadata_publication_failures"] == 1
    assert rig.c.policy_recording_status()["last_error"] is None


def test_recreated_policy_starts_a_new_recording_epoch(rig):
    last = rig.records[-1]
    assert rig.c.remove_task("control")
    config = rig.c.config.tasks[0]
    replacement = rig.c._create_task_from_config(config)
    assert rig.c.add_task(replacement, task_type=config.type, stream_bind=config.stream_bind)
    rig.c.task_invoke(replacement.name, "start")
    tick(rig)
    assert len(rig.records) == last.sequence + 1
    record = rig.records[-1]
    assert record.epoch == last.epoch + 1
    assert record.session == last.session
    assert record.policy_type == last.policy_type


@pytest.fixture
def recording(rig, mocker, tmp_path):
    mocker.patch("dimos.sim2.scene.SpawnMounts.__getattr__", return_value=Mount("main", "main"))
    mocker.patch(
        "dimos.utils.data._get_stored_data", side_effect=AssertionError("unexpected asset load")
    )
    recorder_type = runpy.run_path(
        str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py")
    )["G1SonicRecorder"]
    path = tmp_path / "handover.db"
    recorder = recorder_type(
        db_path=path,
        record_tf=False,
        poseless_streams=["motor_command", "policy_command_record", "status", "support_state"],
    )
    for name in recorder.inputs:
        if name != "tf":
            recorder.set_transport(name, LocalTransport())
    recorder.set_transport("motor_command", rig.c.g1_motor_command.transport)
    recorder.set_transport("policy_command_record", rig.c.policy_command_record.transport)
    events = {}
    try:
        recorder.start()
        for name in ("motor_command", "policy_command_record"):
            stream = recorder.store.streams[name]
            event = events[name] = threading.Event()
            append = stream.append

            def observed(*args, _append=append, _event=event, **kwargs):
                result = _append(*args, **kwargs)
                _event.set()
                return result

            mocker.patch.object(stream, "append", side_effect=observed)
        yield SimpleNamespace(recorder=recorder, path=path, events=events)
    finally:
        recorder.stop()


def test_normal_recorder_preserves_exact_command_policy_join_across_transfer(rig, recording):
    first = len(rig.sent)
    for i in range(3):
        for event in recording.events.values():
            event.clear()
        if i == 1:
            queue(rig)
        tick(rig)
        assert all(event.wait(5) for event in recording.events.values())
    with SqliteStore(path=recording.path, read_only=True) as db:
        commands = list(db.streams["motor_command"])
        records = list(db.streams["policy_command_record"])
        assert len(commands) == len(records) == 3
        assert [r.data.policy_type for r in records] == [
            "g1_sonic_wbc",
            "g1_humanoid_gpt",
            "g1_humanoid_gpt",
        ]
        assert [r.data.epoch for r in records] == [0, 1, 1]
        for i, (command, record) in enumerate(zip(commands, records, strict=True)):
            assert record.data.sequence == first + i + 1
            assert record.ts == command.ts == command.data.timestamp
            assert (
                record.data.command_sha256 == hashlib.sha256(command.data.lcm_encode()).hexdigest()
            )


def test_context_before_policy_registration_is_empty_and_rejects_motion() -> None:
    coordinator = G1Dex1MotorCoordinator()
    try:
        context = coordinator.action_context()
        assert context.state == "waiting"
        assert context.offers == () and context.current is None
        with pytest.raises(ValueError, match="does not supply contextual actions"):
            coordinator.start_action(Action(verb="pick", target="tote_sand"), context.revision)
    finally:
        coordinator.stop()
