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

"""Policy inputs use the moving pelvis link, not its offset inertial frame."""

import importlib.util
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.control.holosoma.policy import JOINT_NAMES, KEYPOINT_NAMES, KeypointPoses, MotorTargets
from dimos.control.sonic import models as sonic_models
from dimos.control.sonic.sonic_pipeline import ONNX_TO_DDS
from dimos.evals.agents import g1_tracker
from dimos.evals.agents.g1_tracker import (
    Policy,
    State,
    TrackerSubject,
    command_transfer,
    perturb_root,
    read_state,
)
from dimos.evals.environments.g1_tracking import (
    DenseMotion,
    RootErrorConfig,
    TrackingArrival,
    TrackingConfig,
    TrackingEnvironment,
    TrackingRun,
)
from dimos.evals.environments.lib.arrival import ArrivalLimits
from dimos.memory.store.sqlite import SqliteStore


@pytest.fixture
def root_history():
    return [
        State(
            np.zeros(29),
            np.zeros(29),
            Rotation.from_euler("z", 0.3).as_quat(scalar_first=True),
            np.zeros(3),
            np.array([1.0 + frame * 0.02, 2, 0.8]),
            np.array([1.0, 0, 0]),
        )
        for frame in range(8)
    ]


@pytest.mark.parametrize("kind", ["bias", "drift", "heading", "dropout", "relocalization"])
def test_root_errors_preserve_identical_prefix_and_physical_state(root_history, kind):
    config = RootErrorConfig(kind=kind, start_frame=2, duration_frames=3)
    sample, phase = perturb_root(root_history, 1, config)
    assert sample is root_history[1] and phase == "baseline"
    physical = root_history[2].position.copy()
    perturb_root(root_history, 2, config)
    np.testing.assert_array_equal(root_history[2].position, physical)


def test_translation_drift_carries_consistent_velocity_and_then_fixed_bias(root_history):
    config = RootErrorConfig(
        kind="drift", start_frame=2, duration_frames=2, translation_m=(0.04, 0, 0)
    )
    for frame, bias, speed, phase in [
        (2, 0.02, 2.0, "drifting"),
        (3, 0.04, 2.0, "biased"),
        (4, 0.04, 1.0, "biased"),
    ]:
        sample, observed_phase = perturb_root(root_history, frame, config)
        np.testing.assert_allclose(sample.position - root_history[frame].position, [bias, 0, 0])
        np.testing.assert_allclose(sample.velocity, [speed, 0, 0])
        assert observed_phase == phase


def test_root_dropout_does_not_leak_truth_translation_into_sparse_fk(root_history):
    config = RootErrorConfig(kind="dropout", start_frame=2, duration_frames=3)
    for frame in (2, 4):
        sample, phase = perturb_root(root_history, frame, config)
        assert not sample.root_valid and phase == "dropout"
        np.testing.assert_array_equal(sample.position, root_history[1].position)
        np.testing.assert_array_equal(sample.quat, root_history[frame].quat)
        np.testing.assert_array_equal(sample.velocity, np.zeros(3))
    sample, phase = perturb_root(root_history, 5, config)
    assert sample is root_history[5] and phase == "restored" and sample.root_valid


def test_relocalization_rotates_pose_and_world_velocity_about_onset(root_history):
    config = RootErrorConfig(
        kind="relocalization", start_frame=2, heading_rad=np.pi / 2, translation_m=(0.3, 0, 0)
    )
    sample, _ = perturb_root(root_history, 3, config)
    np.testing.assert_allclose(sample.position, [1.32, 2.04, 0.8])
    np.testing.assert_allclose(sample.velocity, [0, 1, 0], atol=1e-12)
    assert Rotation.from_quat(sample.quat, scalar_first=True).as_euler("xyz")[2] == pytest.approx(
        0.3 + np.pi / 2
    )


@pytest.mark.parametrize("kind", ["bias", "heading"])
def test_root_bias_affects_only_the_declared_channel(root_history, kind):
    config = RootErrorConfig(kind=kind, start_frame=2)
    sample, _ = perturb_root(root_history, 3, config)
    np.testing.assert_array_equal(sample.velocity, root_history[3].velocity)
    np.testing.assert_allclose(
        sample.position - root_history[3].position, [0.05, 0, 0] if kind == "bias" else [0, 0, 0]
    )
    yaw = Rotation.from_quat(sample.quat, scalar_first=True).as_euler("xyz")[2]
    assert yaw == pytest.approx(0.4 if kind == "heading" else 0.3)


@pytest.mark.parametrize(
    "policy,kind,message",
    [("sonic", "bias", "Global checkpoint"), ("holosoma_global_mocap", "dropout", "pose validity")],
)
def test_root_error_cases_reject_unsupported_policy_before_physics(policy, kind, message):
    environment = TrackingEnvironment(root_error=RootErrorConfig(kind=kind))
    try:
        with pytest.raises(ValueError, match=message):
            TrackerSubject(policy=policy).preflight(environment)
    finally:
        environment.stop()


@pytest.mark.parametrize(
    "settings,message",
    [
        ({"root_delay_frames": 1}, "exclude delay"),
        ({"frames": 150}, "post-event"),
        ({"root_error": {"kind": "bias", "translation_m": [np.nan, 0, 0]}}, "finite"),
    ],
)
def test_ambiguous_or_unobservable_root_protocol_is_rejected(settings, message):
    with pytest.raises(ValueError, match=message):
        TrackingConfig(**{"root_error": RootErrorConfig(kind="bias"), **settings})


@pytest.mark.parametrize(
    "options,settings,message",
    [
        ({"policy": "sonic"}, {}, "requires HGPT"),
        ({"handover_to": "sonic"}, {}, "without a policy handover"),
        ({}, {"frames": 200}, "three seconds"),
        ({}, {"root_delay_frames": 1}, "delayed-root"),
        ({}, {"motion_provenance": {"walk_frame": 150}}, "requires walk_frame=150"),
        ({}, {"motion_provenance": {"joint_target_limits": "plant"}}, "joint_target_limits=plant"),
    ],
)
def test_walk_transition_rejects_incompatible_cases(options, settings, message):
    environment = TrackingEnvironment(**settings)
    try:
        with pytest.raises(ValueError, match=message):
            TrackerSubject(**{"policy": "humanoid_gpt", "walk_frame": 100, **options}).preflight(
                environment
            )
    finally:
        environment.stop()


@pytest.mark.parametrize("error", [0.0, 0.025])
def test_subject_scores_measured_endpoint_and_settling_at_the_physics_boundary(
    tmp_path, mocker, error
):
    bodies_xml = "".join(
        f'<body name="main/{KEYPOINT_NAMES[i] if i < 6 else name}" pos="0 0 0.8">'
        f'<joint name="main/{name}"/><geom type="sphere" size="0.01" mass="1"/>'
        "</body>"
        for i, name in enumerate(JOINT_NAMES)
    )
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><option timestep="0.002" gravity="0 0 0"/>'
        f"<worldbody>{bodies_xml}</worldbody></mujoco>"
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    bodies = tuple(range(1, 7))
    frames = 5
    motion = DenseMotion(
        tmp_path / "unused.npz",
        np.zeros((frames, 29)),
        np.zeros((frames, 29)),
        np.repeat(data.xpos[list(bodies)][None], frames, axis=0),
        np.repeat(data.xquat[list(bodies)][None], frames, axis=0),
        KEYPOINT_NAMES,
    )
    zeros = np.zeros(29)
    policy = Policy(lambda *_: MotorTargets(zeros, zeros, zeros, zeros, zeros), lambda: None, {})
    mocker.patch.object(g1_tracker, "load_policy", return_value=policy)
    mocker.patch.object(g1_tracker, "arm_contacts", return_value=[])
    backend = mocker.Mock(model=model, data=data)

    # Real body transforms and velocities, deterministic clock, no policy weights.
    def advance(steps, commands):
        data.time += steps * model.opt.timestep
        mujoco.mj_forward(model, data)

    backend.advance.side_effect = advance
    endpoint = TrackingArrival(
        body_names=("left_wrist_yaw_link",),
        positions=((error, 0.0, 0.8),),
        orientations=((1.0, 0.0, 0.0, 0.0),),
        start_frame=1,
        reference_finished_frame=2,
        limits=ArrivalLimits(0.015, 0.1, 0.03, 0.1, 0.02, 0.06),
    )
    artifacts = {name: tmp_path / f"{name}.json" for name in ("manifest", "metrics")}
    artifacts["manifest"].write_text("{}")
    with SqliteStore(path=tmp_path / "recording.db") as store:
        env = TrackingRun(
            mcp_url="",
            streams=(),
            artifacts=artifacts,
            backend=backend,
            motion=motion,
            store=store,
            settings=TrackingConfig(frames=frames, arrival=endpoint),
            joint_q=model.jnt_qposadr,
            joint_v=model.jnt_dofadr,
            body_ids=bodies,
            velocity_bounds=np.tile([-30.0, 30.0], (29, 1)),
        )
        TrackerSubject().run("physical arrival", env, tmp_path, timeout_s=10)
        rows = [entry.data for entry in store.streams["tracking"]]
    metrics = json.loads(artifacts["metrics"].read_text())
    assert metrics["arrival_required"] is True
    assert rows[0]["arrival"] is None
    assert rows[1]["arrival"]["reason"] == "reference is still advancing"
    assert rows[2]["arrival"]["state"] == "waiting"
    assert metrics["final_arrival_sample"]["position_errors"] == pytest.approx([error])
    assert metrics["arrival"]["state"] == ("arrived" if error == 0 else "failed")
    assert (metrics["failure"] is None) == (error == 0)
    assert backend.advance.call_count == (frames if error == 0 else frames - 1)


def test_root_velocity_is_at_pelvis_origin_and_gyro_uses_link_axes():
    model = mujoco.MjModel.from_xml_string("""
    <mujoco><worldbody><body name="pelvis">
      <freejoint/>
      <inertial pos="0.1 0.02 -0.07" quat="0.70710678 0.70710678 0 0"
                mass="5" diaginertia="0.2 0.3 0.4"/>
      <geom type="box" size="0.1 0.1 0.1"/>
    </body></worldbody></mujoco>""")
    data = mujoco.MjData(model)
    data.qpos[:3] = [2, 3, 0.8]
    data.qpos[3:7] = Rotation.from_euler("zyx", [0.4, -0.2, 0.3]).as_quat(scalar_first=True)
    data.qvel[:] = [0.2, -0.3, 0.4, 1, 2, 3]
    empty = np.array([], dtype=np.int32)

    state = read_state(model, data, empty, empty, model.body("pelvis").id)

    np.testing.assert_allclose(state.velocity, [0.2, -0.3, 0.4], atol=1e-14)
    np.testing.assert_allclose(state.gyro, [1, 2, 3], atol=1e-14)
    np.testing.assert_allclose(state.position, [2, 3, 0.8], atol=1e-14)
    np.testing.assert_allclose(state.quat, data.qpos[3:7], atol=1e-14)


def test_coordinator_odometry_uses_child_frame_twist_not_native_world_velocity():
    state = State(
        q=np.zeros(29),
        dq=np.zeros(29),
        quat=Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True),
        gyro=np.array([1.0, 2.0, 3.0]),
        position=np.array([2.0, 3.0, 0.8]),
        velocity=np.array([-0.2, 0.3, 0.4]),
    )

    message = state.odometry(ts=12.0, frame_id="episode", child_frame_id="pelvis")

    np.testing.assert_allclose(tuple(message.linear_velocity), [0.3, 0.2, 0.4], atol=1e-14)
    np.testing.assert_allclose(tuple(message.angular_velocity), [1, 2, 3])
    np.testing.assert_allclose(tuple(message.position), [2, 3, 0.8])
    np.testing.assert_allclose(
        Rotation.from_quat(tuple(message.orientation)).apply(tuple(message.linear_velocity)),
        state.velocity,
        atol=1e-14,
    )
    assert (message.ts, message.frame_id, message.child_frame_id) == (12.0, "episode", "pelvis")


@pytest.mark.parametrize("policy", ["sonic", "humanoid_gpt", "holosoma_local"])
def test_sparse_comparison_rejects_unsupported_policy_before_environment_start(policy):
    environment = TrackingEnvironment()
    try:
        with pytest.raises(ValueError, match="require a Holosoma Global subject"):
            TrackerSubject(policy=policy, reference_mode="three_point").preflight(environment)
    finally:
        environment.stop()


@pytest.fixture
def transfer_plant():
    bodies = "".join(
        f'<body><joint name="main/{name}" actuatorfrcrange="-10 10"/>'
        '<geom type="sphere" size="0.01" mass="1"/></body>'
        for name in JOINT_NAMES
    )
    return mujoco.MjModel.from_xml_string(f"<mujoco><worldbody>{bodies}</worldbody></mujoco>")


def test_transfer_detects_gain_and_damping_jump_even_when_position_target_is_unchanged(
    transfer_plant,
):
    state = State(
        np.zeros(29), np.ones(29), np.array([1.0, 0, 0, 0]), np.zeros(3), np.zeros(3), np.zeros(3)
    )
    old = MotorTargets(np.ones(29), np.zeros(29), np.zeros(29), np.full(29, 10.0), np.full(29, 2.0))
    new = MotorTargets(np.ones(29), np.zeros(29), np.zeros(29), np.full(29, 30.0), np.full(29, 3.0))

    result = command_transfer(old, new, old, state, transfer_plant)

    assert result["target_jump_rad"] == 0
    assert result["previous"]["requested_torque"] == [8.0] * 29
    assert result["incoming"]["requested_torque"] == [27.0] * 29
    assert result["requested_torque_jump_fraction"] == 1.9
    assert result["limited_torque_jump_fraction"] == 0.2
    assert result["source_continuation_torque_jump_fraction"] == 0


def test_preloaded_sonic_candidate_starts_at_transfer_reference_not_clip_beginning(
    tmp_path, mocker
):
    joints = np.arange(145).reshape(5, 29).astype(float)
    rotations = np.tile([1.0, 0, 0, 0], (5, 1, 1))
    motion = DenseMotion(
        tmp_path / "unused.npz", joints, joints + 1, np.zeros((5, 1, 3)), rotations, ("pelvis",)
    )
    env = mocker.Mock(spec=TrackingRun, motion=motion)
    mocker.patch.object(sonic_models, "setup_models")
    mocker.patch.object(sonic_models, "sonic_model_directory", return_value=tmp_path)
    mocker.patch.object(sonic_models, "MODEL_FILES", [])
    pipeline = mocker.patch.object(g1_tracker, "SonicPipeline").return_value

    policy = g1_tracker.load_policy("sonic", env, start_frame=2)
    try:
        clip = pipeline.play_clip.call_args.args[0]
        np.testing.assert_array_equal(clip.joint_pos, joints[2:, ONNX_TO_DDS])
        np.testing.assert_array_equal(clip.joint_vel, (joints + 1)[2:, ONNX_TO_DDS])
        assert clip.timesteps == 3
    finally:
        policy.close()
    pipeline.close.assert_called_once_with()


def test_failed_candidate_loading_closes_source_without_advancing_physics(tmp_path, mocker):
    env = mocker.Mock(spec=TrackingRun, backend=mocker.Mock())
    env.backend.model.opt.timestep = 0.001
    source = Policy(mocker.Mock(), mocker.Mock(), {})
    load = mocker.patch.object(
        g1_tracker, "load_policy", side_effect=[source, ValueError("bad model")]
    )

    with pytest.raises(ValueError, match="bad model"):
        TrackerSubject(policy="sonic", handover_to="holosoma_local").run(
            "", env, tmp_path, timeout_s=10
        )

    assert load.call_count == 2
    source.close.assert_called_once_with()
    source.step.assert_not_called()
    env.backend.advance.assert_not_called()


@pytest.mark.parametrize(
    "options,reason",
    [
        ({"handover_to": "sonic"}, "different source"),
        ({"handover_to": "holosoma_local", "handover_frame": 324}, "physics frames"),
        ({"handover_to": "holosoma_local", "handover_history": "executed"}, "only for HGPT"),
    ],
)
def test_invalid_transfer_is_rejected_before_loading_models(options, reason):
    environment = TrackingEnvironment()
    try:
        with pytest.raises(ValueError, match=reason):
            TrackerSubject(policy="sonic", **options).preflight(environment)
    finally:
        environment.stop()


@pytest.mark.parametrize(
    "policy_name",
    [
        "sonic",
        "humanoid_gpt",
        "holosoma_local",
        "holosoma_global_mocap",
        "holosoma_global_superodom",
    ],
)
@pytest.mark.parametrize("limit,force,advances", [(1.0, 1.01, 0), (1.0, 1.0, 2), (None, 1.01, 2)])
@pytest.mark.parametrize(
    "target_limits,expected_target,expected_effort,expected_velocity",
    [("native", 2.0, 0.0, 0.0), ("plant", 1.0, 0.0, 0.0), ("preserve_pd", 1.0, 10.0, 5.0)],
)
def test_contact_cutoff_and_joint_limits_control_actual_motor_writes(
    tmp_path,
    mocker,
    transfer_plant,
    policy_name,
    limit,
    force,
    advances,
    target_limits,
    expected_target,
    expected_effort,
    expected_velocity,
):
    model = transfer_plant
    model.body_pos[1:, 2] = 0.8
    model.jnt_limited[:] = True
    model.jnt_range[:] = [-1.0, 1.0]
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    bodies = tuple(range(1, 7))
    motion = DenseMotion(
        tmp_path / "unused.npz",
        np.zeros((2, 29)),
        np.zeros((2, 29)),
        np.repeat(data.xpos[list(bodies)][None], 2, axis=0),
        np.repeat(data.xquat[list(bodies)][None], 2, axis=0),
        KEYPOINT_NAMES,
    )
    command = MotorTargets(
        np.full(29, 2.0), np.zeros(29), np.zeros(29), np.full(29, 20.0), np.full(29, 2.0)
    )
    policy = Policy(mocker.Mock(return_value=command), mocker.Mock(), {})
    mocker.patch.object(g1_tracker, "load_policy", return_value=policy)
    mocker.patch.object(g1_tracker, "arm_contacts", return_value=[{"normal_force_n": force}])
    backend = mocker.Mock(model=model, data=data)
    artifacts = {name: tmp_path / f"{name}.json" for name in ("manifest", "metrics")}
    artifacts["manifest"].write_text("{}")
    with SqliteStore(path=tmp_path / "recording.db") as store:
        env = TrackingRun(
            mcp_url="",
            streams=(),
            artifacts=artifacts,
            backend=backend,
            motion=motion,
            store=store,
            settings=TrackingConfig(frames=2),
            joint_q=model.jnt_qposadr,
            joint_v=model.jnt_dofadr,
            body_ids=bodies,
            velocity_bounds=np.tile([-30.0, 30.0], (29, 1)),
        )
        TrackerSubject(
            policy=policy_name, arm_contact_limit_n=limit, joint_target_limits=target_limits
        ).run("contact cutoff", env, tmp_path, timeout_s=10)
        rows = [record.data for record in store.streams["tracking"]]
    metrics = json.loads(artifacts["metrics"].read_text())
    assert backend.advance.call_count == advances
    assert [call.args[1][0].position for call in backend.advance.call_args_list] == [
        (expected_target,) * 29
    ] * advances
    assert [call.args[1][0].effort for call in backend.advance.call_args_list] == [
        (expected_effort,) * 29
    ] * advances
    assert [call.args[1][0].velocity for call in backend.advance.call_args_list] == [
        (expected_velocity,) * 29
    ] * advances
    assert rows[-1]["target_velocity"] == [expected_velocity] * 29
    assert metrics["failure"] == ("arm contact cutoff" if advances == 0 else None)
    assert metrics["arm_contact_limit_n"] == limit
    assert rows[-1]["arm_contact_force_n"] == force
    assert rows[-1]["raw_target"] == [2.0] * 29
    assert rows[-1]["target"] == [expected_target] * 29
    assert rows[-1]["feedforward_effort"] == [expected_effort] * 29
    assert len(rows) == max(1, advances)
    policy.close.assert_called_once_with()


@pytest.mark.parametrize(
    "response,sparse,kinematic_calls",
    [("latched_joint_hold", False, 1), ("latched_sparse_hold", True, 4)],
)
def test_root_loss_hold_captures_measured_joints_and_stays_latched_when_pose_returns(
    tmp_path, mocker, response, sparse, kinematic_calls
):
    motion = DenseMotion(
        tmp_path / "unused.npz",
        np.zeros((3, 29)),
        np.zeros((3, 29)),
        np.zeros((3, 6, 3)),
        np.tile([1.0, 0, 0, 0], (3, 6, 1)),
        KEYPOINT_NAMES,
    )
    env = mocker.Mock(spec=TrackingRun, motion=motion)
    path = tmp_path / "unused.onnx"
    path.write_bytes(b"mocked native inference boundary")
    mocker.patch.object(g1_tracker.holosoma_models, "setup_models")
    mocker.patch.object(g1_tracker.holosoma_models, "model_path", return_value=path)
    tracker = mocker.patch.object(g1_tracker, "Holosoma").return_value
    tracker.contract.anchor_body = "pelvis"
    tracker.contract.reference_joint_velocity = "provided"
    tracker.native.lookahead_offsets = [0]
    tracker.load_reference.return_value.joint_vel.return_value = np.zeros(29)
    kinematics = mocker.patch.object(g1_tracker, "KeypointKinematics").return_value
    kinematics.world.return_value = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    policy = g1_tracker.load_policy(
        "holosoma_global_superodom",
        env,
        reference_mode="three_point",
        root_loss_response=response,
    )
    state = State(
        np.full(29, 0.1),
        np.zeros(29),
        np.array([1.0, 0, 0, 0]),
        np.zeros(3),
        np.array([2.0, 3.0, 0.8]),
        np.zeros(3),
    )
    policy.step(0, state, state)
    lost = g1_tracker.replace(state, root_valid=False)
    policy.step(1, state, lost)
    held, frame = tracker.set_reference.call_args.args
    assert frame == 0
    np.testing.assert_array_equal(held.joint_pos(100), np.full(29, 0.1))
    np.testing.assert_array_equal(held.joint_vel(100), np.zeros(29))
    assert tracker.step.call_args.kwargs["root"] is None
    assert ("keypoints" in tracker.step.call_args.kwargs) == sparse
    assert (tracker.set_reference.call_args.kwargs["sparse"] is not None) == sparse

    state.q[:] = 0.5
    policy.step(2, state, g1_tracker.replace(state, position=np.array([100.0, 200.0, 0.8])))
    assert tracker.set_reference.call_args.args[0] is held
    np.testing.assert_array_equal(held.joint_pos(100), np.full(29, 0.1))
    assert tracker.step.call_args.kwargs["root"] is None
    tracker.reset.assert_not_called()
    assert kinematics.world.call_count == kinematic_calls
    np.testing.assert_array_equal(kinematics.world.call_args.args[1], [2.0, 3.0, 0.8])
    assert policy.status() == {
        "phase": "root_hold",
        "root_loss_response": response,
        "entered_frame": 1,
        "root_pose_used": False,
        "root_measurement_available": True,
    }
