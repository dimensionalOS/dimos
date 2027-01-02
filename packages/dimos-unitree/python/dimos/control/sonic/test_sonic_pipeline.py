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
from concurrent.futures import Future
from types import SimpleNamespace
from typing import Any

import numpy as np
import onnxruntime as ort  # type: ignore[import-untyped]
import pytest

from dimos.control.sonic import preflight, sonic_onnx_runtime
from dimos.control.sonic.sonic_onnx_runtime import create_sonic_session
from dimos.control.sonic.sonic_pipeline import (
    DEFAULT_ANGLES_DDS,
    DEFAULT_HEIGHT,
    HISTORY_LEN,
    NUM_JOINTS,
    SMPL_JOINTS_OFFSET,
    WRIST_ONNX_INDICES,
    WRISTS_OFFSET,
    SonicPipeline,
    _transition_stages,
)
from dimos.control.sonic.streamed_motion import StreamedMotion
from dimos.robot.unitree.g1.control_safety import G1ControlError


@pytest.fixture
def velocity_pipeline(mocker: Any, request: Any) -> Iterator[SonicPipeline]:
    cpu_simulation = getattr(request, "param", False)
    provider = "CPUExecutionProvider" if cpu_simulation else "CUDAExecutionProvider"
    encoder = mocker.MagicMock()
    encoder.get_inputs.return_value = [SimpleNamespace(name="encoder", shape=[1, 1751])]
    encoder.get_providers.return_value = [provider]
    encoder.run.return_value = [np.zeros((1, 64), dtype=np.float32)]
    decoder = mocker.MagicMock()
    decoder.get_inputs.return_value = [SimpleNamespace(name="decoder", shape=[1, 994])]
    decoder.get_providers.return_value = [provider]
    decoder.run.return_value = [np.zeros((1, NUM_JOINTS), dtype=np.float32)]
    planner = mocker.MagicMock()
    planner.get_providers.return_value = [provider]
    qpos = np.tile(
        np.concatenate(([0.0, 0.0, DEFAULT_HEIGHT, 1.0, 0.0, 0.0, 0.0], DEFAULT_ANGLES_DDS)),
        (1, 44, 1),
    ).astype(np.float32)
    planner.run.return_value = [qpos, np.array([44])]
    mocker.patch.object(ort, "InferenceSession", side_effect=[encoder, decoder, planner])
    mocker.patch.object(ort, "preload_dlls")
    mocker.patch.object(
        ort,
        "get_available_providers",
        return_value=[provider],
    )
    pipeline = SonicPipeline(
        "encoder.onnx", "decoder.onnx", "planner.onnx", cpu_simulation=cpu_simulation
    )
    try:
        yield pipeline
    finally:
        pipeline.close()


@pytest.fixture
def planner_requests(velocity_pipeline: SonicPipeline, mocker: Any) -> Any:
    completed: Future[list[Any]] = Future()
    completed.set_result(velocity_pipeline._planner.run.return_value)
    return mocker.patch.object(
        velocity_pipeline._planner_executor, "submit", return_value=completed
    )


def _step(pipeline: SonicPipeline, *, measured_yaw: float = 0.0) -> None:
    pipeline.step(
        q_dds=DEFAULT_ANGLES_DDS,
        dq_dds=np.zeros(NUM_JOINTS, dtype=np.float32),
        base_quat_wxyz=np.array(
            [np.cos(measured_yaw / 2), 0.0, 0.0, np.sin(measured_yaw / 2)], dtype=np.float64
        ),
        gyro_body=np.zeros(3, dtype=np.float32),
        gravity_body=np.array([0.0, 0.0, -1.0], dtype=np.float32),
    )


def test_activation_seeds_gravity_from_imu_and_preserves_later_samples(
    velocity_pipeline, planner_requests
):
    pipeline = velocity_pipeline
    _step(pipeline)
    pipeline.reset()
    gravity = np.array([0.6, 0.0, -0.8], dtype=np.float32)
    pipeline.step(
        q_dds=DEFAULT_ANGLES_DDS,
        dq_dds=np.zeros(NUM_JOINTS, dtype=np.float32),
        base_quat_wxyz=np.array([3, 0, 1, 0]) / np.sqrt(10),
        gyro_body=np.zeros(3, dtype=np.float32),
        gravity_body=gravity,
    )
    expected = np.tile(gravity, (HISTORY_LEN, 1))
    np.testing.assert_array_equal(pipeline._obs_buffer[-expected.size :], expected.ravel())
    _step(pipeline)
    expected[-1] = [0, 0, -1]
    np.testing.assert_array_equal(pipeline._obs_buffer[-expected.size :], expected.ravel())


@pytest.mark.parametrize("mode", ["IDEL_SQUAT", "IDEL_KNEEL_TWO_LEGS", "IDEL_KNEEL"])
def test_static_floor_modes_request_zero_speed(velocity_pipeline, planner_requests, mode):
    velocity_pipeline.set_mode(mode)
    velocity_pipeline.set_velocity(0.3, 0.2, 0.0)
    for _ in range(120):
        _step(velocity_pipeline)

    inputs = planner_requests.call_args.args[2]
    assert inputs["target_vel"].item() == 0.0
    assert inputs["height"].item() == pytest.approx(0.4)
    np.testing.assert_array_equal(inputs["movement_direction"], [[0.0, 0.0, 0.0]])


@pytest.mark.parametrize(
    "mode, mode_id, height", [("CRAWLING", 8, 0.4), ("ELBOW_CRAWLING", 14, 0.3)]
)
def test_crawl_release_stops_replanning_without_leaving_posture(
    velocity_pipeline, planner_requests, mode, mode_id, height
):
    velocity_pipeline.set_mode(mode)
    velocity_pipeline.set_velocity(0.2, 0.0, 0.0)
    for _ in range(220):
        _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["target_vel"].item() == pytest.approx(0.7)

    velocity_pipeline.set_velocity(0.0, 0.0, 0.0)
    _step(velocity_pipeline)

    inputs = planner_requests.call_args.args[2]
    assert inputs["mode"].item() == mode_id
    assert inputs["target_vel"].item() == 0.0
    assert inputs["height"].item() == pytest.approx(height)
    np.testing.assert_array_equal(inputs["movement_direction"], [[0.0, 0.0, 0.0]])
    planner_requests.reset_mock()
    for _ in range(150):
        _step(velocity_pipeline)
    planner_requests.assert_not_called()

    velocity_pipeline.set_velocity(0.2, 0.0, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["mode"].item() == mode_id
    assert planner_requests.call_args.args[2]["target_vel"].item() == pytest.approx(0.7)


@pytest.mark.parametrize("mode", ["IDEL_LYING_FACE_DOWN", "idel_lying_face_down", 7])
def test_unavailable_face_down_mode_preserves_current_request(velocity_pipeline, mode):
    velocity_pipeline.set_mode("CRAWLING")

    with pytest.raises(ValueError, match="face.down"):
        velocity_pipeline.set_mode(mode)

    assert velocity_pipeline.target_mode == 8


@pytest.mark.parametrize("initial", ["CRAWLING", "ELBOW_CRAWLING"])
@pytest.mark.parametrize("requested", ["CRAWLING", "ELBOW_CRAWLING"])
def test_floor_requests_preserve_the_kneeling_dwell(
    velocity_pipeline, planner_requests, initial, requested
):
    velocity_pipeline.set_mode(initial)
    for _ in range(60):
        _step(velocity_pipeline)

    velocity_pipeline.set_mode(requested)
    for _ in range(39):
        _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["mode"].item() == 5

    _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["mode"].item() == 8


@pytest.mark.parametrize("vx, vy", [(0.04, 0.04), (0.06, 0.0), (0.0, 0.06)])
def test_crawl_deadzone_crossing_replans_even_for_small_velocity_changes(
    velocity_pipeline, planner_requests, vx, vy
):
    velocity_pipeline.set_mode("CRAWLING")
    velocity_pipeline.set_velocity(vx, vy, 0.0)
    for _ in range(120):
        _step(velocity_pipeline)
    planner_requests.reset_mock()

    velocity_pipeline.set_velocity(vx / 2, vy / 2, 0.0)
    _step(velocity_pipeline)

    assert planner_requests.call_count == 1
    assert planner_requests.call_args.args[2]["target_vel"].item() == 0.0
    planner_requests.reset_mock()
    velocity_pipeline.set_velocity(vx, vy, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_count == 1
    assert planner_requests.call_args.args[2]["target_vel"].item() == pytest.approx(0.7)


@pytest.mark.parametrize(
    ("forward", "yaw_rate"),
    [(0.3, 0.0), (0.0, 0.3), (0.0, -0.3), (0.0, 0.06), (0.0, -0.06), (0.3, 0.3)],
)
def test_held_velocity_keeps_refreshing_planner(
    velocity_pipeline: SonicPipeline, planner_requests: Any, forward: float, yaw_rate: float
) -> None:
    for _ in range(250):
        velocity_pipeline.set_velocity(forward, 0.0, yaw_rate)
        _step(velocity_pipeline)

    # At 50 Hz, five seconds cover ten straight or twenty turning replans.
    assert planner_requests.call_count == (20 if yaw_rate else 10)
    expected_heading = max(-0.85, min(0.85, yaw_rate * 5.0))
    assert velocity_pipeline.snapshot()["desired_heading"] == pytest.approx(expected_heading)
    headings = np.unwrap(
        [
            np.arctan2(
                call.args[2]["facing_direction"][0, 1], call.args[2]["facing_direction"][0, 0]
            )
            for call in planner_requests.call_args_list
        ]
    )
    assert headings[-1] == pytest.approx(expected_heading, abs=abs(yaw_rate) * 0.25 + 1e-6)


@pytest.mark.parametrize("yaw_rate", [0.06, -0.06])
def test_small_turn_starts_and_stops_without_waiting_for_periodic_replan(
    velocity_pipeline: SonicPipeline, planner_requests: Any, yaw_rate: float
) -> None:
    _step(velocity_pipeline)
    planner_requests.reset_mock()

    velocity_pipeline.set_velocity(0.0, 0.0, yaw_rate)
    _step(velocity_pipeline)

    assert planner_requests.call_count == 1
    np.testing.assert_allclose(
        planner_requests.call_args.args[2]["facing_direction"],
        [[np.cos(yaw_rate * 0.02), np.sin(yaw_rate * 0.02), 0.0]],
        atol=1e-7,
    )

    velocity_pipeline.set_velocity(0.0, 0.0, 0.0)
    _step(velocity_pipeline)

    assert planner_requests.call_count == 2
    np.testing.assert_allclose(
        planner_requests.call_args.args[2]["facing_direction"],
        [[np.cos(yaw_rate * 0.02), np.sin(yaw_rate * 0.02), 0.0]],
        atol=1e-7,
    )
    for _ in range(100):
        _step(velocity_pipeline)
    assert planner_requests.call_count == 2
    assert velocity_pipeline.snapshot()["desired_heading"] == pytest.approx(yaw_rate * 0.02)


def test_stop_received_during_inference_is_planned_when_worker_is_available(
    velocity_pipeline: SonicPipeline, planner_requests: Any
) -> None:
    pending: Future[list[Any]] = Future()
    completed = planner_requests.return_value
    planner_requests.side_effect = [pending, completed]
    velocity_pipeline.set_velocity(0.0, 0.0, 0.3)
    _step(velocity_pipeline)

    velocity_pipeline.set_velocity(0.0, 0.0, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_count == 1

    pending.set_result(completed.result())
    _step(velocity_pipeline)

    assert planner_requests.call_count == 2
    np.testing.assert_allclose(
        planner_requests.call_args.args[2]["facing_direction"],
        [[np.cos(0.006), np.sin(0.006), 0.0]],
        atol=1e-7,
    )


@pytest.mark.parametrize("mode", ["SLOW_WALK", "WALK", "RUN"])
def test_centered_stick_idles_without_forgetting_selected_gait(
    velocity_pipeline: SonicPipeline, planner_requests: Any, mode: str
) -> None:
    selected = velocity_pipeline.set_mode(mode)
    velocity_pipeline.set_velocity(0.3, 0.0, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["mode"].item() == selected

    velocity_pipeline.set_velocity(0.0, 0.0, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["mode"].item() == 0
    np.testing.assert_array_equal(planner_requests.call_args.args[2]["movement_direction"], 0.0)
    assert velocity_pipeline.target_mode == selected
    assert velocity_pipeline.snapshot()["mode"] == 0

    velocity_pipeline.set_velocity(0.0, -0.3, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["mode"].item() == selected
    np.testing.assert_allclose(
        planner_requests.call_args.args[2]["movement_direction"], [[0.0, -1.0, 0.0]], atol=1e-7
    )


@pytest.mark.parametrize(("vx", "vy"), [(0.6, 0.0), (-0.6, 0.0), (0.0, 1.5), (0.0, -1.5)])
def test_default_slow_walk_caps_speed_in_each_direction(
    velocity_pipeline: SonicPipeline, planner_requests: Any, vx: float, vy: float
) -> None:
    velocity_pipeline.set_velocity(vx, vy, 0.0)
    _step(velocity_pipeline)
    inputs = planner_requests.call_args.args[2]
    assert inputs["mode"].item() == 1
    assert inputs["target_vel"].item() == pytest.approx(0.6)
    speed = np.hypot(vx, vy)
    np.testing.assert_allclose(inputs["movement_direction"], [[vx / speed, vy / speed, 0.0]])


@pytest.mark.parametrize(("method", "args"), [("set_mode", (None,)), ("reset", ())])
def test_reset_restores_slow_walk(velocity_pipeline, planner_requests, method, args):
    velocity_pipeline.set_mode("RUN")
    getattr(velocity_pipeline, method)(*args)
    velocity_pipeline.set_velocity(1.5, 0.0, 0.0)
    _step(velocity_pipeline)

    assert planner_requests.call_args.args[2]["mode"].item() == 1


def test_gradual_stick_changes_and_release_replan_before_periodic_timer(
    velocity_pipeline: SonicPipeline, planner_requests: Any
) -> None:
    velocity_pipeline.set_mode("SLOW_WALK")
    for speed in np.arange(0.1, 0.4, 0.01):
        velocity_pipeline.set_velocity(float(speed), 0.0, 0.0)
        _step(velocity_pipeline)
        planned_speed = planner_requests.call_args.args[2]["target_vel"].item()
        assert abs(planned_speed - speed) <= 0.051

    for speed in np.linspace(0.39, 0.0, 25):
        velocity_pipeline.set_velocity(float(speed), 0.0, 0.0)
        _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["mode"].item() == 0
    np.testing.assert_array_equal(planner_requests.call_args.args[2]["movement_direction"], 0.0)


def test_translation_follows_accumulated_heading_even_when_robot_lags(
    velocity_pipeline: SonicPipeline, planner_requests: Any
) -> None:
    velocity_pipeline.set_velocity(0.3, 0.0, 0.3)
    for _ in range(100):
        _step(velocity_pipeline)
    velocity_pipeline.set_velocity(0.0, 0.3, 0.0)
    _step(velocity_pipeline)

    inputs = planner_requests.call_args.args[2]
    np.testing.assert_allclose(
        inputs["facing_direction"], [[np.cos(0.6), np.sin(0.6), 0.0]], atol=1e-7
    )
    np.testing.assert_allclose(
        inputs["movement_direction"], [[-np.sin(0.6), np.cos(0.6), 0.0]], atol=1e-7
    )


@pytest.mark.parametrize("reset_source", [False, True])
def test_new_reference_reanchors_heading_and_pose_does_not_integrate_planner_yaw(
    velocity_pipeline: SonicPipeline, planner_requests: Any, reset_source: bool
) -> None:
    velocity_pipeline.set_velocity(0.0, 0.0, 0.3)
    for _ in range(50):
        _step(velocity_pipeline)
    if reset_source:
        velocity_pipeline.set_source_stream(True)
        for _ in range(50):
            _step(velocity_pipeline)
        assert velocity_pipeline.snapshot()["desired_heading"] is None
        velocity_pipeline.set_source_stream(False)
        velocity_pipeline.set_velocity(0.0, 0.0, 0.0)
    else:
        velocity_pipeline.reset()
    _step(velocity_pipeline, measured_yaw=1.2)
    assert velocity_pipeline.snapshot()["desired_heading"] == pytest.approx(1.2)


def test_initial_planner_context_keeps_measured_dds_joint_order(
    velocity_pipeline: SonicPipeline,
) -> None:
    velocity_pipeline._cur_q_dds = np.arange(NUM_JOINTS, dtype=np.float32)
    context = velocity_pipeline._build_planner_context()
    np.testing.assert_array_equal(context[:, 7:], np.tile(np.arange(NUM_JOINTS), (4, 1)))


def _constant_velocity_reference(start_time: float = 0.0) -> list[Any]:
    times = start_time + np.arange(44, dtype=np.float32) / 30.0
    qpos = np.zeros((1, 44, 36), dtype=np.float32)
    qpos[0, :, 0] = 0.3 * times
    qpos[0, :, 2] = DEFAULT_HEIGHT
    qpos[0, :, 3] = 1.0
    qpos[0, :, 7:] = DEFAULT_ANGLES_DDS + 0.2 * times[:, None]
    return [qpos, np.array([44])]


def test_planner_context_samples_uniform_thirty_hz_motion(
    velocity_pipeline: SonicPipeline,
) -> None:
    velocity_pipeline._apply_planner_result(_constant_velocity_reference())
    context = velocity_pipeline._build_planner_context()

    # Sampling a constant-speed motion must preserve its speed at 30 Hz.
    np.testing.assert_allclose(np.diff(context[:, 0]) * 30.0, 0.3, atol=1e-6)
    np.testing.assert_allclose(np.diff(context[:, 7:], axis=0) * 30.0, 0.2, atol=2e-6)


@pytest.mark.parametrize("inference_steps", [1, 3, 7])
def test_replanning_preserves_motion_time_and_velocity_during_inference(
    velocity_pipeline: SonicPipeline, planner_requests: Any, inference_steps: int
) -> None:
    velocity_pipeline._apply_planner_result(_constant_velocity_reference())
    velocity_pipeline._needs_replan = False
    for _ in range(10):
        _step(velocity_pipeline)

    pending: Future[list[Any]] = Future()
    planner_requests.return_value = pending
    velocity_pipeline.set_velocity(0.3, 0.0, 0.0)
    for _ in range(inference_steps):
        _step(velocity_pipeline)
    assert planner_requests.call_count == 1
    context = planner_requests.call_args.args[2]["context_mujoco_qpos"]
    generated_time = float(context[0, 0, 0]) / 0.3
    pending.set_result(_constant_velocity_reference(generated_time))
    _step(velocity_pipeline)

    trajectory = velocity_pipeline._trajectory
    assert trajectory is not None
    # Early and late results share the same timeline as uninterrupted playback.
    expected_times = (10 + inference_steps + np.arange(20)) * 0.02
    np.testing.assert_allclose(trajectory.root_pos[:20, 0], 0.3 * expected_times, atol=1e-6)
    np.testing.assert_allclose(trajectory.joint_vel[:20], 0.2, atol=1e-5)


def test_cpu_only_runtime_fails_before_loading_models(mocker):
    mocker.patch.object(ort, "get_available_providers", return_value=["CPUExecutionProvider"])
    load = mocker.patch.object(ort, "InferenceSession")

    with pytest.raises(RuntimeError, match="requires CUDAExecutionProvider"):
        SonicPipeline("encoder.onnx", "decoder.onnx", "planner.onnx")

    load.assert_not_called()


@pytest.mark.parametrize("velocity_pipeline", [True], indirect=True)
def test_explicit_cpu_simulation_loads_all_models_without_cuda(velocity_pipeline):
    for call in ort.InferenceSession.call_args_list:
        assert call.kwargs["providers"] == ["CPUExecutionProvider"]
        assert call.kwargs["sess_options"].intra_op_num_threads == 1
        assert call.kwargs["sess_options"].inter_op_num_threads == 1
    ort.preload_dlls.assert_not_called()

    targets = velocity_pipeline.step(
        DEFAULT_ANGLES_DDS,
        np.zeros(29),
        np.array([1.0, 0.0, 0.0, 0.0]),
        np.zeros(3),
        np.array([0.0, 0.0, -1.0]),
    )
    np.testing.assert_array_equal(targets, DEFAULT_ANGLES_DDS)


def test_cuda_session_rejects_silent_cpu_fallback(mocker):
    session = mocker.patch.object(ort, "InferenceSession").return_value
    session.get_providers.return_value = ["CPUExecutionProvider"]

    with pytest.raises(RuntimeError, match="did not activate CUDAExecutionProvider"):
        create_sonic_session("decoder", "decoder.onnx", allow_cpu_shape_ops=False)


@pytest.mark.parametrize("cpu_simulation", [False, True])
def test_planner_disables_corrupting_memory_patterns(mocker, cpu_simulation):
    session_factory = mocker.patch.object(ort, "InferenceSession")
    provider = "CPUExecutionProvider" if cpu_simulation else "CUDAExecutionProvider"
    session_factory.return_value.get_providers.return_value = [provider]

    create_sonic_session(
        "planner", "planner.onnx", allow_cpu_shape_ops=True, cpu_simulation=cpu_simulation
    )

    assert session_factory.call_args.kwargs["sess_options"].enable_mem_pattern is False
    assert session_factory.call_args.kwargs["sess_options"].intra_op_num_threads == 1


@pytest.mark.parametrize("l4t_major", [35, 36])
def test_jetson_inference_uses_full_precision(mocker, l4t_major):
    mocker.patch.object(sonic_onnx_runtime, "jetson_l4t_major", return_value=l4t_major)
    session_factory = mocker.patch.object(ort, "InferenceSession")
    session_factory.return_value.get_providers.return_value = ["CUDAExecutionProvider"]

    create_sonic_session("planner", "planner.onnx", allow_cpu_shape_ops=True)

    assert session_factory.call_args.kwargs["provider_options"][0] == {"use_tf32": "0"}


def test_planner_warmup_checks_the_second_inference(velocity_pipeline):
    valid = velocity_pipeline._planner.run.return_value
    corrupt = [valid[0].copy(), valid[1].copy()]
    corrupt[0][0, 0, 3:7] = [0.5, 0.9766, -0.1511, 0.5]
    velocity_pipeline._planner.run.side_effect = [valid, corrupt]

    with pytest.raises(G1ControlError, match="non-unit root quaternions"):
        velocity_pipeline._warm_planner()


def test_invalid_planner_reference_faults_before_decoder_or_trajectory_update(
    velocity_pipeline, planner_requests
):
    _step(velocity_pipeline)
    _step(velocity_pipeline)
    previous = velocity_pipeline._trajectory
    decoder_calls = velocity_pipeline._decoder.run.call_count
    valid = velocity_pipeline._planner.run.return_value
    corrupt = [valid[0].copy(), valid[1].copy()]
    corrupt[0][0, 0, 3:7] = [0.5, 0.9766, -0.1511, 0.5]
    future = Future()
    future.set_result(corrupt)
    velocity_pipeline._planner_future = future

    with pytest.raises(G1ControlError, match="planner inference failed") as caught:
        _step(velocity_pipeline)

    assert "non-unit root quaternions" in str(caught.value.__cause__)
    assert velocity_pipeline._trajectory is previous
    assert velocity_pipeline._decoder.run.call_count == decoder_calls


def test_planner_rejects_frame_count_beyond_buffer(velocity_pipeline):
    valid = velocity_pipeline._planner.run.return_value

    with pytest.raises(G1ControlError, match="frame count exceeds"):
        velocity_pipeline._apply_planner_result([valid[0], np.array([100])])


def test_planner_ignores_unused_output_padding(velocity_pipeline):
    valid = velocity_pipeline._planner.run.return_value
    padded = np.concatenate((valid[0], np.full((1, 4, 36), np.nan)), axis=1)

    velocity_pipeline._apply_planner_result([padded, valid[1]])

    assert velocity_pipeline._trajectory.num_frames == int(44 / 30.0 * 50.0)


@pytest.mark.parametrize("failure", ["finite-values", "frame-count"])
def test_preflight_rejects_second_call_corruption(velocity_pipeline, mocker, tmp_path, failure):
    valid = velocity_pipeline._planner.run.return_value
    reference_factory = mocker.patch.object(preflight, "create_sonic_session")
    reference_factory.return_value.run.return_value = valid
    actual = velocity_pipeline._planner.run
    actual.reset_mock()

    corrupt = [valid[0].copy(), valid[1].copy()]
    if failure == "finite-values":
        corrupt[0][0, 0, 0] += 0.1  # Finite, with valid quaternions; still incorrect.
    else:
        corrupt[1] -= 1
    actual.side_effect = [valid, corrupt]
    with pytest.raises(RuntimeError, match="discrepancy|frame count differs"):
        preflight.verify_planner(velocity_pipeline, tmp_path / "planner.onnx")
    assert actual.call_count == 2


def test_preflight_checks_thirty_calls(velocity_pipeline, mocker, tmp_path):
    reference_factory = mocker.patch.object(preflight, "create_sonic_session")
    reference_factory.return_value.run.return_value = velocity_pipeline._planner.run.return_value
    velocity_pipeline._planner.run.reset_mock()

    assert preflight.verify_planner(velocity_pipeline, tmp_path / "planner.onnx") == 0.0
    assert velocity_pipeline._planner.run.call_count == 30


def test_nonfinite_decoder_output_raises_a_control_fault(velocity_pipeline):
    velocity_pipeline._decoder.run.return_value = [np.full((1, NUM_JOINTS), np.nan)]

    with pytest.raises(G1ControlError, match="non-finite decoder output"):
        _step(velocity_pipeline)


def test_invalid_robot_orientation_does_not_reuse_previous_targets(velocity_pipeline):
    with pytest.raises(G1ControlError, match="invalid robot policy input"):
        velocity_pipeline.step(
            DEFAULT_ANGLES_DDS, np.zeros(29), np.zeros(4), np.zeros(3), np.zeros(3)
        )


@pytest.mark.parametrize(
    "error, elapsed, message",
    [
        (RuntimeError("CUDA failure"), 0.1, "planner inference failed"),
        (None, 1.01, "planner inference timeout"),
    ],
)
def test_failed_or_stuck_planner_raises_a_control_fault(
    velocity_pipeline, mocker, error, elapsed, message
):
    future = Future()
    if error is not None:
        future.set_exception(error)
    velocity_pipeline._planner_future = future
    velocity_pipeline._planner_started_at = 10.0
    mocker.patch(
        "dimos.control.sonic.sonic_pipeline.time.perf_counter",
        return_value=10.0 + elapsed,
    )

    with pytest.raises(G1ControlError, match=message):
        _step(velocity_pipeline)


def test_reset_discards_old_inference_before_starting_a_fresh_deadline(
    velocity_pipeline, planner_requests, mocker
):
    old, fresh = Future(), Future()
    old.set_running_or_notify_cancel()
    planner_requests.side_effect = [old, fresh]
    clock = mocker.patch("dimos.control.sonic.sonic_pipeline.time.perf_counter", return_value=10.0)
    _step(velocity_pipeline)

    velocity_pipeline.reset()
    _step(velocity_pipeline)
    assert planner_requests.call_count == 1

    # Completion while inactive must be discarded, even after the old deadline.
    old.set_exception(RuntimeError("superseded inference"))
    clock.return_value = 13.0
    _step(velocity_pipeline)
    assert planner_requests.call_count == 2
    assert velocity_pipeline._trajectory is None

    fresh.set_result(velocity_pipeline._planner.run.return_value)
    clock.return_value = 13.6
    _step(velocity_pipeline)
    assert velocity_pipeline._trajectory is not None


def test_reset_cannot_extend_a_stuck_planners_deadline(velocity_pipeline, planner_requests, mocker):
    running = Future()
    running.set_running_or_notify_cancel()
    planner_requests.return_value = running
    clock = mocker.patch("dimos.control.sonic.sonic_pipeline.time.perf_counter", return_value=10.0)
    _step(velocity_pipeline)

    clock.return_value = 10.8
    velocity_pipeline.reset()
    clock.return_value = 11.01
    with pytest.raises(G1ControlError, match="planner inference timeout"):
        _step(velocity_pipeline)
    assert planner_requests.call_count == 1


def test_live_pose_window_encodes_latest_ten_frames_without_backlog(velocity_pipeline):
    for start in (0, 20, 22):
        frames = np.arange(start, start + 10)
        joints = np.tile(frames[:, None], (1, NUM_JOINTS)).astype(np.float32)
        smpl = np.broadcast_to(frames[:, None, None], (10, 24, 3)).astype(np.float32)
        velocity_pipeline.set_pose_window(
            {
                "frame_index": frames,
                "joint_pos": joints,
                "joint_vel": np.zeros_like(joints),
                "body_quat_w": np.tile([1.0, 0.0, 0.0, 0.0], (10, 1)),
                "smpl_joints": smpl,
                "smpl_pose": np.zeros((10, 21, 3), dtype=np.float32),
            }
        )

        observation = velocity_pipeline._build_streamed_encoder_obs(np.array([1.0, 0.0, 0.0, 0.0]))

        assert velocity_pipeline.snapshot()["stream_frames"] == 10
        np.testing.assert_array_equal(
            observation[SMPL_JOINTS_OFFSET : SMPL_JOINTS_OFFSET + 720].reshape(10, 24, 3), smpl
        )
        np.testing.assert_array_equal(
            observation[WRISTS_OFFSET : WRISTS_OFFSET + 60].reshape(10, 6),
            joints[:, WRIST_ONNX_INDICES],
        )
        velocity_pipeline._streamed_frame += 1


def test_releasing_sustained_turn_to_stop_snaps_leftover_heading_lead(
    velocity_pipeline: SonicPipeline, planner_requests: Any
) -> None:
    velocity_pipeline.set_velocity(0.0, 0.0, 0.8)
    for _ in range(80):
        _step(velocity_pipeline)
    assert velocity_pipeline.snapshot()["desired_heading"] == pytest.approx(0.85)

    velocity_pipeline.set_velocity(0.0, 0.0, 0.0)
    _step(velocity_pipeline)
    assert velocity_pipeline.snapshot()["desired_heading"] == pytest.approx(0.0)
    np.testing.assert_allclose(
        planner_requests.call_args.args[2]["facing_direction"],
        [[1.0, 0.0, 0.0]],
        atol=1e-7,
    )


def test_backward_slow_walk_uses_minimum_clearance_velocity(
    velocity_pipeline: SonicPipeline, planner_requests: Any
) -> None:
    velocity_pipeline.set_velocity(-0.30, 0.0, 0.0)
    _step(velocity_pipeline)
    inputs = planner_requests.call_args.args[2]
    assert inputs["mode"].item() == 1
    assert inputs["target_vel"].item() == pytest.approx(0.38)

    velocity_pipeline.set_velocity(-0.50, 0.0, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["target_vel"].item() == pytest.approx(0.50)

    velocity_pipeline.set_velocity(0.30, 0.0, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_args.args[2]["target_vel"].item() == pytest.approx(0.30)


def test_arm_only_upper_body_injection_preserves_planner_waist_motion(
    velocity_pipeline: SonicPipeline,
) -> None:
    from dimos.control.sonic.sonic_pipeline import DDS_TO_ONNX

    _step(velocity_pipeline)
    _step(velocity_pipeline)
    traj = velocity_pipeline._trajectory
    assert traj is not None
    # Give the planned trajectory distinct non-zero waist positions & velocities.
    waist_onnx = [int(DDS_TO_ONNX[i]) for i in (12, 13, 14)]
    for idx in waist_onnx:
        traj.joint_pos[:, idx] = 0.25
        traj.joint_vel[:, idx] = 0.75

    arm_targets = np.full(14, 0.42, dtype=np.float32)
    velocity_pipeline.set_upper_body(arm_targets)
    enc = velocity_pipeline._build_encoder_obs(np.array([1.0, 0.0, 0.0, 0.0]))
    for idx in waist_onnx:
        assert enc[4 + idx] == pytest.approx(0.25)
        assert enc[294 + idx] == pytest.approx(0.75)
    for dds_i in range(15, 29):
        idx = int(DDS_TO_ONNX[dds_i])
        assert enc[4 + idx] == pytest.approx(0.42)
        assert enc[294 + idx] == pytest.approx(0.0)

    # Full 17-joint wire targets still override waist + arms.
    wire17 = np.full(17, -0.33, dtype=np.float32)
    velocity_pipeline.set_upper_body_wire17(wire17, np.full(17, 0.11, dtype=np.float32))
    enc17 = velocity_pipeline._build_encoder_obs(np.array([1.0, 0.0, 0.0, 0.0]))
    for idx in waist_onnx:
        assert enc17[4 + idx] == pytest.approx(-0.33)
        assert enc17[294 + idx] == pytest.approx(0.11)


def test_planner_look_ahead_scales_with_measured_latency(
    velocity_pipeline: SonicPipeline,
) -> None:
    assert velocity_pipeline._planner_look_ahead_frames() == 2
    velocity_pipeline._planner_durations_ms.extend([10.0, 12.0, 15.0])
    assert velocity_pipeline._planner_look_ahead_frames() == 2
    velocity_pipeline._planner_durations_ms.extend([130.0, 145.0, 140.0, 150.0, 135.0])
    assert velocity_pipeline._planner_look_ahead_frames() == 8
    velocity_pipeline._planner_durations_ms.extend([350.0] * 8)
    assert velocity_pipeline._planner_look_ahead_frames() == 10


def test_heading_quat_matches_nvidia_world_z_twist() -> None:
    from dimos.control.sonic.sonic_pipeline import heading_quat

    # Rz(0) * Ry(30 deg) * Rx(30 deg) from gear_sonic_deploy unit_tests/test_heading.cpp
    q = np.array([0.9330127018922194, 0.25, 0.25, -0.06698729810778066])
    np.testing.assert_allclose(
        heading_quat(q),
        [0.9974325337111245, 0.0, 0.0, -0.07161243393857301],
        atol=1e-12,
    )


def test_jetson_latency_replan_splice_keeps_encoder_horizon_live(
    velocity_pipeline: SonicPipeline,
    planner_requests: Any,
    mocker: Any,
) -> None:
    """Freeze stock-walk Jetson replan invariants against future regressions.

    Under ~160 ms (8-tick) Jetson ORT planner latency with a 70-frame (42 @ 30 Hz)
    clip:
    1. REPLAN_INTERVAL_DEFAULT must stay <= 0.5 s so the encoder's +45-frame
       lookahead window is never starved into terminal-frame braking.
    2. Adaptive lookahead must land steady-state replans at offset >= 0 (no late
       context-discarding phase jumps).
    """
    from concurrent.futures import Future

    from dimos.control.sonic.sonic_pipeline import (
        ENCODER_FRAME_STRIDE,
        ENCODER_REFERENCE_FRAMES,
        POLICY_DT,
        REPLAN_INTERVAL_DEFAULT,
    )

    assert REPLAN_INTERVAL_DEFAULT <= 0.5

    latency_ticks = 8  # 160 ms Jetson ORT planner latency
    num_30hz_frames = 42  # ~70 frames @ 50 Hz
    qpos_30hz = np.zeros((1, 56, 36), dtype=np.float32)
    qpos_30hz[0, :num_30hz_frames, 2] = 0.78
    qpos_30hz[0, :num_30hz_frames, 3] = 1.0
    fake_result = [qpos_30hz, np.array([[num_30hz_frames]], dtype=np.int64)]

    pending: list[tuple[int, Future[Any]]] = []
    now = [100.0]
    mocker.patch("dimos.control.sonic.sonic_pipeline.time.perf_counter", side_effect=lambda: now[0])

    def _submit_delayed(fn: Any, out: Any, inputs: Any) -> Future[Any]:
        fut: Future[Any] = Future()
        pending.append((tick_idx[0] + latency_ticks, fut))
        return fut

    planner_requests.side_effect = _submit_delayed

    splice_offsets: list[int] = []
    orig_apply = velocity_pipeline._apply_planner_result

    def _spy_apply(result: list[Any]) -> None:
        if (
            velocity_pipeline._trajectory is not None
            and velocity_pipeline._planner_generation_frame is not None
        ):
            splice_offsets.append(
                velocity_pipeline._planner_generation_frame - velocity_pipeline._traj_frame
            )
        orig_apply(result)

    mocker.patch.object(velocity_pipeline, "_apply_planner_result", side_effect=_spy_apply)

    velocity_pipeline.set_velocity(-0.30, 0.0, 0.0)
    min_live_encoder_frames = ENCODER_REFERENCE_FRAMES
    tick_idx = [0]

    for tick in range(150):  # 3.0 s continuous walk
        tick_idx[0] = tick
        now[0] = 100.0 + tick * POLICY_DT
        for ready_tick, fut in list(pending):
            if tick >= ready_tick and not fut.done():
                fut.set_result(fake_result)
                pending.remove((ready_tick, fut))
        _step(velocity_pipeline)
        traj = velocity_pipeline._trajectory
        if tick >= 20 and traj is not None:
            live = sum(
                1
                for k in range(ENCODER_REFERENCE_FRAMES)
                if velocity_pipeline._traj_frame + k * ENCODER_FRAME_STRIDE < traj.num_frames - 1
            )
            min_live_encoder_frames = min(min_live_encoder_frames, live)

    # First replan uses default LA=2 before latency history is populated; every
    # subsequent replan must land at offset >= 0 (no late phase jumps).
    assert len(splice_offsets) >= 4
    assert all(off >= 0 for off in splice_offsets[1:]), f"Late splice offsets: {splice_offsets}"
    # At least 8 of 10 encoder future frames must remain live (old RI=1.0 dropped to 3/10).
    assert min_live_encoder_frames >= 8, f"Encoder horizon starved to {min_live_encoder_frames}/10"


def test_slow_planner_debounces_gradual_stick_modulation_without_delaying_stop_or_reversal(
    velocity_pipeline: SonicPipeline, planner_requests: Any
) -> None:
    """Under Jetson-speed planner latency (~120 ms), smooth 50 Hz stick wiggles
    must be debounced instead of firing back-to-back replans, while releasing
    the stick or reversing direction still replans immediately."""
    for _ in range(8):
        velocity_pipeline._planner_durations_ms.append(120.0)
    assert velocity_pipeline._velocity_replan_cooldown() == pytest.approx(0.18)

    velocity_pipeline.set_mode("SLOW_WALK")
    velocity_pipeline.set_velocity(0.20, 0.0, 0.0)
    _step(velocity_pipeline)
    count_after_start = planner_requests.call_count

    # Continuous gradual speed modulation for 4 ticks (80 ms < 180 ms cooldown)
    # must NOT re-trigger the planner on every 0.05 m/s crossing.
    for speed in (0.26, 0.30, 0.34, 0.38):
        velocity_pipeline.set_velocity(speed, 0.0, 0.0)
        _step(velocity_pipeline)
    assert planner_requests.call_count == count_after_start

    # Once cooldown elapses (>= 180 ms = 9 ticks), the pending refinement fires.
    for _ in range(6):
        velocity_pipeline.set_velocity(0.38, 0.0, 0.0)
        _step(velocity_pipeline)
    assert planner_requests.call_count == count_after_start + 1
    assert planner_requests.call_args.args[2]["target_vel"].item() == pytest.approx(0.38)

    # Reversing direction immediately bypasses the cooldown.
    count_before_reverse = planner_requests.call_count
    velocity_pipeline.set_velocity(-0.15, 0.0, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_count == count_before_reverse + 1

    # Releasing the stick to stop immediately bypasses the cooldown.
    count_before_stop = planner_requests.call_count
    velocity_pipeline.set_velocity(0.0, 0.0, 0.0)
    _step(velocity_pipeline)
    assert planner_requests.call_count == count_before_stop + 1
    assert planner_requests.call_args.args[2]["mode"].item() == 0


@pytest.mark.parametrize(
    "current, target, stages",
    [
        (6, 8, [5, 8]),
        (6, 14, [5, 8, 14]),
        (14, 6, [8, 5, 6]),
        (8, 6, [5, 6]),
        (14, 5, [8, 5]),
        (8, 14, [14]),
        (14, 8, [8]),
        (6, 5, [5]),
        (5, 6, [6]),
        (0, 14, [5, 8, 14]),
        (14, 0, [8, 5, 0]),
    ],
)
def test_floor_transitions_climb_through_shared_rungs(current, target, stages):
    assert _transition_stages(current, target) == stages


def _clip(frames: int = 10, yaw: float = 0.0) -> StreamedMotion:
    root_quat = np.tile(
        np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)], dtype=np.float32), (frames, 1)
    )
    return StreamedMotion(
        joint_pos=np.tile(DEFAULT_ANGLES_DDS, (frames, 1)).astype(np.float32),
        joint_vel=np.zeros((frames, NUM_JOINTS), dtype=np.float32),
        root_quat=root_quat,
        smpl_joints=None,
        smpl_pose=None,
        encode_mode=0,
        timesteps=frames,
    )


def test_clip_started_during_planner_call_anchors_to_clip_heading(
    velocity_pipeline, planner_requests
):
    running: Future[list[Any]] = Future()
    running.set_running_or_notify_cancel()
    planner_requests.return_value = running
    _step(velocity_pipeline)

    velocity_pipeline.play_clip(_clip(yaw=0.5))
    running.set_result(velocity_pipeline._planner.run.return_value)
    _step(velocity_pipeline)

    assert velocity_pipeline._trajectory is None
    assert velocity_pipeline._planner_future is None
    status = velocity_pipeline.snapshot()
    assert status["stream_active"] and status["stream_frame"] == 1
    # The in-flight planner result is discarded so heading anchors to the clip.
    expected = np.array([np.cos(-0.25), 0.0, 0.0, np.sin(-0.25)])
    np.testing.assert_allclose(velocity_pipeline._heading_delta_quat, expected, atol=1e-6)


def test_leaving_a_clip_drops_stale_trajectory_and_replans_from_measured_pose(
    velocity_pipeline, planner_requests
):
    for _ in range(5):
        _step(velocity_pipeline)
    assert velocity_pipeline._trajectory is not None
    velocity_pipeline.play_clip(_clip())
    for _ in range(5):
        _step(velocity_pipeline, measured_yaw=0.8)
    velocity_pipeline.stop_clip()

    assert velocity_pipeline._trajectory is None
    planner_requests.reset_mock()
    _step(velocity_pipeline, measured_yaw=0.8)
    assert not velocity_pipeline.snapshot()["stream_active"]
    planner_requests.assert_called_once()
    context = planner_requests.call_args.args[2]["context_mujoco_qpos"]
    expected_quat = [np.cos(0.4), 0.0, 0.0, np.sin(0.4)]
    np.testing.assert_allclose(context[0, 0, 3:7], expected_quat, atol=1e-6)


def test_stop_clip_discards_in_flight_plan_before_submitting_replacement(
    velocity_pipeline, planner_requests
):
    running: Future[list[Any]] = Future()
    running.set_running_or_notify_cancel()
    planner_requests.return_value = running
    _step(velocity_pipeline)
    velocity_pipeline.play_clip(_clip())
    velocity_pipeline.stop_clip()
    _step(velocity_pipeline)
    assert planner_requests.call_count == 1
    assert velocity_pipeline._trajectory is None

    running.set_result(velocity_pipeline._planner.run.return_value)
    replacement: Future[list[Any]] = Future()
    planner_requests.return_value = replacement
    _step(velocity_pipeline)
    assert velocity_pipeline._trajectory is None
    assert not velocity_pipeline.snapshot()["stream_active"]
    assert planner_requests.call_count == 2


def test_completed_planner_future_is_applied_even_when_tick_is_late(velocity_pipeline, mocker):
    future: Future[list[Any]] = Future()
    future.set_result(velocity_pipeline._planner.run.return_value)
    velocity_pipeline._needs_replan = False
    velocity_pipeline._planner_future = future
    velocity_pipeline._planner_started_at = 10.0
    mocker.patch("dimos.control.sonic.sonic_pipeline.time.perf_counter", return_value=12.0)

    _step(velocity_pipeline)
    assert velocity_pipeline._trajectory is not None
    assert velocity_pipeline._planner_future is None


def test_reset_restores_default_base_height(velocity_pipeline, planner_requests):
    velocity_pipeline.set_base_height(0.4)
    velocity_pipeline.reset()
    _step(velocity_pipeline)

    assert planner_requests.call_args.args[2]["height"].item() == pytest.approx(-1.0)
