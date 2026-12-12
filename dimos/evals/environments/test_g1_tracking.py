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

"""Reference frame/order conversion and honest dense tracking scores."""

from dataclasses import replace
import importlib.util
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.control.holosoma.policy import JOINT_NAMES, KEYPOINT_NAMES
from dimos.core.coordination.blueprints import autoconnect
from dimos.evals.environments import g1_tracking as tracking
from dimos.evals.environments.lib import g1_plant
from dimos.evals.environments.lib.arrival import ArrivalLimits
from dimos.evals.types import Outcome
from dimos.hardware.hardware_module import HardwareModule
from dimos.sim2.livox import LivoxSim


@pytest.fixture
def motion(tmp_path, monkeypatch):
    path = tmp_path / "reference.npz"
    order = np.arange(29)[::-1]
    joints = np.tile(np.arange(29, dtype=float), (3, 1)) + np.arange(3)[:, None] * 0.01
    positions = np.array([[[5.0, 6.0, 0.8]], [[5.0, 6.1, 0.8]], [[5.0, 6.2, 0.8]]])
    quat = Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True)
    np.savez(
        path,
        fps=np.array([50]),
        joint_names=np.array(JOINT_NAMES)[order],
        joint_pos=np.c_[np.zeros((3, 7)), joints[:, order]],
        body_names=np.array(["pelvis"]),
        body_pos_w=positions,
        body_quat_w=np.tile(quat, (3, 1, 1)),
    )
    monkeypatch.setattr(tracking, "MOTION_SHA256", tracking.sha256(path))
    return path, joints


def test_motion_preserves_joint_order_and_aligns_world_translation_and_heading(motion):
    path, joints = motion
    loaded = tracking.DenseMotion.load(path, np.array([2.0, 3.0, 0.79]))
    np.testing.assert_array_equal(loaded.joints, joints)
    np.testing.assert_allclose(
        loaded.positions[:, 0], [[2.0, 3.0, 0.8], [2.1, 3.0, 0.8], [2.2, 3.0, 0.8]]
    )
    np.testing.assert_allclose(
        loaded.orientations[:, 0], np.tile([1.0, 0, 0, 0], (3, 1)), atol=1e-14
    )
    np.testing.assert_allclose(loaded.velocities[:2], 0.5, atol=1e-4)
    np.testing.assert_array_equal(loaded.velocities[-1], np.zeros(29))
    np.testing.assert_array_equal(loaded.qpos(99), loaded.qpos(2))


def test_changed_reference_bytes_are_rejected(motion):
    path, _ = motion
    path.write_bytes(b"not the pinned reference")
    with pytest.raises(ValueError, match="checksum"):
        tracking.DenseMotion.load(path, np.zeros(3))


@pytest.mark.parametrize("mode", ["three_point", "five_point"])
def test_sparse_window_preserves_native_body_order_and_holds_terminal_targets(tmp_path, mode):
    positions = np.arange(3 * 6 * 3, dtype=float).reshape(3, 6, 3)
    rotations = Rotation.from_euler("z", np.arange(18)[:, None] * 0.1).as_quat(scalar_first=True)
    motion = tracking.DenseMotion(
        path=tmp_path / "unused.npz",
        joints=np.zeros((3, 29)),
        velocities=np.zeros((3, 29)),
        positions=positions[:, ::-1].copy(),
        orientations=rotations.reshape(3, 6, 4)[:, ::-1].copy(),
        body_names=KEYPOINT_NAMES[::-1],
    )

    window = motion.sparse(1, [0, 1, 10], mode)

    assert window.mode == mode
    np.testing.assert_array_equal(window.positions, positions[[1, 2, 2]])
    np.testing.assert_array_equal(window.orientations, rotations.reshape(3, 6, 4)[[1, 2, 2]])
    window.positions[:] = 0
    np.testing.assert_array_equal(motion.positions, positions[:, ::-1])


@pytest.fixture
def metrics(tmp_path):
    path = tmp_path / "metrics.json"
    values = {
        "failure": None,
        "frames": 325,
        "required_frames": 325,
        "min_pelvis_height_m": 0.75,
        "peak_joint_velocity_rad_s": 8.0,
        "joint_rmse_rad": 0.1,
        "root_rmse_m": 0.1,
        "wrist_rmse_m": 0.1,
    }
    return path, values


@pytest.mark.parametrize(
    "field,value",
    [
        ("failure", "joint velocity cutoff"),
        ("frames", 324),
        ("min_pelvis_height_m", 0.44),
        ("peak_joint_velocity_rad_s", 35.1),
        ("joint_rmse_rad", 0.36),
        ("root_rmse_m", 0.26),
        ("wrist_rmse_m", 0.16),
        ("root_rmse_m", float("nan")),
    ],
)
def test_partial_or_failed_tracking_never_scores_success(metrics, field, value, mocker):
    path, values = metrics
    path.write_text(json.dumps({**values, field: value}))
    outcome = Outcome(trajectory=mocker.Mock(), artifacts={"metrics": path})
    assert tracking.grade_dense(outcome) == 0.0


def test_all_declared_gates_must_pass(metrics, mocker):
    path, values = metrics
    path.write_text(json.dumps(values))
    outcome = Outcome(trajectory=mocker.Mock(), artifacts={"metrics": path})
    assert tracking.grade_dense(outcome) == 1.0


@pytest.mark.parametrize(
    "changes,passed",
    [
        ({}, True),
        ({"failure": "joint velocity cutoff"}, False),
        ({"peak_joint_velocity_rad_s": 35.01}, False),
        ({"frames": 150}, False),
        ({"walk_transition": None}, False),
        ({"forward_distance_m": 0.0}, False),
        ({"forward_distance_m": float("nan")}, False),
        ({"tracking_joint_rmse_rad": 0.36}, False),
        ({"frame": 300}, False),
    ],
)
def test_walk_transition_requires_tracking_then_actual_safe_travel(
    metrics, mocker, changes, passed
):
    path, values = metrics
    transition = {"frame": 100, "forward_distance_m": 0.2, "tracking_joint_rmse_rad": 0.1}
    transition.update({key: value for key, value in changes.items() if key in transition})
    values["walk_transition"] = transition
    values.update({key: value for key, value in changes.items() if key not in transition})
    path.write_text(json.dumps(values))

    outcome = Outcome(trajectory=mocker.Mock(), artifacts={"metrics": path})

    assert tracking.grade_walk_transition(outcome) == float(passed)


@pytest.mark.parametrize("state", [None, "waiting", "failed", "arrived"])
def test_task_arrival_cannot_be_replaced_by_good_average_fidelity(metrics, mocker, state):
    path, values = metrics
    # Manifest declares the physical task independently of the metrics producer.
    manifest = path.with_name("manifest.json")
    manifest.write_text(json.dumps({"config": {"arrival": {"position": 0.015}}}))
    values["arrival"] = {"state": state} if state else None
    path.write_text(json.dumps(values))
    outcome = Outcome(trajectory=mocker.Mock(), artifacts={"metrics": path, "manifest": manifest})
    assert tracking.grade_dense(outcome) == float(state == "arrived")


@pytest.fixture
def endpoint():
    return tracking.TrackingArrival(
        body_names=("left_wrist_yaw_link", "right_wrist_yaw_link"),
        positions=((0.2, 0.3, 0.9), (0.2, -0.3, 0.9)),
        orientations=((1.0, 0.0, 0.0, 0.0),) * 2,
        start_frame=50,
        reference_finished_frame=100,
        limits=ArrivalLimits(0.015, 0.1, 0.03, 0.1, 0.2, 2.0),
    )


@pytest.mark.parametrize(
    "changes",
    [
        {"body_names": ("pelvis", "pelvis")},
        {"body_names": ("headset", "pelvis")},
        {"positions": ((float("nan"), 0.0, 0.0),) * 2},
        {"orientations": ((0.0, 0.0, 0.0, 0.0),) * 2},
        {"start_frame": -1},
        {"reference_finished_frame": 49},
        {"reference_finished_frame": 150},
    ],
)
def test_invalid_endpoint_contract_is_rejected_before_physics(endpoint, changes):
    with pytest.raises(ValueError):
        replace(endpoint, **changes)


def test_arrival_deadline_must_fit_and_survive_config_round_trip(endpoint):
    with pytest.raises(ValueError, match="complete arrival deadline"):
        tracking.TrackingConfig(arrival=endpoint, frames=150)
    config = tracking.TrackingConfig(arrival=endpoint, frames=151)
    assert tracking.TrackingConfig.model_validate_json(config.model_dump_json()).arrival == endpoint


@pytest.mark.parametrize(
    "problem", ["none", "missing", "late", "gain_jump", "contact", "nonfinite"]
)
def test_handover_requires_a_small_transfer_and_complete_contact_free_destination(
    metrics, mocker, problem
):
    path, values = metrics
    transfer = {key: bound / 2 for key, bound in tracking.HANDOVER_LIMITS.items()}
    transfer["frame"] = 150
    values.update(handover=transfer, peak_arm_contact_force_n=0.0)
    if problem == "missing":
        values["handover"] = None
    elif problem == "late":
        transfer["frame"] = 324
    elif problem == "gain_jump":
        transfer["requested_torque_jump_fraction"] = 0.251
    elif problem == "contact":
        values["peak_arm_contact_force_n"] = 1.01
    elif problem == "nonfinite":
        transfer["target_jump_rad"] = float("nan")
    path.write_text(json.dumps(values))

    outcome = Outcome(trajectory=mocker.Mock(), artifacts={"metrics": path})

    assert tracking.grade_handover(outcome) == float(problem == "none")


def test_corrupt_motion_download_preserves_existing_file(tmp_path, monkeypatch, mocker):
    path = tmp_path / "motion.npz"
    path.write_bytes(b"old")
    monkeypatch.setattr(tracking, "MOTION_SHA256", "0" * 64)
    response = mocker.patch.object(tracking.requests, "get").return_value.__enter__.return_value
    response.iter_content.return_value = [b"corrupt"]
    with pytest.raises(ValueError, match="SHA256"):
        tracking.install_motion(path)
    assert path.read_bytes() == b"old"
    assert list(tmp_path.iterdir()) == [path]


@pytest.mark.parametrize("policy", ["holosoma_local", "humanoid_gpt"])
def test_failed_composition_releases_constructed_hardware_resources(tmp_path, mocker, policy):
    blueprint = autoconnect(LivoxSim.blueprint()).solidify()
    selected = mocker.patch.object(g1_plant, "unitree_g1_sonic_wbc")
    selected.solidify.return_value = blueprint
    mocker.patch.object(HardwareModule, "local_usd", return_value="invalid USD")
    mocker.patch.object(g1_plant, "compose_usds", side_effect=ValueError("invalid USD"))
    stopped = mocker.spy(LivoxSim, "stop")
    environment = tracking.TrackingEnvironment(output_root=tmp_path, plant_policy=policy)
    try:
        with pytest.raises(ValueError, match="invalid USD"):
            environment.start(())
    finally:
        environment.stop()
    stopped.assert_called_once()
    selected.solidify.assert_called_once_with(
        choices={"backend": "mujoco", "policy": policy, "scene": "kitchen_living"}
    )
    assert stopped.call_args.args[0]._loop_thread is None


def test_explicit_reference_hash_and_heading_preserve_the_recorded_world_frame(motion):
    path, joints = motion
    loaded = tracking.DenseMotion.load(
        path,
        np.array([5.0, 6.0, 0.79]),
        expected_sha256=tracking.sha256(path),
        heading_rad=np.pi / 2,
    )
    np.testing.assert_array_equal(loaded.joints, joints)
    np.testing.assert_allclose(loaded.positions[:, 0], [[5, 6, 0.8], [5, 6.1, 0.8], [5, 6.2, 0.8]])
    np.testing.assert_allclose(
        Rotation.from_quat(loaded.orientations[0, 0], scalar_first=True).as_rotvec(),
        [0, 0, np.pi / 2],
    )
    with pytest.raises(ValueError, match="checksum"):
        tracking.DenseMotion.load(path, np.zeros(3), expected_sha256="0" * 64)


@pytest.mark.parametrize(
    "bad", ["duplicate_joint", "joint_width", "body_frames", "zero_quaternion", "nan_position"]
)
def test_declared_custom_reference_still_requires_valid_pose_data(motion, bad):
    path, _ = motion
    with np.load(path, allow_pickle=False) as source:
        values = {name: source[name].copy() for name in source.files}
    if bad == "duplicate_joint":
        values["joint_names"][0] = values["joint_names"][1]
    elif bad == "joint_width":
        values["joint_pos"] = values["joint_pos"][:, :-1]
    elif bad == "body_frames":
        values["body_pos_w"] = values["body_pos_w"][:-1]
    elif bad == "zero_quaternion":
        values["body_quat_w"][0, 0] = 0
    else:
        values["body_pos_w"][0, 0, 0] = np.nan
    np.savez(path, **values)

    with pytest.raises(ValueError, match="Reference"):
        tracking.DenseMotion.load(path, np.zeros(3), expected_sha256=tracking.sha256(path))


def test_nonfinite_reference_placement_is_rejected(motion):
    path, _ = motion
    with pytest.raises(ValueError, match="finite"):
        tracking.DenseMotion.load(path, np.array([np.nan, 0.0, 0.0]))
    with pytest.raises(ValueError, match="finite"):
        tracking.DenseMotion.load(path, np.zeros(3), heading_rad=np.nan)
