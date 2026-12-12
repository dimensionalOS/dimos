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


"""A single complete controller snapshot belongs to exactly one dataset row."""

import json
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest

from dimos.autoresearch.artifact import digest
from dimos.control.holosoma.policy import JOINT_NAMES
from dimos.evals.environments.lib.gait import GaitSample
from dimos.evals.environments.lib.tote_dataset import prepare_tote_dataset
from dimos.memory.store.sqlite import SqliteStore

h5py = pytest.importorskip("h5py")


def _trial(path: Path, *, hands: bool = True, fault: str = "") -> Path:
    joints = "".join(
        f'<body><joint name="main/{joint}" type="hinge"/><geom type="sphere" size="0.01"/></body>'
        for joint in JOINT_NAMES
    )
    fingers = "".join(
        f'<body><joint name="main/{side}_hand/finger_{i}_joint" type="slide"/>'
        '<geom type="sphere" size="0.01"/></body>'
        for side in ("left", "right")
        for i in (1, 2)
    )
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body name="main/pelvis"><freejoint/><geom type="sphere" size=".1"/>'
        + joints
        + fingers
        + "</body></worldbody></mujoco>"
    )
    model_path = path / "plant.mjb"
    mujoco.mj_saveModel(model, str(model_path))
    manifest = dict(
        candidate_sha256="trial",
        plant_sha256=digest(model_path),
        model_sha256="model",
        protocol_sha256="protocol",
    )
    metrics = dict(
        candidate_sha256="other" if fault == "candidate" else "trial",
        failure=None,
        program_completed=True,
        physical_result={"success": fault != "drop"},
        seed=1,
    )
    (path / "manifest.json").write_text(json.dumps(manifest))
    (path / "metrics.json").write_text(json.dumps(metrics))
    data = mujoco.MjData(model)
    with SqliteStore(path=path / "recording.db") as store:
        stream = store.stream("tote", dict, codec="pickle")
        gait = store.stream("gait_physics", GaitSample, codec="pickle")
        for i in range(24):
            # A fixed-rate timeline and MuJoCo's repeated additions can
            # disagree by picoseconds even though these are the same tick.
            t = 1 + i * 0.02 + i * 1e-12
            gait.append(GaitSample(t, False, (0, 0), (0, 0), (0, 0)), ts=t)
            if i == 4 and fault == "gap":
                continue
            data.qpos[7:36] = i * 0.01
            data.qpos[-4:] = [0.01, 0.02, 0.004, 0.006]
            data.qvel[-4:] = [0.03, 0.05, 0.01, 0.03]
            row: dict[str, Any] = {
                "phase": "lift",
                "sim_time": t,
                "qpos": data.qpos.tolist(),
                "qvel": data.qvel.tolist(),
                "command": {
                    "q": [i * 0.02] * 29,
                    "dq": [-i] * 29,
                    "tau": [i + 1] * 29,
                    "kp": [14.0] * 29,
                    "kd": [0.9] * 29,
                },
            }
            if hands and not (i == 4 and fault == "hand"):
                row["finger_targets_m"] = {
                    "left_dex1/finger_1/position": 0.012,
                    "right_dex1/finger_1/position": -0.01,
                }
            stream.append(row, ts=t)
    return path


@pytest.mark.parametrize("hands", [True, False])
def test_export_preserves_same_tick_actions_and_coupled_fingers(
    tmp_path: Path, hands: bool
) -> None:
    output = prepare_tote_dataset(_trial(tmp_path, hands=hands), tmp_path / "prepared")
    with h5py.File(output) as dataset:
        episode = dataset["episodes/episode_000000"]
        actions = episode["action"]
        obs = episode["observation"]
        i = np.arange(24)
        np.testing.assert_array_equal(actions["action"][:, 0], (i * 0.02).astype(np.float32))
        np.testing.assert_array_equal(actions["action.feedforward"][:, 0], i + 1)
        np.testing.assert_array_equal(actions["action.joint_velocity"][:, 0], -i)
        np.testing.assert_allclose(actions["action.kp"][:], 14)
        np.testing.assert_allclose(actions["action.kd"][:], 0.9)
        np.testing.assert_allclose(obs["observation.joint_position"][:, 0], i * 0.01)
        assert ("action.gripper_position" in actions) == hands
        assert ("observation.gripper_position" in obs) == hands
        if hands:
            np.testing.assert_allclose(actions["action.gripper_position"][0], [0.012, -0.01])
            np.testing.assert_allclose(obs["observation.gripper_position"][0], [0.015, 0.005])
            np.testing.assert_allclose(obs["observation.gripper_velocity"][0], [0.04, 0.02])


@pytest.mark.parametrize(
    ("fault", "message"),
    [
        ("gap", "control tick"),
        ("hand", "gripper command coverage"),
        ("candidate", "different candidates"),
        ("drop", "physically successful"),
    ],
)
def test_incomplete_or_unrelated_evidence_cannot_be_training_data(
    tmp_path: Path, fault: str, message: str
) -> None:
    with pytest.raises(ValueError, match=message):
        prepare_tote_dataset(_trial(tmp_path, fault=fault), tmp_path / "prepared")
    assert not (tmp_path / "prepared" / "dataset.hdf5").exists()
