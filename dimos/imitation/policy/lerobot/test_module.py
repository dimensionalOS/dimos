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

from pathlib import Path

from pydantic import ValidationError
import pytest

from dimos.experimental.isolated_python.module import contract_rpc_names
from dimos.imitation.policy.lerobot.module import (
    LeRobotPolicyModule,
    LeRobotPolicyModuleConfig,
)
from dimos.utils.data import get_project_root


def test_contract_imports_without_runtime_dependencies() -> None:
    assert LeRobotPolicyModule.implementation == "dimos_lerobot.runtime:LeRobotPolicyRuntime"
    assert contract_rpc_names(LeRobotPolicyModule) == {
        "preflight_rollout",
        "rollout_status",
        "start_rollout",
        "stop_rollout",
    }


def test_contract_resolves_checkout_runtime_project() -> None:
    module = LeRobotPolicyModule(
        policy_path="unused",
        task="test task",
        joint_names=["joint"],
    )
    try:
        assert module.runtime_project == get_project_root() / "native/python/lerobot"
    finally:
        module.stop()


@pytest.mark.parametrize(
    ("config", "message"),
    [
        (
            {
                "policy_path": "checkpoint",
                "task": "test task",
                "joint_names": ["joint1", "joint1"],
            },
            "joint_names must not contain duplicates",
        ),
        (
            {
                "policy_path": " ",
                "task": "test task",
                "joint_names": ["joint1"],
            },
            "policy_path must not be blank",
        ),
        (
            {
                "policy_path": "checkpoint",
                "task": "test task",
                "joint_names": ["joint1"],
                "rollout_button": "NOPE",
            },
            "unknown Quest button",
        ),
    ],
)
def test_config_rejects_ambiguous_names(config: dict[str, object], message: str) -> None:
    with pytest.raises(ValidationError, match=message):
        LeRobotPolicyModuleConfig.model_validate(config)


@pytest.mark.parametrize(
    ("buttons", "message"),
    [
        ({"stop_buttons": ["Y", "NOPE"]}, "unknown Quest button 'NOPE'"),
        ({"stop_buttons": ["right_primary"]}, "must not contain the rollout_button"),
        ({"rollout_button": "X", "stop_buttons": ["X"]}, "must not contain the rollout_button"),
        (
            {"rollout_button": "left_secondary", "stop_buttons": ["Y"]},
            "must not contain the rollout_button",
        ),
    ],
)
def test_config_rejects_invalid_stop_buttons(buttons: dict[str, object], message: str) -> None:
    with pytest.raises(ValidationError, match=message):
        LeRobotPolicyModuleConfig.model_validate(
            {"policy_path": "checkpoint", "task": "test", "joint_names": ["joint"], **buttons}
        )


def test_existing_relative_checkpoint_is_resolved_before_isolation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    checkpoint = tmp_path / "checkpoint"
    checkpoint.mkdir()
    monkeypatch.chdir(tmp_path)

    config = LeRobotPolicyModuleConfig(
        policy_path="checkpoint",
        task="test task",
        joint_names=["joint1"],
    )

    assert config.policy_path == str(checkpoint)


@pytest.mark.parametrize(
    "features",
    [
        {},
        {"unbound": "observation.images.wrist"},
        {"color_image": "observation.state"},
        {"color_image": "observation.images.wrist", "left_wrist_image": "observation.images.wrist"},
    ],
)
def test_camera_mapping_must_be_unambiguous(features: dict[str, str]) -> None:
    with pytest.raises(ValidationError, match="image_features"):
        LeRobotPolicyModuleConfig.model_validate(
            {
                "policy_path": "checkpoint",
                "task": "test task",
                "joint_names": ["joint"],
                "image_features": features,
            }
        )


@pytest.mark.parametrize("invalid_coeff", [-0.01, float("nan"), float("inf"), float("-inf")])
def test_temporal_ensemble_config_rejects_invalid_coefficients(invalid_coeff: float) -> None:
    with pytest.raises(ValueError, match="temporal_ensemble_coeff"):
        LeRobotPolicyModuleConfig(
            policy_path="checkpoint/default",
            task="pick",
            joint_names=["joint"],
            temporal_ensemble_coeff=invalid_coeff,
        )
