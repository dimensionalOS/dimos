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

import json
from pathlib import Path
from typing import Any

import pytest

from dimos.imitation.policy.lerobot.rollout_checkpoint import convert

WRIST = "observation.images.wrist"
CAMERA1 = "observation.images.camera1"


def _base_features() -> dict[str, Any]:
    return {
        "observation.state": {"type": "STATE", "shape": [6]},
        **{
            f"observation.images.camera{i}": {"type": "VISUAL", "shape": [3, 256, 256]}
            for i in (1, 2, 3)
        },
    }


def _write_checkpoint(path: Path, **config: Any) -> Path:
    path.mkdir()
    (path / "config.json").write_text(
        json.dumps(
            {
                "type": "smolvla",
                "empty_cameras": 0,
                "max_state_dim": 32,
                "input_features": _base_features(),
                "output_features": {"action": {"type": "ACTION", "shape": [7]}},
                **config,
            }
        )
    )
    (path / "policy_preprocessor.json").write_text(
        json.dumps(
            {
                "name": "policy_preprocessor",
                "steps": [
                    {
                        "registry_name": "rename_observations_processor",
                        "config": {"rename_map": {WRIST: CAMERA1}},
                    },
                    {
                        "registry_name": "normalizer_processor",
                        "config": {
                            "features": {
                                **_base_features(),
                                "action": {"type": "ACTION", "shape": [7]},
                            }
                        },
                        "state_file": "normalizer.safetensors",
                    },
                ],
            }
        )
    )
    (path / "model.safetensors").write_bytes(b"weights")
    (path / "normalizer.safetensors").write_bytes(b"stats")
    return path


def _write_dataset(path: Path, state: int = 7, action: int = 7) -> Path:
    (path / "meta").mkdir(parents=True)
    features = {
        WRIST: {"dtype": "video", "shape": [480, 848, 3]},
        "observation.state": {"dtype": "float32", "shape": [state]},
        "action": {"dtype": "float32", "shape": [action]},
        "timestamp": {"dtype": "float32", "shape": [1]},
    }
    (path / "meta" / "info.json").write_text(json.dumps({"features": features}))
    return path


def test_rollout_copy_states_dataset_inputs_and_drops_renaming(tmp_path: Path) -> None:
    out = convert(
        _write_checkpoint(tmp_path / "ckpt"), tmp_path / "rollout", _write_dataset(tmp_path / "ds")
    )

    config = json.loads((out / "config.json").read_text())
    steps = json.loads((out / "policy_preprocessor.json").read_text())["steps"]
    assert config["input_features"] == {
        WRIST: {"type": "VISUAL", "shape": [3, 480, 848]},
        "observation.state": {"type": "STATE", "shape": [7]},
    }
    assert config["output_features"] == {"action": {"type": "ACTION", "shape": [7]}}
    assert steps[0]["config"]["rename_map"] == {}
    assert set(steps[1]["config"]["features"]) == {WRIST, "observation.state", "action"}
    assert steps[1]["state_file"] == "normalizer.safetensors"
    assert (out / "model.safetensors").read_bytes() == b"weights"
    assert (out / "normalizer.safetensors").read_bytes() == b"stats"
    note = json.loads((out / "dimos_rollout.json").read_text())
    assert note["removed_rename_map"] == {WRIST: CAMERA1}


def test_refuses_a_policy_that_pads_missing_cameras(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="empty_cameras"):
        convert(
            _write_checkpoint(tmp_path / "ckpt", empty_cameras=2),
            tmp_path / "rollout",
            _write_dataset(tmp_path / "ds"),
        )
    assert not (tmp_path / "rollout").exists()


def test_refuses_a_state_longer_than_the_policy_pads(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="max_state_dim"):
        convert(
            _write_checkpoint(tmp_path / "ckpt", max_state_dim=6),
            tmp_path / "rollout",
            _write_dataset(tmp_path / "ds"),
        )


def test_refuses_an_action_shape_the_dataset_does_not_have(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="action"):
        convert(
            _write_checkpoint(tmp_path / "ckpt"),
            tmp_path / "rollout",
            _write_dataset(tmp_path / "ds", action=6),
        )


def test_refuses_an_image_the_policy_never_read(tmp_path: Path) -> None:
    ckpt = _write_checkpoint(tmp_path / "ckpt")
    pipeline = json.loads((ckpt / "policy_preprocessor.json").read_text())
    pipeline["steps"][0]["config"]["rename_map"] = {}
    (ckpt / "policy_preprocessor.json").write_text(json.dumps(pipeline))
    with pytest.raises(ValueError, match="no input"):
        convert(ckpt, tmp_path / "rollout", _write_dataset(tmp_path / "ds"))


def test_refuses_to_overwrite(tmp_path: Path) -> None:
    (tmp_path / "rollout").mkdir()
    with pytest.raises(FileExistsError):
        convert(
            _write_checkpoint(tmp_path / "ckpt"),
            tmp_path / "rollout",
            _write_dataset(tmp_path / "ds"),
        )
