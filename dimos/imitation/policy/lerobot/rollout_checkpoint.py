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

"""Make a fine-tuned checkpoint state the dataset's own features, for rollout.

A policy fine-tuned from a pretrained base (``--policy.path=lerobot/smolvla_base``)
keeps the base model's input features in its config (``camera1``-``camera3`` at
256x256, a 6-value state) and reaches them through the training
``--rename_map``, which LeRobot saves as a step of the preprocessor. The
``LeRobotPolicyModule`` runtime checks the config against the live robot
(``observation.images.wrist`` at the camera's size, one state value per joint),
so it refuses such a checkpoint.

This copies the checkpoint and changes only what the policy is told about its
inputs: the config and the preprocessor's normalizer list the dataset's
observation features, and the rename step maps nothing. The weights, the
normalization statistics and the action features stay the same. It refuses a
checkpoint whose model would see different inputs afterwards: one that pads
missing cameras (``empty_cameras > 0``) or a state longer than it can pad.

    python -m dimos.imitation.policy.lerobot.rollout_checkpoint CKPT OUT --dataset DATASET_ROOT
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
from typing import Any

_IMAGE_PREFIX = "observation.images."
_STATE = "observation.state"
_ACTION = "action"
_NOTE = "dimos_rollout.json"


def dataset_inputs(dataset_root: Path) -> tuple[dict[str, dict[str, Any]], list[int]]:
    """The dataset's policy inputs as config features, and its action shape."""
    features = json.loads((dataset_root / "meta" / "info.json").read_text())["features"]
    inputs: dict[str, dict[str, Any]] = {}
    for key, spec in features.items():
        if key.startswith(_IMAGE_PREFIX):
            if spec["dtype"] not in ("video", "image"):
                raise ValueError(f"{key} is not an image feature: {spec['dtype']}")
            height, width, channels = spec["shape"]
            inputs[key] = {"type": "VISUAL", "shape": [channels, height, width]}
        elif key == _STATE:
            inputs[key] = {"type": "STATE", "shape": list(spec["shape"])}
    if _STATE not in inputs or not any(k.startswith(_IMAGE_PREFIX) for k in inputs):
        raise ValueError(f"{dataset_root} needs {_STATE} and at least one image feature")
    if _ACTION not in features:
        raise ValueError(f"{dataset_root} has no {_ACTION!r} feature")
    return inputs, list(features[_ACTION]["shape"])


def rollout_config(
    config: dict[str, Any],
    rename_map: dict[str, str],
    inputs: dict[str, dict[str, Any]],
    action_shape: list[int],
) -> dict[str, Any]:
    """``config`` with the dataset's inputs, refusing changes the model would see."""
    old = config.get("input_features") or {}
    for key, spec in inputs.items():
        seen_as = rename_map.get(key, key)
        if seen_as not in old:
            raise ValueError(f"the policy has no input {seen_as!r} for dataset feature {key!r}")
        if old[seen_as]["type"] != spec["type"]:
            raise ValueError(
                f"{key} is {spec['type']} but the policy reads {seen_as!r} as {old[seen_as]['type']}"
            )
    unused = [
        k
        for k in old
        if k.startswith(_IMAGE_PREFIX) and k not in {rename_map.get(i, i) for i in inputs}
    ]
    if unused and config.get("empty_cameras", 0):
        raise ValueError(
            f"the policy pads missing cameras (empty_cameras={config['empty_cameras']}); "
            f"dropping {unused} would change what it sees"
        )
    state_len = inputs[_STATE]["shape"][0]
    if state_len != old[rename_map.get(_STATE, _STATE)]["shape"][0]:
        pad_to = config.get("max_state_dim")
        if not isinstance(pad_to, int) or state_len > pad_to:
            raise ValueError(
                f"the dataset state has {state_len} values; the policy neither reads that many "
                f"nor pads to at least that many (max_state_dim={pad_to})"
            )
    outputs = config.get("output_features") or {}
    if _ACTION not in outputs or list(outputs[_ACTION]["shape"]) != action_shape:
        raise ValueError(
            f"policy action {outputs.get(_ACTION)} does not match the dataset's {action_shape}"
        )
    return {**config, "input_features": inputs}


def rollout_preprocessor(
    pipeline: dict[str, Any], inputs: dict[str, dict[str, Any]]
) -> tuple[dict[str, Any], dict[str, str]]:
    """The preprocessor with no renaming and the dataset's inputs, and the old rename map."""
    steps = []
    rename_map: dict[str, str] = {}
    for step in pipeline["steps"]:
        config = dict(step.get("config") or {})
        if step.get("registry_name") == "rename_observations_processor":
            rename_map = dict(config.get("rename_map") or {})
            config["rename_map"] = {}
        if step.get("registry_name") == "normalizer_processor" and "features" in config:
            kept = {k: v for k, v in config["features"].items() if not k.startswith("observation.")}
            config["features"] = {**inputs, **kept}
        steps.append({**step, "config": config})
    return {**pipeline, "steps": steps}, rename_map


def convert(checkpoint: Path, output: Path, dataset_root: Path) -> Path:
    if output.exists():
        raise FileExistsError(f"{output} already exists")
    inputs, action_shape = dataset_inputs(dataset_root)
    preprocessor, rename_map = rollout_preprocessor(
        json.loads((checkpoint / "policy_preprocessor.json").read_text()), inputs
    )
    config = rollout_config(
        json.loads((checkpoint / "config.json").read_text()), rename_map, inputs, action_shape
    )
    output.mkdir(parents=True)
    for path in checkpoint.iterdir():
        if path.is_file() and path.name not in ("config.json", "policy_preprocessor.json"):
            shutil.copy2(path, output / path.name)
    (output / "config.json").write_text(json.dumps(config, indent=4))
    (output / "policy_preprocessor.json").write_text(json.dumps(preprocessor, indent=4))
    (output / _NOTE).write_text(
        json.dumps(
            {
                "source": str(checkpoint.resolve()),
                "dataset": str(dataset_root.resolve()),
                "removed_rename_map": rename_map,
                "input_features": inputs,
            },
            indent=2,
        )
    )
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("checkpoint", type=Path, help="a pretrained_model directory")
    parser.add_argument("output", type=Path, help="new directory for the rollout copy")
    parser.add_argument("--dataset", type=Path, required=True, help="the training dataset root")
    args = parser.parse_args()
    print(convert(args.checkpoint, args.output, args.dataset))


if __name__ == "__main__":
    main()
