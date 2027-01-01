# Copyright 2026-2027 Dimensional Inc.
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

"""Write an untrained ACT checkpoint, for tests that need one to load and roll out.

python -m dimos_lerobot.random_checkpoint <out_dir> [joint_count] [height] [width]
"""

from __future__ import annotations

from pathlib import Path
import sys

from lerobot.configs.types import FeatureType, NormalizationMode, PolicyFeature
from lerobot.policies.factory import (
    get_policy_class,
    make_policy_config,
    make_pre_post_processors,
)
import torch

ACTION_RANGE_RAD = 0.15
"""Actions stay this close to zero, so a rollout of the untrained policy barely moves."""


def write_random_checkpoint(
    out_dir: Path, joint_count: int = 8, height: int = 480, width: int = 640
) -> None:
    config = make_policy_config(
        "act",
        input_features={
            "observation.state": PolicyFeature(type=FeatureType.STATE, shape=(joint_count,)),
            "observation.images.wrist": PolicyFeature(
                type=FeatureType.VISUAL, shape=(3, height, width)
            ),
        },
        output_features={"action": PolicyFeature(type=FeatureType.ACTION, shape=(joint_count,))},
        normalization_mapping={
            "VISUAL": NormalizationMode.MEAN_STD,
            "STATE": NormalizationMode.MIN_MAX,
            "ACTION": NormalizationMode.MIN_MAX,
        },
        chunk_size=20,
        n_action_steps=20,
        pretrained_backbone_weights=None,
        device="cpu",
    )
    zeros, ones = torch.zeros(joint_count), torch.ones(joint_count)
    stats = {
        "observation.state": {"min": -3 * ones, "max": 3 * ones, "mean": zeros, "std": ones},
        "action": {
            "min": -ACTION_RANGE_RAD * ones,
            "max": ACTION_RANGE_RAD * ones,
            "mean": zeros,
            "std": ones,
        },
        "observation.images.wrist": {
            "mean": torch.full((3, 1, 1), 0.5),
            "std": torch.full((3, 1, 1), 0.25),
            "min": torch.zeros(3, 1, 1),
            "max": torch.ones(3, 1, 1),
        },
    }
    get_policy_class("act")(config).save_pretrained(out_dir)
    preprocessor, postprocessor = make_pre_post_processors(policy_cfg=config, dataset_stats=stats)
    preprocessor.save_pretrained(out_dir)
    postprocessor.save_pretrained(out_dir)


if __name__ == "__main__":
    write_random_checkpoint(Path(sys.argv[1]), *(int(value) for value in sys.argv[2:5]))
