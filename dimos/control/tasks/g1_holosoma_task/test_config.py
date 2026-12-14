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

"""Validate the configuration restrictions independently of motor feedback."""

from pathlib import Path
from typing import Any

import pytest

pytest.importorskip("holosoma_inference")

from dimos.control.tasks.g1_holosoma_task.config import HolosomaConfig


@pytest.mark.parametrize(
    "overrides, reason",
    [
        ({"root_alignment_source": "simulator_truth"}, "requires root_alignment_source"),
        ({"variant": "local"}, "Global simulation qualification"),
        ({"simulation": False}, "Global simulation qualification"),
    ],
)
def test_estimated_control_rejects_mislabelled_or_unqualified_config(
    overrides: dict[str, Any], reason: str
) -> None:
    params: dict[str, Any] = {
        "variant": "global_superodom",
        "simulation": True,
        "root_source": "pointlio",
        "root_alignment_source": "simulator_truth_once",
    }
    with pytest.raises(ValueError, match=reason):
        HolosomaConfig(**(params | overrides))


def test_bundle_cannot_enable_another_policy_or_hardware(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="interactive"):
        HolosomaConfig(tote_action_bundle=tmp_path / "pick.zip", variant="global_mocap")
    with pytest.raises(ValueError, match="simulator truth"):
        HolosomaConfig(
            interactive_kitchen=True,
            simulation=False,
            variant="global_mocap",
            tote_action_bundle=tmp_path / "pick.zip",
        )
