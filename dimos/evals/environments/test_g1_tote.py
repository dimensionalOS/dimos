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

import pytest

from dimos.evals.environments.g1_tote import ToteEnvironment, table_fixture


def test_old_protocol_cannot_silently_run_changed_tote_geometry(tmp_path: Path) -> None:
    protocol = tmp_path / "protocol.json"
    protocol.write_text(json.dumps({"version": 1}))
    output = tmp_path / "artifacts"
    environment = ToteEnvironment(
        protocol_path=protocol, output_root=output, tote_scale=(0.75, 2 / 3, 0.75)
    )
    with pytest.raises(ValueError, match="declare a new geometry experiment"):
        environment.start([])
    assert not output.exists()


def test_measured_table_never_inherits_a_counter_goal() -> None:
    layout = {
        "table_m": [1.50, 0.90, 0.72],
        "rim_envelope_m": [0.30, 0.20, 0.15],
        "pickup_m": [0.46, 0.0],
        "yaw_rad": 0.01,
        "clear_interval_m": [-0.16, 0.05],
        "review": "Front strip checked",
        "video_sha256": "a" * 64,
        "survey_sha256": "b" * 64,
        "scale_sensitivity": 0.01,
        "landmark_sensitivity_m": 0.004,
        "fit_error_m": 0.002,
    }
    for xyz in [[-0.91, 2.56, 0.9125], [-0.47, -0.065, 0.76], [-0.47, -0.13, 0.72]]:
        with pytest.raises(ValueError, match="reviewed strip"):
            table_fixture({"table_fixture": layout, "destination_position": xyz})
    fixture = table_fixture(
        {"table_fixture": layout, "destination_position": [-0.47, -0.065, 0.72]}
    )
    assert fixture is not None
    assert fixture.top_center == pytest.approx((-0.93, 0.08, 0.72))
