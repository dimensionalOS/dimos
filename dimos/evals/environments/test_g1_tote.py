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

from dimos.evals.environments.g1_tote import (
    ToteEnvironment,
    recorded_walk_diagnostics,
    table_fixture,
)
from dimos.evals.environments.lib.gait import GaitSample
from dimos.memory.store.sqlite import SqliteStore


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
    for xyz in [
        [-0.52, -0.065, 0.72],
        [-0.91, 2.56, 0.9125],
        [-0.47, -0.065, 0.76],
        [-0.47, -0.13, 0.72],
    ]:
        with pytest.raises(ValueError, match="reviewed strip"):
            table_fixture({"table_fixture": layout, "destination_position": xyz})
    patch = table_fixture(
        {
            "table_fixture": {**layout, "clear_depth_m": [-0.05, 0.05]},
            "destination_position": [-0.52, -0.065, 0.72],
        }
    )
    assert patch is not None
    assert patch.destination(outward_m=-0.05, right_m=-0.145) == pytest.approx(
        (-0.52, -0.065, 0.72)
    )
    with pytest.raises(ValueError, match="reviewed strip"):
        table_fixture(
            {"table_fixture": patch.model_dump(), "destination_position": [-0.53, -0.065, 0.72]}
        )
    fixture = table_fixture(
        {"table_fixture": layout, "destination_position": [-0.47, -0.065, 0.72]}
    )
    assert fixture is not None
    assert fixture.top_center == pytest.approx((-0.93, 0.08, 0.72))

    mug = {"landmark": "mug", "offset_m": [-0.317, -0.363], "size_m": [0.19, 0.12, 0.12]}
    workspace = {**patch.model_dump(), "obstacles": [mug]}
    table_fixture({"table_fixture": workspace, "destination_position": [-0.47, -0.065, 0.72]})
    with pytest.raises(ValueError, match="blocked by mug"):
        table_fixture({"table_fixture": workspace, "destination_position": [-0.52, -0.065, 0.72]})
    with pytest.raises(ValueError, match="overlaps the pickup"):
        table_fixture(
            {
                "table_fixture": {**workspace, "obstacles": [{**mug, "offset_m": [0, 0]}]},
                "destination_position": [-0.47, -0.065, 0.72],
            }
        )
    with pytest.raises(ValueError, match="distinct"):
        table_fixture(
            {
                "table_fixture": {**workspace, "obstacles": [mug, mug]},
                "destination_position": [-0.47, -0.065, 0.72],
            }
        )


@pytest.mark.parametrize("defect", ["none", "decimated", "shifted", "missing", "legacy"])
def test_walking_replay_requires_all_contact_solves_on_each_applied_tick(
    tmp_path: Path, defect: str
) -> None:
    def sample(t: float) -> GaitSample:
        return GaitSample(t, True, (150, 150), (0, 0), (0, 0), (0, 0))

    with SqliteStore(path=tmp_path / "walking.db") as store:
        stream = store.stream("tote", dict, codec="pickle")
        feet = store.stream("gait_physics", GaitSample, codec="pickle")
        substeps = (
            None if defect == "legacy" else store.stream("gait_substeps", tuple, codec="pickle")
        )
        keypoints = [[0, 0, 0.035]] * 6
        for i in range(21):
            t = (i + 1) * 0.02
            stream.append(
                dict(
                    sim_time=t,
                    phase="walk",
                    reference_mode="five_point",
                    reference_keypoints=keypoints,
                    tote_pose=[0, 0, 1],
                    status={"world_observation": {"keypoint_positions": keypoints}},
                    failure="terminal observation" if i == 20 else None,
                ),
                ts=t,
            )
            feet.append(sample(t), ts=t)
            if substeps is not None and i < 20 and (defect != "missing" or i != 19):
                start = t + 0.002 if defect == "shifted" else t
                batch = tuple(
                    sample(start + j * 0.002)
                    for j in range(0, 10, 2 if defect == "decimated" else 1)
                )
                substeps.append(batch, ts=start)
        if defect not in {"none", "legacy"}:
            with pytest.raises(ValueError, match="solver observations"):
                recorded_walk_diagnostics(store)
            return
        stats = recorded_walk_diagnostics(store)
        assert stats is not None
        if defect == "legacy":
            assert "landings" not in stats
        else:
            assert stats["landings"]["samples"] == 200
            assert stats["landings"]["timestep_s"] == pytest.approx(0.002)
