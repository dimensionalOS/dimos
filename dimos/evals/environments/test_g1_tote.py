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

from dimos.evals.environments.g1_tote import (
    ToteEnvironment,
    recorded_table_conditions,
    recorded_walk_diagnostics,
    table_fixture,
)
from dimos.evals.environments.lib.gait import GaitSample
from dimos.imitation.dataprep.schema import Episode
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.std_msgs.String import String
from dimos.sim2.contacts import ContactForce, ContactSnapshot
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame, KitchenObject
from dimos.simulation.scenes.kitchen_living.table import TableFixture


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


def _survey() -> dict[str, Any]:
    return {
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


def test_measured_table_never_inherits_a_counter_goal() -> None:
    layout = _survey()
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


def _record_choice(db: SqliteStore, *, change: str = "") -> None:
    pick = {"verb": "pick", "target": "tote_sand"}
    place = {"verb": "place", "target": "table_left_away50"}
    src = db.stream("action_menu", String, codec="json")
    switch = change == "different candidate"
    x = -0.5 if change == "moved" else -0.47
    z = 0.8 if change == "raised" else 0.7206
    for at, key, state in (
        (10.05, "", "running"),
        (10.15, "pick-1", "running"),
        (10.35, "pick-1", "succeeded"),
        (10.65, "pick-1", "succeeded"),
        (10.75, "place-1", "running"),
        (10.95, "place-1", "failed"),
    ):
        step = pick if key == "pick-1" else place
        placing = step is place
        offer = {
            **step,
            "label": "Move",
            "object_name": "Tote",
            "position": [-0.52, -0.065, 0.72] if placing else [x, 0.08, z],
            "region": "pickup_table" if placing else None,
            "requires": ["ready"],
            "produces": "done",
        }
        receipt = {"id": key, "action": step, "state": state, "phase": "test", "detail": "measured"}
        context = {
            "revision": key or "ready",
            "frame_id": "apartment",
            "source": "simulator_truth",
            "state": "ready",
            "candidate_sha256": ("b" if switch and placing else "a") * 64,
            "detail": "observed",
            "offers": [offer],
            "current": receipt if key else None,
        }
        run = {"id": key, "name": "Test", "action_id": key, "step": 1, "total": 1, "steps": [step]}
        value = {
            "version": 2,
            "context": context,
            "run": run if key and change != "legacy" else None,
        }
        src.append(String(json.dumps(value)), ts=at)
    data = db.stream("simulator_object_contacts", KitchenFrame, codec="pickle")
    layout = TableFixture.model_validate(
        {**_survey(), "clear_depth_m": [-0.05, 0.05], "yaw_rad": 0.0}
    )
    path = "/apartment/tote_sand"
    support = ContactForce(
        body_a="world", body_b=path, point=(x, 0.08, z), normal_on_b=(0, 0, 1), normal_force_n=8.3
    )
    for i in range(12):
        ts = 10.16 + 0.05 * i
        if change == "gap" and 3 <= i <= 5:
            continue
        fixture = layout
        if change == "survey" and i > 6:
            fixture = layout.model_copy(update={"video_sha256": "c" * 64})
        orientation = (0.0, 0.0, 1.0, 0.0) if change == "rotated" else (0.0, 0.0, 0.0, -1.0)
        snap = ContactSnapshot(
            ts=ts + 0.04 if change == "stale" else ts,
            entity="tote_sand",
            backend="mujoco",
            pose=(x, 0.08, z, *orientation),
            velocity=(0.0,) * 6,
            contacts=(support,) if change != "airborne" else (),
        )
        obj = KitchenObject(
            main_pose=(0.12, 0.08, 0, 0, 0, 1, 0),
            frame_id="apartment",
            body_path=path,
            size=(0.3, 0.2, 0.15),
            snapshot=snap,
            neighbors=(),
            table_fixture=fixture if change != "unknown" else None,
        )
        data.append(KitchenFrame(objects=(obj,)), ts=ts)


def test_failed_placement_can_supply_conditions_without_becoming_a_positive_label(
    tmp_path: Path,
) -> None:
    with SqliteStore(path=tmp_path / "choice.db") as db:
        _record_choice(db)
        episode = Episode(id="case", start_ts=10.0, end_ts=11.0, success=True)
        for wait, minimum, match in (
            (0.64, 0.11, "20 ms"),
            (0.39, 0.11, "20 ms"),
            (0.4, 0.16, "shorter"),
        ):
            with pytest.raises(ValueError, match=match):
                recorded_table_conditions(
                    db, episode, "place-1", wait_s=wait, transport_distance_m=minimum
                )
        conditions = recorded_table_conditions(
            db, episode, "place-1", wait_s=0.4, transport_distance_m=0.11
        )
    assert conditions["destination_position"] == [-0.52, -0.065, 0.72]
    assert conditions["lift_choice_wait_s"] == 0.4
    assert conditions["table_fixture"]["video_sha256"] == "a" * 64
    meta = conditions["recorded_choice"]
    assert meta["placement_outcome"] == "failed"
    assert meta["wait_window_s"] == pytest.approx((0.3, 0.6))
    assert meta["candidate_sha256"] == "a" * 64


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ("legacy", "receipts"),
        ("different candidate", "receipts"),
        ("moved", "surveyed start"),
        ("rotated", "disagree"),
        ("raised", "disagree"),
        ("airborne", "disagree"),
        ("survey", "changed"),
        ("gap", "Gap"),
        ("stale", "inconsistent"),
        ("unknown", "inconsistent"),
    ],
)
def test_require_same_candidate_and_measured_scene(
    tmp_path: Path, change: str, reason: str
) -> None:
    with SqliteStore(path=tmp_path / "choice.db") as db:
        _record_choice(db, change=change)
        with pytest.raises(ValueError, match=reason):
            recorded_table_conditions(
                db,
                Episode(id="case", start_ts=10.0, end_ts=11.0, success=False),
                "place-1",
                wait_s=0.4,
                transport_distance_m=0.11,
            )
