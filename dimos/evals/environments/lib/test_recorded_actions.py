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

"""Join provider receipts without relabeling the recording itself."""

import json
from pathlib import Path
from typing import Any

import pytest

from dimos.evals.environments.lib.recorded_actions import RecordedAction, recorded_actions
from dimos.evals.reports.workspace import inspect_actions
from dimos.imitation.dataprep.schema import Episode
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.std_msgs.String import String

EPISODE = Episode(id="office", start_ts=10, end_ts=13, success=True)
PICK = {"verb": "pick", "target": "part"}
PLACE = {"verb": "place", "target": "shelf"}


def _sample(key: str = "", state: str = "running", step: int = 1) -> dict[str, Any]:
    action = PICK if step == 1 else PLACE
    return {
        "version": 2,
        "context": {
            "revision": key or "ready",
            "frame_id": "bench",
            "source": "camera",
            "state": "working",
            "candidate_sha256": "a" * 64,
            "detail": "observed",
            "offers": [
                {
                    **action,
                    "label": "Move",
                    "object_name": "Part",
                    "position": [1, 2, 3],
                    "requires": ["working"],
                    "produces": "done",
                }
            ],
            "current": {
                "id": key,
                "action": action,
                "state": state,
                "phase": "test",
                "detail": "measured",
            }
            if key
            else None,
        },
        "run": {
            "id": "r",
            "name": "Stow",
            "action_id": key,
            "step": step,
            "total": 2,
            "request_id": "operator",
            "steps": [PICK, PLACE],
        }
        if key
        else None,
    }


def _read(path: Path, *menus: dict[str, Any]) -> tuple[RecordedAction, ...]:
    with SqliteStore(path=path / "actions.db") as db:
        source = db.stream("action_menu", String, codec="json")
        source.append(String('{"version":0}'), ts=9)
        for i, m in enumerate(menus):
            source.append(String(json.dumps(m)), ts=10.05 + 0.125 * i)
        return recorded_actions(db, EPISODE)


def test_same_run_can_have_an_observed_pick_and_a_failed_place(tmp_path: Path) -> None:
    pick, place = _read(
        tmp_path,
        _sample(),
        _sample("x"),
        _sample("x", "succeeded"),
        _sample("y", step=2),
        _sample("y", "failed", step=2),
        _sample("y", "failed", step=2),
    )
    assert pick.run_id == place.run_id == "r"
    assert pick.step == 1 and place.step == 2 and pick.routine == place.routine
    assert pick.request_id == "operator" and pick.candidate_sha256 == "a" * 64
    assert pick.offer and pick.offer.position == (1, 2, 3) and pick.frame_id == "bench"
    assert pick.start_window_s == pytest.approx((0.05, 0.175))
    assert pick.end_window_s == pytest.approx((0.175, 0.30))
    assert pick.result.state == "succeeded"
    assert place.end_window_s == pytest.approx((0.425, 0.55))
    assert place.max_gap_s == pytest.approx(0.125)
    assert EPISODE.success and place.result.state == "failed"


def test_cut_and_stale_results_do_not_bound_a_complete_action(tmp_path: Path) -> None:
    old = _sample("x", "succeeded")
    old["run"]["action_id"] = "different"
    legacy = _sample("y")
    del legacy["run"]["action_id"]
    a, b = _read(tmp_path, old, legacy)
    assert a.start_window_s is None and a.end_window_s is None
    assert a.run_id is b.run_id is None
    assert b.start_window_s and b.end_window_s is None and b.result.state == "running"


def test_lost_hold_supersedes_a_successful_pick(tmp_path: Path) -> None:
    s = _sample("x", "succeeded")
    lost = _sample("x", "cancelled")
    lost["context"]["current"]["detail"] = "Dropped during the hold"
    (a,) = _read(tmp_path, _sample(), _sample("x"), s, s, lost)
    assert a.result.state == "cancelled" and "Dropped" in a.result.detail
    assert a.end_window_s == pytest.approx((0.425, 0.55))


@pytest.mark.parametrize("cut", [{"version": 2, "error": "offline"}, _sample()])
def test_missing_observations_do_not_imply_continuity(tmp_path: Path, cut: dict[str, Any]) -> None:
    (a,) = _read(tmp_path, _sample(), _sample("x"), cut, _sample("x", "succeeded"))
    assert not a.start_window_s and not a.end_window_s


@pytest.mark.parametrize(
    "change",
    [
        "frame",
        "digest",
        "step",
        "target",
        "count",
        "id",
        "request",
        "version",
        "duplicate",
        "reuse",
    ],
)
def test_changed_bindings_fail_closed(tmp_path: Path, change: str) -> None:
    bad = _sample("x", "succeeded")
    match change:
        case "frame":
            bad["context"]["frame_id"] = "elsewhere"
        case "digest":
            bad["context"]["candidate_sha256"] = "b" * 64
        case "step":
            bad["run"]["step"] = 2
        case "target":
            bad["run"]["steps"][0] = PLACE
        case "count":
            bad["run"]["total"] = 3
        case "id":
            bad["run"]["id"] = "wrong"
        case "request":
            bad["run"]["request_id"] = "different"
        case "version":
            bad["version"] = 3
        case "duplicate":
            bad["context"]["current"]["action"] = PLACE
        case "reuse":
            bad = _sample("x")
    with pytest.raises(ValueError):
        _read(
            tmp_path,
            _sample(),
            _sample("x"),
            _sample("x", "succeeded") if change == "reuse" else _sample("x"),
            bad,
        )


def test_missing_stream_is_explicit(tmp_path: Path) -> None:
    with (
        SqliteStore(path=tmp_path / "empty.db") as db,
        pytest.raises(ValueError, match="action_menu"),
    ):
        recorded_actions(db, EPISODE)


def test_later_menu_error_does_not_unobserve_a_completed_step(tmp_path: Path) -> None:
    (a,) = _read(
        tmp_path,
        _sample(),
        _sample("x"),
        _sample("x", "succeeded"),
        {"version": 2, "error": "offline"},
    )
    assert a.start_window_s == pytest.approx((0.05, 0.175))
    assert a.end_window_s == pytest.approx((0.175, 0.30))


def test_report_counts_only_observed_intervals_and_preserves_incomplete_steps(
    tmp_path: Path,
) -> None:
    _read(
        tmp_path,
        _sample(),
        _sample("x"),
        _sample("x"),
        _sample("x", "succeeded"),
        _sample("y", step=2),
    )
    with SqliteStore(path=tmp_path / "actions.db") as db:
        for ts in (10.10, 10.20, 10.25, 10.45):
            db.stream("motor_command", String).append(String("sample"), ts=ts)
        summary = inspect_actions(db, EPISODE)
    pick, place = summary["actions"]
    assert pick["streams"]["motor_command"]["samples"] == 2
    assert pick["streams"]["motor_command"]["max_gap_ms"] == pytest.approx(50)
    assert place["streams"] is None
    assert "success" not in summary["episode"]
