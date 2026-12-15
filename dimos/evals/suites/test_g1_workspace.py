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


"""Frozen repetitions must change the plant and sensor draws, never the acquired calibration."""

import json

import pytest

from dimos.evals.environments.g1_kitchen import KitchenEnvironment
from dimos.evals.suites.g1_workspace import (
    SUITE,
    TransferFeedback,
    load_cases,
    revise_walk,
    validation_profiles,
)
from dimos.robot.unitree.g1.tote_walk import ToteWalk


def test_repeated_profiles_are_paired_independent_and_replayable() -> None:
    sites = []
    for case in SUITE[:2]:
        assert isinstance(case.environment, KitchenEnvironment)
        sites.append(case.environment.config)
    sources = [site.model_dump_json() for site in sites]
    profiles = validation_profiles(sites, 91)
    assert profiles == validation_profiles(sites, 91)
    assert profiles != validation_profiles(sites, 92)
    assert sources == [site.model_dump_json() for site in sites]
    assert len(profiles) == 8
    for i, site in enumerate(sites):
        first, *varied = profiles[i::2]
        assert first.dynamics == site.dynamics and first.setup_error == site.setup_error
        assert first.delay_steps == site.delay_steps
        assert sorted(p.delay_steps for p in varied) == [1, 2, 3]
        assert all(
            p.setup_error != site.setup_error and p.dynamics != site.dynamics for p in varied
        )
        for profile in (first, *varied):
            assert profile.scene == site.scene and profile.calibration == site.calibration
            assert profile.hand_delay == site.hand_delay and not profile.record_actuators
            assert profile.camera_hz == site.camera_hz
    assert len({p.optics.seed for p in profiles if p.optics}) == len(profiles)
    assert len({p.feedback_noise.seed for p in profiles if p.feedback_noise}) == len(profiles)
    with pytest.raises(ValueError, match="body sensor"):
        validation_profiles([sites[0].model_copy(update={"feedback_noise": None})], 91)


def test_previously_observed_cases_are_never_used_for_acceptance() -> None:
    development = [test for test in SUITE if "dev" in test.tags]
    reserved = [test for test in SUITE if "heldout" in test.tags]
    assert len(development) == 4
    assert len(reserved) == 2
    assert len({test.id for test in SUITE}) == len(SUITE)
    for test, original in zip(reserved, development[:2], strict=True):
        assert isinstance(test.environment, KitchenEnvironment)
        assert isinstance(original.environment, KitchenEnvironment)
        config = test.environment.config
        prior = original.environment.config
        assert config.layout == prior.layout
        assert config.calibration == prior.calibration
        assert config.dynamics != prior.dynamics
        assert config.optics and prior.optics and config.optics.seed != prior.optics.seed
        assert test.grade is original.grade


def test_frozen_plan_distinguishes_plant_from_output_paths(tmp_path):
    a, b = [c.environment.config.model_dump(mode="json") for c in SUITE[:2]]
    b["scenario"] = "repick"
    cases = load_cases(json.dumps({"dev": [a], "heldout": [b]}).encode())
    assert "dev" in cases[0].tags and "heldout" in cases[1].tags
    assert "again" in cases[1].inputs
    with pytest.raises(ValueError, match="Repeated physical"):
        load_cases(
            json.dumps({"dev": [a], "heldout": [dict(a, output_root=str(tmp_path))]}).encode()
        )


def test_repair_uses_closed_contact_and_placement_evidence_without_moving_the_target():
    walk = ToteWalk()
    miss = TransferFeedback(False, False, False, True, (0.02, 0))
    drift = revise_walk([(walk, [miss])])
    assert drift is not None
    assert drift[0].descent_drift_per_m == pytest.approx((0.01 / walk.hover_clearance, 0))
    slip = TransferFeedback(False, True, False, True, (0.02, 0))
    gait = revise_walk([(walk, [slip])])
    assert gait is not None and gait[0].step_seconds == walk.step_seconds + 0.02
    assert gait[0].descent_drift_per_m is None
    assert revise_walk([(walk, [TransferFeedback(True, False, False, True, (0, 0))])]) is None


def test_unresolved_slip_changes_load_coupling_after_testing_both_step_directions():
    base = ToteWalk()
    slip = TransferFeedback(False, True, False, False, (0.05, 0))
    better = TransferFeedback(False, True, False, False, (0.03, 0))
    faster = base.model_copy(update={"step_seconds": 0.48})
    slower = base.model_copy(update={"step_seconds": 0.52})
    result = revise_walk([(base, [slip]), (slower, [slip]), (faster, [better])])
    assert result is not None
    changed, _ = result
    assert changed.step_seconds == faster.step_seconds
    assert changed.hand_sway_fraction != faster.hand_sway_fraction
    assert changed.model_copy(update={"hand_sway_fraction": faster.hand_sway_fraction}) == faster


def test_newly_solved_layout_is_protected_when_another_candidate_trades_wins():
    base = ToteWalk()
    solved_a = base.model_copy(update={"hand_sway_fraction": 0.33})
    solved_b = base.model_copy(update={"hand_sway_fraction": 0.38})
    success = TransferFeedback(True, False, False, True, (0.005, 0))
    far = TransferFeedback(False, False, False, False, (0.06, 0))
    near = TransferFeedback(False, False, False, False, (0.03, 0))
    result = revise_walk(
        [(base, [far, far]), (solved_a, [success, far]), (solved_b, [near, success])]
    )
    assert result is not None
    revised, _ = result
    assert revised.hand_sway_fraction == solved_a.hand_sway_fraction
    assert revised.landing_reach_m != solved_a.landing_reach_m
