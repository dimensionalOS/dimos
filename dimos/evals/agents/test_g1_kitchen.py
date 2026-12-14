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


"""Check observation isolation on a running, stepped GlobalMocap transfer."""

from contextlib import ExitStack
from dataclasses import replace
import importlib.util
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.control.holosoma.models import model_path
from dimos.evals.agents import g1_kitchen
from dimos.evals.agents.g1_tracker import State, read_state
from dimos.evals.environments.g1_kitchen import HZ, SETTLE, KitchenEnvironment, KitchenSample
from dimos.evals.environments.lib.g1_transfer import identify_workspace
from dimos.evals.suites.g1_workspace import CAMERA, FIRST, MEASUREMENTS
from dimos.robot.unitree.g1.workspace import WorkspaceReading
from dimos.spec.actions import Action, ActionContext, ActionObject, ActionOffer, ActionResult


def test_one_package_must_span_all_replays(tmp_path: Path) -> None:
    bundle = tmp_path / "candidate.zip"
    subject = g1_kitchen.KitchenSubject(tote_action_bundle=bundle)
    environment = KitchenEnvironment(scenario="reverse")
    with pytest.raises(ValueError, match="existing tote action bundle"):
        subject.preflight(environment)
    # This gate only pins identity. The coordinator verifies the contract
    # and contents when it loads the package.
    bundle.write_bytes(b"first")
    subject.preflight(environment)
    subject.preflight(environment)
    bundle.write_bytes(b"second")
    with pytest.raises(ValueError, match="changed between cases"):
        subject.preflight(environment)
    g1_kitchen.KitchenSubject(tote_action_bundle=bundle).preflight(environment)


@pytest.mark.self_hosted
def test_observer_cannot_move_or_stop_the_surveyed_robot(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    """Hide grading contacts and report a false fall during a simulated pickup approach."""
    if not model_path("global_mocap").exists():
        pytest.skip("Requires the GlobalMocap checkpoint")

    def fallen(*args: Any) -> State:
        return replace(read_state(*args), position=np.zeros(3))

    def approach(*, corrupt: bool) -> NDArray[np.float64]:
        environment = KitchenEnvironment(
            scenario="delivery",
            layout=FIRST,
            optics=CAMERA,
            calibration=identify_workspace(MEASUREMENTS).rig,
            output_root=tmp_path,
        )
        subject = g1_kitchen.KitchenSubject(locomotion="procedural")
        subject.preflight(environment)
        samples: list[KitchenSample] = []
        readings: list[WorkspaceReading] = []
        with ExitStack() as stack:
            stack.callback(environment.stop)
            run = environment.start(())
            if corrupt:
                mocker.patch.object(g1_kitchen, "read_state", side_effect=fallen)
                mocker.patch.object(run.plant.scene, "observe_contacts")
            stop = SETTLE + HZ
            trace = []
            data = run.plant.backend.data

            def at_limit() -> bool:
                # End after one second of Pick and compare the entire motion,
                # including the control applied in the last physics step.
                trace.append(np.concatenate((data.qpos, data.qvel, data.ctrl)))
                return len(samples) >= stop

            failure = subject._trial(run, stack, samples, readings, at_limit)
            assert failure == "evaluation wall-clock deadline"
            assert len(samples) == stop
            last = samples[-1]
            assert last.receipt and last.receipt.action.verb == "pick"
            assert last.receipt.state == "running"
            assert readings[-1].odometry and readings[-1].odometry.position.z > 0.65
            assert readings[-1].load
            if corrupt:
                assert last.pelvis == (0.0, 0.0, 0.0) and not last.objects
            else:
                assert last.pelvis[2] > 0.65 and last.objects
            return np.stack(trace)

    reference = approach(corrupt=False)
    np.testing.assert_array_equal(approach(corrupt=True), reference)


class _SurveyProvider:
    """Expose the actual G1 action contracts while varying just offer readiness."""

    def __init__(self) -> None:
        self.reason: str | None = "Waiting for a stationary load"
        self.revision = "original"
        self.started: list[Action] = []

    def action_context(self) -> ActionContext:
        return ActionContext(
            revision=self.revision,
            frame_id="workspace",
            source="rgbd_dex1",
            state="ready",
            detail="",
            objects=(
                ActionObject(
                    target="tray",
                    name="Returns tray",
                    position=(0.2, 0.2, 0.72),
                    distance_m=0.4,
                    destinations={"destination": "bench"},
                ),
            ),
            offers=tuple(
                ActionOffer(
                    verb=v,
                    target=target,
                    label=v,
                    object_name=target,
                    requires=(start,),
                    produces=end,
                    reason=self.reason if v == "pick" else None,
                )
                for v, target, start, end in (
                    ("pick", "tray", "ready", "lifted"),
                    ("carry", "bench", "lifted", "at_bench"),
                    ("place", "bench", "at_bench", "placed"),
                )
            ),
        )

    def start_action(self, action: Action, revision: str) -> ActionResult:
        self.action_context().resolve(action, revision)
        self.started.append(action)
        return ActionResult(id="first", action=action, state="running", phase="raise", detail="")

    def cancel_action(self, action_id: str) -> ActionResult:
        raise AssertionError("This provider has no cancellable action")


@pytest.mark.parametrize("event", ["ready", "timeout", "new_survey"])
def test_initial_offer_can_settle_but_never_retry_or_rebind(event: str) -> None:
    provider = _SurveyProvider()
    gate = g1_kitchen._Dispatch(g1_kitchen._DELIVER_TOTE, observed_delivery=True)
    for i in range(HZ if event == "timeout" else 3):
        gate.send(provider)
        assert not provider.started and gate.pickup_blocked == provider.reason
        assert gate.next_tick == SETTLE + i + 1 and len(gate.pending) == 3
    if event == "timeout":
        with pytest.raises(ValueError, match="stationary load"):
            gate.send(provider)
    else:
        provider.reason = None
        if event == "new_survey":
            provider.revision = "changed"
            with pytest.raises(ValueError, match="expired"):
                gate.send(provider)
        else:
            gate.send(provider)
            assert provider.started == [Action(verb="pick", target="tray")]
            assert not gate.pickup_blocked and gate.current is not None
            failed = gate.current.model_copy(update={"state": "failed", "detail": "Lost grip"})
            with pytest.raises(ValueError, match="Lost grip"):
                gate.check(gate.next_tick, failed)
            assert len(provider.started) == 1
            return
    assert not provider.started
