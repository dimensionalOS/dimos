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


"""Bind measured stocking and delivery to the existing contextual actions and receipt lifecycle."""

from typing import Literal
import uuid

from dimos.robot.unitree.g1.manipulation import ProgramExecution
from dimos.robot.unitree.g1.motion_reference import KeypointPoses, SparseReference
from dimos.robot.unitree.g1.packing import (
    ArmHome,
    PackingApproach,
    PackingCandidate,
    PackingFeedback,
    PackingProgram,
    PackingRecovery,
)
from dimos.robot.unitree.g1.packing_support import PackingSupport
from dimos.spec.actions import Action, ActionContext, ActionOffer, ActionResult


class PackingActions:
    """One explicitly provisioned episode. A failed transfer cannot restart itself."""

    def __init__(self, candidate: PackingCandidate, digest: str, feedback: PackingFeedback) -> None:
        self.candidate = candidate
        self.support = PackingSupport() if candidate.support == "gravity" else None
        self.digest = digest
        self.feedback = feedback
        self.execution: ProgramExecution | None = None
        self.home: ProgramExecution | None = None
        # Observed by the recorder after a control tick. Neither the motion
        # program nor its success conditions read this diagnostic.
        self.tracking: tuple[SparseReference, KeypointPoses] | None = None
        self._session = uuid.uuid4().hex

    @property
    def repositioned(self) -> PackingProgram | None:
        """Reobserve after a walk takeover or a completed return to the current stance.

        Keep the original cancelled receipt visible to the caller. A separate
        request with new views and empty hands must start the next attempt.
        """
        run = self.execution
        if not run or run.state != "cancelled" or not isinstance(run.program, PackingProgram):
            return None
        program = run.program
        if program.approaching:
            return program
        if (
            self.home
            and self.home.state == "completed"
            and self.home.finished_at is not None
            and run.finished_at is not None
            and self.home.finished_at > run.finished_at
        ):
            return program
        if run.reason == "Operator selected walk" and program.phase in ("prepare", "raise"):
            return program
        return None

    def _plan(self, now: float, loading: bool, actual: KeypointPoses | None) -> PackingApproach:
        if self.repositioned:
            self.feedback.require_empty(now)
            assert self.execution is not None and self.execution.finished_at is not None
            after = self.execution.finished_at
            if self.home and self.home.state == "completed" and self.home.finished_at is not None:
                after = max(after, self.home.finished_at)
            return PackingApproach.plan(self.feedback, now, loading, actual, after=after)
        return PackingApproach.plan(self.feedback, now, loading, actual)

    @property
    def stopped(self) -> PackingProgram | PackingRecovery | None:
        run = self.execution
        if run and run.state == "cancelled" and run.reason == "Operator stopped motion":
            assert isinstance(run.program, (PackingProgram, PackingRecovery))
            return run.program
        return None

    @property
    def interrupted_pickup(self) -> PackingProgram | None:
        program = self.stopped
        if isinstance(program, PackingProgram) and program.before_lift and not self.repositioned:
            return program
        return None

    @property
    def current(self) -> ActionResult | None:
        run = self.execution
        if run is None:
            return None
        program = run.program
        assert isinstance(program, (PackingProgram, PackingRecovery))
        roles = self.feedback.site.roles
        if isinstance(program, PackingRecovery):
            action = Action(verb="recover", target=roles.source)
            success = "Hands clear and inventory checked. Ready to load"
        elif program.loading:
            action = Action(verb="load", target=roles.item)
            success = "Six pumps visible in the source tote"
        else:
            action = Action(verb="deliver", target=roles.destination)
            success = "Six pumps on the receiving bench, tote within tolerance, both jaws open"
        state: Literal["running", "succeeded", "failed", "cancelled"] = "running"
        detail = program.wait_reason or program.phase
        if run.state == "completed" and program.verified:
            state = "succeeded"
            detail = success
        elif not run.running:
            detail = run.reason or "Missing physical confirmation"
            state = "cancelled" if detail.startswith("Operator ") else "failed"
        return ActionResult(
            id=run.execution_id, action=action, state=state, phase=program.phase, detail=detail
        )

    def context(
        self, now: float, blocked: str | None, actual: KeypointPoses | None = None
    ) -> ActionContext:
        site = self.feedback.site
        receipt = self.current
        state = "ready"
        if receipt:
            if receipt.state == "succeeded":
                state = {"load": "loaded", "deliver": "delivered", "recover": "ready"}[
                    receipt.action.verb
                ]
            elif repositioned := self.repositioned:
                state = "ready" if repositioned.loading else "loaded"
            else:
                state = receipt.state
        elif self.feedback.source_loaded(now):
            state = "loaded"
        # Bind every offer to this receipt. After a return to the same bench
        # an old Load or Recover request must never become valid again.
        revision = f"{self._session}-{receipt.id if receipt else 'start'}-{state}"
        recovery: tuple[ActionOffer, ...] = ()
        if pickup := self.interrupted_pickup:
            reason = blocked
            try:
                self.feedback.check_pickup_return(now, pickup.phase, pickup.hand)
                pickup.check_release(pickup.last_pose)
            except ValueError as exc:
                reason = reason or str(exc)
            recovery = (
                ActionOffer(
                    verb="recover",
                    target=site.roles.source,
                    label="Return arms home",
                    operator_rpc="home_arms",
                    object_name="Open hands and withdraw",
                    requires=("cancelled",),
                    produces="ready",
                    reason=reason,
                    method="Open in place, confirm release, clear the bottle and check the bench again",
                ),
            )
            blocked = reason or "Press Home before loading again"
        elif isinstance(self.stopped, PackingRecovery):
            blocked = blocked or "Press Home to finish returning the arms"
        position: tuple[float, float, float] | None = None
        alignment = False
        if state in ("ready", "loaded"):
            try:
                approach = self._plan(now, state == "ready", actual)
                position = tuple(approach.tote)
                alignment = bool(approach.stages)
            except ValueError as exc:
                blocked = blocked or str(exc)
        else:
            blocked = blocked or (
                "Motion in progress"
                if state == "running"
                else "Reset scene via Control → Expand → Restart Stack"
            )
        detail = blocked or (
            "Step into position and check the bottles again"
            if alignment
            else "Ready to load the loose bottle"
            if state == "ready"
            else "Tote loaded"
        )
        return ActionContext(
            revision=revision,
            frame_id="survey",
            source="Registered G1 head depth and Dex1 shafts",
            candidate_name=self.candidate.name,
            candidate_sha256=self.digest,
            state=state,
            detail=receipt.detail
            if receipt
            and state not in ("ready", "loaded")
            and not recovery
            and not isinstance(self.stopped, PackingRecovery)
            else detail,
            offers=(
                *recovery,
                ActionOffer(
                    verb="load",
                    target=site.roles.item,
                    object_name=site.roles.item_name,
                    label="Load one bottle",
                    position=position,
                    requires=("ready",),
                    produces="loaded",
                    reason=blocked or (None if state == "ready" else "Tote already loaded"),
                    method="Line up with the observed tote, grasp the loose pump and verify six inside",
                ),
                ActionOffer(
                    verb="deliver",
                    target=site.roles.destination,
                    object_name=site.destination.name,
                    position=(*site.goal_xy_m, site.destination.height),
                    label="Deliver the loaded tote",
                    requires=("loaded",),
                    produces="delivered",
                    reason=blocked
                    or (None if state == "loaded" else "Load the loose bottle first"),
                    method="Lift with both hands, turn, place on the measured worktop and verify",
                ),
            ),
            current=receipt,
        )

    def prepare_home(
        self,
        now: float,
        actual: KeypointPoses,
        reference: KeypointPoses,
        neutral: KeypointPoses,
        linear: float,
        angular: float,
    ) -> ArmHome | PackingRecovery:
        """A supported pickup has a release path. Free arms follow the current stance."""
        run = self.execution
        if isinstance(stopped := self.stopped, PackingRecovery):
            return stopped.retry(now, actual)
        # Before reaching over the worktop there is nothing to release.
        # Stop may already have handed both arms back to the planner.
        pickup = self.interrupted_pickup
        if pickup and pickup.phase not in ("prepare", "raise"):
            recover = Action(verb="recover", target=self.feedback.site.roles.source)
            program = self.prepare(recover, now, actual)
            assert isinstance(program, PackingRecovery)
            return program
        if run and isinstance(run.program, PackingProgram) and run.state != "completed":
            phase = run.program.phase
            if phase in ("release", "tote_release") and not self.feedback.held(
                now, bottle=run.program.loading, released=True, hand=run.program.hand
            ):
                raise ValueError("Waiting for measured release. Check both hands")
        self.feedback.require_empty(now)
        return ArmHome(self.feedback, actual, reference, neutral, linear, angular)

    def start_home(self, run: ProgramExecution) -> None:
        self.home = run
        # Drop stale action offers without losing the completed delivery or
        # load receipt. Only the bench recovery can certify a fresh pickup.
        self._session = uuid.uuid4().hex
        if isinstance(run.program, PackingRecovery):
            self.execution = run

    def prepare(
        self, action: Action, now: float, initial: KeypointPoses
    ) -> PackingProgram | PackingRecovery:
        if action.verb == "recover":
            pickup = self.interrupted_pickup
            if pickup is None or action.target != self.feedback.site.roles.source:
                raise ValueError("No interrupted pickup at this bench")
            self.feedback.check_pickup_return(now, pickup.phase, pickup.hand)
            return PackingRecovery(pickup, initial)
        approach = self._plan(now, action.verb == "load", initial)
        return PackingProgram(self.candidate, self.feedback, approach, initial)
