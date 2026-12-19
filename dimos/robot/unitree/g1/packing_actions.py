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
from dimos.spec.actions import (
    Action,
    ActionContext,
    ActionOffer,
    ActionResult,
    Position,
    Possession,
)


class PackingActions:
    """One explicitly provisioned episode. A failed transfer cannot restart itself."""

    def __init__(self, candidate: PackingCandidate, digest: str, feedback: PackingFeedback) -> None:
        self.candidate = candidate
        self.digest = digest
        self.feedback = feedback
        self.execution: ProgramExecution | None = None
        self._selected: Action | None = None
        self._pickup: ActionResult | None = None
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
        if program.approaching or (program.recovery and program.recovery.returned):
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
        if previous := self.repositioned:
            self.feedback.require_empty(now)
            assert self.execution is not None and self.execution.finished_at is not None
            after = self.execution.finished_at
            if self.home and self.home.state == "completed" and self.home.finished_at is not None:
                after = max(after, self.home.finished_at)
            return PackingApproach.plan(
                self.feedback,
                now,
                loading,
                actual,
                after=after,
                require_inventory=previous.recovery is not None,
                policy=self.candidate,
            )
        return PackingApproach.plan(self.feedback, now, loading, actual, policy=self.candidate)

    @property
    def stopped(self) -> PackingProgram | PackingRecovery | None:
        run = self.execution
        if run and run.state == "cancelled" and run.reason == "Operator stopped motion":
            assert isinstance(run.program, (PackingProgram, PackingRecovery))
            if isinstance(run.program, PackingProgram) and run.program.recovery:
                return run.program.recovery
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
        else:
            assert self._selected is not None
            action = self._selected
            if action.verb == "pick":
                success = (
                    "Bottle held after lift. Measured shaft width and closing effort"
                    if program.loading
                    else "Both jaws loaded and tote clear of the source worktop"
                )
            elif action.verb == "carry":
                success = "Both jaws loaded and tote centered above the receiving worktop"
            elif (
                program.observed_release
                and program.observed_release.view
                and program.observed_release.view.learned
            ):
                seen = program.observed_release
                success = f"Released. Camera estimates {seen.packed_count} inside and {seen.loose_count} loose"
            elif program.loading:
                if program.stock is not None and program.stock.loose_count > 1:
                    success = f"Source tote verified, {program.stock.packed_count + 1} packed and {program.stock.loose_count - 1} loose"
                elif self.feedback.bottle_only and program.stock is not None:
                    count = program.stock.packed_count
                    success = f"Source tote verified, {count} → {count + 1} packed and none loose"
                else:
                    success = "Six pumps visible in the source tote"
            else:
                success = "Six pumps on the receiving bench, tote within tolerance, both jaws open"
        state: Literal["running", "succeeded", "failed", "cancelled"] = "running"
        detail = program.wait_reason or program.phase
        if isinstance(program, PackingProgram) and program.recovery:
            detail = program.wait_reason or f"Empty grasp. Withdrawing ({program.phase})"
        elif isinstance(program, PackingProgram) and program.attempt > 1:
            detail = f"Second grasp · {detail}"
        if program.waiting or (run.state == "completed" and program.verified):
            state = "succeeded"
            detail = success
        elif not run.running:
            detail = run.reason or "Missing physical confirmation"
            state = "cancelled" if detail.startswith("Operator ") else "failed"
        # A grasp spans several distinct receipts inside one continuous execution.
        key = run.execution_id
        if action.verb in ("carry", "place"):
            key = f"{key}-{action.verb}"
        return ActionResult(id=key, action=action, state=state, phase=program.phase, detail=detail)

    def _possession(self, receipt: ActionResult, now: float) -> Possession | None:
        run = self.execution
        if not run or not isinstance(run.program, PackingProgram):
            return None
        program = run.program
        if program.picked_at is None:
            return None
        state: Literal["held", "unconfirmed", "lost", "released"]
        try:
            if self.feedback.held(now, hand=program.hand, bottle=program.loading):
                state, detail = "held", "Measured jaw width and closing effort"
            elif receipt.action.verb == "place" and self.feedback.held(
                now, hand=program.hand, bottle=program.loading, released=True
            ):
                state, detail = "released", "Open and unloaded"
            else:
                state, detail = "lost", "No longer measuring the expected grasp"
        except ValueError as exc:
            state, detail = "unconfirmed", str(exc)
        return Possession(
            pickup=self._pickup or receipt,
            acquired_at=program.picked_at,
            observed_at=self.feedback.grasp_observed_at(program.hand),
            observed_action_id=receipt.id,
            state=state,
            gripper=("left", "right")[program.hand] if program.loading else "both",
            method="Dex1 shaft position and effort",
            detail=detail,
        )

    def _supports(self, action: Action) -> bool:
        roles = self.feedback.site.roles
        return not self.feedback.bottle_only or (action.verb, action.target) in (
            ("load", roles.item),
            ("pick", "bottle"),
            ("place", roles.item),
            ("recover", roles.source),
        )

    def _offers(self, *offers: ActionOffer) -> tuple[ActionOffer, ...]:
        return tuple(offer for offer in offers if self._supports(offer))

    def context(
        self, now: float, blocked: str | None, actual: KeypointPoses | None = None
    ) -> ActionContext:
        site = self.feedback.site
        receipt = self.current
        state = "ready"
        possession = self._possession(receipt, now) if receipt else None
        if receipt:
            if repositioned := self.repositioned:
                state = "ready" if repositioned.loading else "loaded"
            elif receipt.state == "succeeded":
                action = receipt.action
                if action.verb in ("pick", "carry"):
                    assert self.execution and possession
                    if not self.execution.running:
                        # Losing a grasp after a successful lift invalidates the
                        # next choice, not the historical pickup receipt.
                        state = "interrupted"
                        blocked = blocked or self.execution.reason
                    elif action.verb == "carry":
                        state = "at_destination"
                    else:
                        state = "holding_bottle" if action.target == "bottle" else "holding_tote"
                    if possession.state != "held":
                        blocked = blocked or possession.detail
                elif action.verb == "recover":
                    state = "ready"
                else:
                    state = "loaded" if action.target == site.roles.item else "delivered"
            else:
                state = receipt.state
        elif not self.feedback.bottle_only and self.feedback.source_loaded(now):
            state = "loaded"
        if (
            state == "loaded"
            and self.execution
            and isinstance(self.execution.program, PackingProgram)
        ):
            prior = self.execution.program.stock
            seen = self.execution.program.observed_release
            if seen and seen.view and seen.view.learned:
                if seen.loose_count or not seen.packed_count:
                    state = "ready"
            elif prior and prior.loose_count > 1:
                state = "ready"
        if self.feedback.bottle_only and state == "loaded":
            # Keep the completed receipt until the camera sees a new bottle
            # and the insertion pocket is vacant again.
            assert receipt and self.execution and self.execution.finished_at is not None
            try:
                self.feedback.stock(now, "ready", after=self.execution.finished_at)
            except ValueError:
                blocked = blocked or receipt.detail
            else:
                state = "ready"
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
        position: Position | None = None
        bottle: Position | None = None
        slot: Position | None = None
        destination = (*site.goal_xy_m, site.destination.height)
        alignment = False
        # The task chooses which object to move. A visible loose item
        # can coexist with a graspable tote. Plan the two independently.
        learned = self.candidate.perception_sha256 is not None and not self.feedback.bottle_only
        tote_reason = blocked
        tote_position: Position | None = None
        if learned and state == "ready" and not blocked:
            try:
                tote_position = tuple(self._plan(now, False, actual).tote)
            except ValueError as exc:
                tote_reason = str(exc)
        repeat_pick = learned
        observed_load: int | None = None
        if state == "ready" or (state == "loaded" and not self.feedback.bottle_only):
            try:
                approach = self._plan(now, state == "ready", actual)
                position = tuple(approach.tote)
                if approach.stock and approach.stock.bottle is not None:
                    repeat_pick = learned or approach.stock.loose_count > 1
                    bottle = tuple(approach.stock.bottle)
                    slot = tuple(approach.stock.insertion)
                if approach.stock and approach.stock.view and approach.stock.view.learned:
                    observed_load = approach.stock.packed_count
                alignment = bool(approach.stages)
            except ValueError as exc:
                blocked = blocked or str(exc)
        elif state == "holding_bottle":
            # The raised hand occludes the pocket. Preview the same measured
            # target that was selected after the last alignment.
            assert self.execution and isinstance(self.execution.program, PackingProgram)
            stock = self.execution.program.stock
            assert stock is not None
            slot = tuple(stock.insertion)
        elif state not in ("holding_tote", "at_destination", "loaded"):
            assert receipt is not None
            blocked = blocked or (
                "Motion in progress"
                if state == "running"
                else receipt.detail
                if self.feedback.bottle_only
                else "Reset scene via Control → Expand → Restart Stack"
            )

        def unavailable(requires: str, message: str) -> str | None:
            return blocked or (None if state == requires else message)

        if state in ("ready", "loaded"):
            detail = blocked or (
                "Step into position and check the bottles again"
                if alignment
                else "Ready to load the loose bottle"
                if state == "ready"
                else f"Camera estimates {observed_load} inside the tote"
                if observed_load is not None
                else "Tote loaded"
            )
        else:
            assert receipt is not None
            detail = receipt.detail
            if blocked and (
                recovery
                or isinstance(self.stopped, PackingRecovery)
                or state in ("holding_bottle", "holding_tote", "at_destination", "interrupted")
            ):
                detail = blocked
        return ActionContext(
            revision=revision,
            frame_id="survey",
            source="Registered G1 head depth and Dex1 shafts",
            candidate_name=self.candidate.name,
            candidate_sha256=self.digest,
            state=state,
            detail=detail,
            possession=possession,
            offers=self._offers(
                *recovery,
                ActionOffer(
                    verb="load",
                    target=site.roles.item,
                    object_name=site.roles.item_name,
                    label="Load one bottle",
                    position=position,
                    requires=("ready",),
                    produces="loaded",
                    reason=unavailable(
                        "ready",
                        "Tote already loaded" if state == "loaded" else "Finish the current grasp",
                    ),
                    method="Line up with the observed tote, grasp the selected bottle and observe the placement",
                ),
                ActionOffer(
                    verb="deliver",
                    target=site.roles.destination,
                    object_name=site.destination.name,
                    position=destination,
                    label="Deliver the loaded tote",
                    requires=("loaded",),
                    produces="delivered",
                    reason=unavailable("loaded", "Load the loose bottle first"),
                    method="Lift with both hands, turn, place on the measured worktop and verify",
                ),
                ActionOffer(
                    verb="pick",
                    target="bottle",
                    label="Pick up the bottle",
                    object_name="Loose pump bottle",
                    position=bottle,
                    requires=("ready", "loaded") if repeat_pick else ("ready",),
                    produces="holding_bottle",
                    reason=unavailable("ready", "Select a loose bottle with free hands"),
                    method="Approach and lift with the nearer hand, then maintain the grasp",
                ),
                ActionOffer(
                    verb="place",
                    target=site.roles.item,
                    label="Place in the tote",
                    object_name=site.roles.item_name,
                    position=slot,
                    requires=("holding_bottle",),
                    produces="loaded",
                    reason=unavailable("holding_bottle", "Pick up the bottle first"),
                    method="Insert in the measured pocket, release and observe the tote",
                ),
                ActionOffer(
                    verb="pick",
                    target=site.roles.item,
                    label="Pick up the tote",
                    object_name=site.roles.item_name,
                    position=tote_position or position,
                    requires=("ready", "loaded") if learned else ("loaded",),
                    produces="holding_tote",
                    reason=tote_reason
                    if learned and state == "ready"
                    else unavailable("loaded", "Select a tote with free hands"),
                    method="Pinch both rims and lift until the tote clears the worktop",
                ),
                ActionOffer(
                    verb="carry",
                    target=site.roles.destination,
                    label="Carry to the worktop",
                    object_name=site.destination.name,
                    position=destination,
                    requires=("holding_tote",),
                    produces="at_destination",
                    reason=unavailable("holding_tote", "Pick up the tote first"),
                    method="Walk to the opposite bench and center the load above the worktop",
                ),
                ActionOffer(
                    verb="place",
                    target=site.roles.destination,
                    label="Place on the worktop",
                    object_name=site.destination.name,
                    position=destination,
                    requires=("at_destination",),
                    produces="delivered",
                    reason=unavailable("at_destination", "Carry to the receiving worktop first"),
                    method="Lower onto the worktop, release, withdraw and verify the contents",
                    via=Action(verb="carry", target=site.roles.destination),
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
        if not self._supports(action):
            raise ValueError("This action and target are unavailable")
        if action.verb == "recover":
            pickup = self.interrupted_pickup
            if pickup is None or action.target != self.feedback.site.roles.source:
                raise ValueError("No interrupted pickup at this bench")
            self.feedback.check_pickup_return(now, pickup.phase, pickup.hand)
            return PackingRecovery(pickup, initial)
        if action.verb in ("place", "carry"):
            run = self.execution
            if not run or not run.running or not isinstance(run.program, PackingProgram):
                raise ValueError("No active grasp")
            program = run.program
            previous = self.current
            program.resume(now, carry=action.verb == "carry")
            if previous and previous.action.verb == "pick":
                self._pickup = previous
        else:
            loading = action.verb == "load" or action.target == "bottle"
            approach = self._plan(now, loading, initial)
            program = PackingProgram(self.candidate, self.feedback, approach, initial)
            if action.verb == "pick":
                program.stop_after = "lift" if loading else "hold"
            self._pickup = None
        self._selected = action
        return program
