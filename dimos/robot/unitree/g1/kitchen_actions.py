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

"""Select the nearby kitchen work area between interactions, never during a grasp."""

from math import hypot
from pathlib import Path
import uuid

from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.kitchen_walk import AisleWalk
from dimos.robot.unitree.g1.kitchen_workspace import MAX_AGE, SAGE, SAND, TOTE_SITES, TaskFrame
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution
from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses
from dimos.robot.unitree.g1.tin_actions import TinActions
from dimos.robot.unitree.g1.tin_program import TINS, TinTransfer
from dimos.robot.unitree.g1.tote_actions import FREE_MOVES, ToteActions
from dimos.robot.unitree.g1.tote_program import ToteProgram
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame, KitchenObject
from dimos.spec.actions import Action, ActionContext, ActionObject, ActionOffer, ActionResult

WorkArea = ToteActions | TinActions


def _check_path(
    offer: ActionOffer, x: float, y: float, obstacles: list[ActionObject]
) -> ActionOffer:
    """A detached load frees the hands, but can obstruct a particular stance."""
    if offer.reason or offer.verb not in ("approach", "step_back", "recover", "pick", "slide"):
        return offer
    dx = dy = 0.0
    if offer.position and offer.verb in FREE_MOVES:
        dx, dy = offer.position[0] - x, offer.position[1] - y
    for item in obstacles:
        px, py = item.position[0] - x, item.position[1] - y
        t = min(1.0, max(0.0, (px * dx + py * dy) / max(dx * dx + dy * dy, 1e-9)))
        # A small tote on its side spans 24 cm from its origin. Allow
        # another 32 cm for the split stance, toes and tracking error.
        if hypot(px - t * dx, py - t * dy) < 0.56:
            return offer.model_copy(
                update={"reason": f"Step clear of the {item.name.lower()} on the floor"}
            )
    return offer


class KitchenActions:
    def __init__(
        self, bundle: Path | None, model_directory: Path, *, surveyed: bool = False
    ) -> None:
        self.totes = ToteActions(bundle, model_directory, surveyed=surveyed)
        self.tins = TinActions()
        self.active: WorkArea = self.totes
        self._last_owner: WorkArea | None = None
        self._loaded_drive_at = -float("inf")
        self._frame: KitchenFrame | None = None
        self._capture = -float("inf")
        self._blocked_drive_at = -float("inf")

    @property
    def drive_reason(self) -> str | None:
        return self.active.drive_reason

    def check_drive(self, moving: bool, now: float, timeout: float) -> str | None:
        """A held stick cannot start walking on release or loss of the load."""
        if not moving:
            self._loaded_drive_at = -float("inf")
            self._blocked_drive_at = -float("inf")
            return None
        reason = self.drive_reason
        if self.tins.walk is not None:
            reason = "Walk cancelled. Release drive before taking over"
            self.tins.stop_walk(reason)
        if (
            reason
            or now - self._blocked_drive_at <= timeout
            or (not self.carry and now - self._loaded_drive_at <= timeout)
        ):
            self._blocked_drive_at = now
            return reason or "Release drive before walking"
        if self.carry:
            self._loaded_drive_at = now
        return None

    @property
    def carry(self) -> TinTransfer | ToteProgram | None:
        return self.active.carry

    def begin_walk(self) -> bool:
        """Keep a verified grip across locomotion. Retire the stationary offers."""
        if (transfer := self.carry) is None or self.drive_reason:
            return False
        if not transfer.carried:
            transfer.carried = True
            self.active.revision = uuid.uuid4().hex
        return True

    def drive(self, reference: GlobalReference, command: FloatArray, dt: float) -> FloatArray:
        transfer = self.carry
        if isinstance(transfer, ToteProgram):
            return self.totes.drive(reference, command, dt)
        if transfer:
            if command.any() and not self.tins.walk:
                self.tins.manual_drive()
            return transfer.drive(reference, self.tins.latest[transfer.tin.name], command, dt)
        return command

    @property
    def unloaded(self) -> bool:
        """The operator is free to walk away without carrying or recovering an object."""
        if isinstance(self.active, ToteActions):
            return self.active.unloaded
        return self.active.state == "ready" and not (
            self.active.execution and self.active.execution.running
        )

    def observe_frame(
        self, frame: KitchenFrame, now: float, wall: float, root: FloatArray | None
    ) -> None:
        if self._frame and frame.ts <= self._frame.ts:
            return
        self._frame = frame
        # Use the same capture convention as each object. Two conversions
        # of one nanosecond stamp can straddle the current float by one ulp.
        age = wall - frame.ts
        self._capture = now - max(0.0, age) if age >= -0.005 else -float("inf")
        # One solve can both retire a dropped load and enable an unrelated
        # pickup. Never select using a mixture of the new and previous solve.
        observed = {obj.snapshot.entity: obj for obj in frame.objects}
        for name in TINS:
            if name in observed:
                self.tins.observe(observed[name], now, wall)
            elif name in self.tins.latest:
                self.tins.invalidate(
                    name, f"{TINS[name].label} missing from the current observation"
                )
        # Update the load in hand before considering any change of focus.
        # A simultaneous release and another observation must give the
        # same answer regardless of their order on the transport.
        current = self.totes.site.tote
        if current in observed:
            self.totes.observe(observed[current], now, wall, root)
        else:
            self.totes.invalidate("Selected tote missing from the current observation")
        if root is not None and self.unloaded:
            # Apply focus hysteresis against the old selection once. Visiting
            # candidates in registry order can lock onto a farther neighbour.
            try:
                frame_pose = TaskFrame.from_object(frame.objects[0])
            except ValueError:
                return
            x, y, _ = frame_pose.rotation.apply(root) + frame_pose.origin
            candidates = sorted(
                (hypot(x - item.snapshot.pose[0], y - item.snapshot.pose[1]), key)
                for key, item in observed.items()
                if key != current and key in TOTE_SITES
            )
            for _, key in candidates:
                self.totes.observe(observed[key], now, wall, root)
                if self.totes.site.tote != current:
                    break
        self._select(now, root)

    def aisle_observed(self, now: float) -> bool:
        frame = self._frame
        return bool(
            frame
            and 0 <= now - self._capture <= MAX_AGE
            and frame.objects[0].frame_id == "apartment"
            and frame.objects[0].snapshot.backend == "mujoco"
            and {
                o.snapshot.entity
                for o in frame.objects
                if o.body_path == f"/apartment/{o.snapshot.entity}"
            }
            >= {*TINS, SAND.tote, SAGE.tote}
        )

    def surveyed_context(
        self, context: ActionContext, root: FloatArray | None, frame_id: str
    ) -> ActionContext:
        """Attach only the currently visible, registered item to the action menu."""
        tote = self.totes
        objects: tuple[ActionObject, ...] = ()
        if (
            root is not None
            and tote.latest
            and not tote.problem
            and context.age_s is not None
            and 0 <= context.age_s <= MAX_AGE
        ):
            pt = tote.latest.observation.object_position
            objects = (
                ActionObject(
                    target=tote.site.tote,
                    name=tote.site.label,
                    position=pt,
                    distance_m=hypot(root[0] - pt[0], root[1] - pt[1]),
                    hint="Surveyed RGB-D and estimated grip",
                    destinations={
                        "source": tote.site.target("table"),
                        "destination": tote.site.target("counter"),
                    },
                ),
            )
        return context.model_copy(
            update={
                "frame_id": frame_id,
                "source": "rgbd_dex1",
                "objects": objects,
            }
        )

    def context(
        self, now: float, root: FloatArray, quat: FloatArray, reason: str | None
    ) -> ActionContext:
        """Report observed objects across the room, keeping execution local to one stance."""
        frame = self._frame
        aisle = self.aisle_observed(now)
        if isinstance(self.active, TinActions):
            context = self.active.context(now, root, quat, reason, aisle=aisle)
        else:
            context = self.active.context(now, root, quat, reason)
        # Releasing at a distant surface changes the nearest work area before
        # the orchestrator's next poll. Offers follow location, receipts follow
        # the action that actually ran.
        if self._last_owner is not None and self._last_owner is not self.active:
            context = context.model_copy(
                update={
                    "current": self._last_owner.current,
                    "possession": self._last_owner.possession,
                }
            )
        if frame is None or not 0 <= now - self._capture <= MAX_AGE:
            return context
        first = frame.objects[0]
        if first.frame_id != context.frame_id or first.snapshot.backend != "mujoco":
            return context
        try:
            transform = TaskFrame.from_object(first)
        except ValueError:
            return context
        x, y, _ = transform.rotation.apply(root) + transform.origin
        observed = {obj.snapshot.entity: obj for obj in frame.objects}
        objects = []
        # A stable order matters when both tins can be moved in one run.
        for key in (*TINS, *TOTE_SITES):
            obj = observed.get(key)
            if obj is None or obj.body_path != f"/apartment/{key}":
                continue
            px, py, pz = obj.snapshot.pose[:3]
            collections: tuple[str, ...] = ()
            destinations = {}
            if key in TINS:
                tin = TINS[key]
                name = tin.label
                hint = (
                    "Move closer to this tin"
                    if self.unloaded
                    else (self.drive_reason or "Finish the tote interaction first")
                )
                if self.active is self.tins:
                    hint = ""
                    if self.tins.on_table(tin, now):
                        collections = ("tins_on_table",)
                        if self.tins.upright_on_table(tin, now):
                            if tin.in_strip(self.tins.latest[tin.name]):
                                collections += ("tins_in_strip",)
                                destinations = tin.destinations
                            if aisle:
                                destinations["counter"] = f"{tin.name}/counter"
            else:
                site = TOTE_SITES[key]
                name = site.label
                hint = "On the floor, out of reach" if pz < 0.5 else "Move closer to this tote"
                if self.active is self.totes and self.totes.site is site:
                    hint = ""
            objects.append(
                ActionObject(
                    target=key,
                    name=name,
                    position=(px, py, pz),
                    distance_m=hypot(px - x, py - y),
                    hint=hint,
                    collections=collections,
                    destinations=destinations,
                )
            )
        obstacles = [o for o in objects if o.target not in TINS and o.position[2] < 0.5]
        if obstacles and self.unloaded:
            offers = tuple(_check_path(o, x, y, obstacles) for o in context.offers)
            if all(o.reason for o in offers):
                reason = next(
                    (
                        after.reason
                        for before, after in zip(context.offers, offers, strict=True)
                        if not before.reason
                    ),
                    reason,
                )
            context = context.model_copy(
                update={"offers": offers, "detail": reason or context.detail}
            )
        return context.model_copy(update={"objects": tuple(objects)})

    def observe(
        self, message: KitchenObject, now: float, wall: float, root: FloatArray | None
    ) -> None:
        name = message.snapshot.entity
        if name not in TINS:
            self.totes.observe(message, now, wall, root)
            return
        self.tins.observe(message, now, wall)
        self._select(now, root)

    def _select(self, now: float, root: FloatArray | None) -> None:
        if root is None or not self.unloaded or self.tins.walk is not None:
            return
        samples = [
            m
            for key, m in self.tins.latest.items()
            if key not in self.tins.invalid and 0 <= now - m.observation.time <= MAX_AGE
        ]
        if not samples:
            return
        frame = samples[0].frame
        x, y, _ = frame.rotation.apply(root) + frame.origin
        # Select by the current observations. A tin can change supports or
        # exchange positions with its neighbour. Keep active grasps pinned.
        nearest = min(
            hypot(x - m.observation.object_position[0], y - m.observation.object_position[1])
            for m in samples
        )
        tote_distance = self.totes.distance(now, root)
        margin = 0.10 if self.active is self.tins else 0.0
        selected: WorkArea = (
            self.tins if nearest < min(1.05, tote_distance) + margin else self.totes
        )
        if selected is not self.active:
            self.active = selected
            self.active.revision = uuid.uuid4().hex

    def start(
        self,
        action: Action,
        execution: ProgramExecution | AisleWalk,
        *,
        previous: KeypointPoses | None = None,
        visit_id: str | None = None,
    ) -> ActionResult:
        if isinstance(execution, AisleWalk):
            result = self.tins.start_walk(action, execution)
        elif isinstance(self.active, ToteActions):
            result = self.active.start(action, execution, previous=previous)
        else:
            result = self.active.start(action, execution, visit_id=visit_id)
        self._last_owner = self.active
        return result

    def prepare(
        self,
        action: Action,
        actual: KeypointPoses,
        previous: KeypointPoses,
        neutral: KeypointPoses,
        now: float,
        linear: float,
        angular: float,
        *,
        completing_visit: bool = False,
    ) -> PoseProgram | AisleWalk | None:
        if isinstance(self.active, TinActions):
            if self.aisle_observed(now) and not completing_visit:
                if walk := self.active.plan_walk(action, actual, now):
                    return walk
            if action.verb == "navigate":
                raise ValueError("A crossing requires a complete, fresh view of the aisle")
            return self.active.prepare(
                action, previous, neutral, now, linear, angular, actual=actual
            )
        if action.verb == "navigate":
            raise ValueError("A crossing requires a verified table grasp")
        if action.verb in FREE_MOVES:
            return self.active.prepare_move(action, previous, neutral, now, linear, angular)
        if action.verb == "pick":
            program = self.active.prepare(actual, now)
            start = self.active.fresh(now).frame.task(previous)
            first, *rest = program.stages
            program.stages = (first.from_pose(start, linear, angular), *rest)
            return program
        # A carry or place resumes the original grasp with all corrections.
        return None
