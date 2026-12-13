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

from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.kitchen_workspace import MAX_AGE, SAGE, SAND, TaskFrame
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution
from dimos.robot.unitree.g1.tin_actions import TinActions
from dimos.robot.unitree.g1.tin_program import TINS, TinTransfer
from dimos.robot.unitree.g1.tote_actions import FREE_MOVES, ToteActions
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame, KitchenObject
from dimos.spec.actions import Action, ActionContext, ActionObject, ActionResult

WorkArea = ToteActions | TinActions


class KitchenActions:
    def __init__(self, bundle: Path | None, model_directory: Path) -> None:
        self.totes = ToteActions(bundle, model_directory)
        self.tins = TinActions()
        self.active: WorkArea = self.totes
        self._last_owner: WorkArea | None = None
        self._loaded_drive_at = -float("inf")
        self._frame: KitchenFrame | None = None
        self._capture = -float("inf")
        self._blocked_drive_at = -float("inf")

    @property
    def drive_reason(self) -> str | None:
        return self.tins.drive_reason if self.active is self.tins else None

    def check_drive(self, moving: bool, now: float, timeout: float) -> str | None:
        """A held stick cannot start walking on release or loss of the load."""
        if not moving:
            self._loaded_drive_at = -float("inf")
            self._blocked_drive_at = -float("inf")
            return None
        reason = self.drive_reason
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
    def carry(self) -> TinTransfer | None:
        transfer = self.tins.transfer
        if (
            self.active is self.tins
            and transfer
            and transfer.waiting
            and self.tins.execution
            and self.tins.execution.running
            and self.tins.state == transfer.tin.held
        ):
            return transfer
        return None

    def begin_walk(self) -> bool:
        """Keep a verified grip across locomotion. Retire the stationary offers."""
        if (transfer := self.carry) is None:
            return False
        if not transfer.carried:
            transfer.carried = True
            self.tins.revision = uuid.uuid4().hex
        return True

    def drive(self, reference: GlobalReference, command: FloatArray, dt: float) -> FloatArray:
        if transfer := self.carry:
            return transfer.drive(reference, self.tins.latest[transfer.tin.name], command, dt)
        return command

    @property
    def unloaded(self) -> bool:
        """The operator is free to walk away without carrying or recovering an object."""
        return self.active.state in ("ready", "retreated", "delivered") and not (
            self.active.execution and self.active.execution.running
        )

    def observe_frame(
        self, frame: KitchenFrame, now: float, wall: float, root: FloatArray | None
    ) -> None:
        if self._frame is None or frame.ts > self._frame.ts:
            self._frame = frame
            self._capture = now - (wall - frame.ts)
        for obj in frame.objects:
            self.observe(obj, now, wall, root)

    def context(
        self, now: float, root: FloatArray, quat: FloatArray, reason: str | None
    ) -> ActionContext:
        """Report observed objects across the room, keeping execution local to one stance."""
        context = self.active.context(now, root, quat, reason)
        # Releasing at a distant surface changes the nearest work area before
        # the orchestrator's next poll. Offers follow location, receipts follow
        # the action that actually ran.
        if self._last_owner is not None and self._last_owner is not self.active:
            context = context.model_copy(
                update={"current": self._last_owner.current, "possession": self.tins.possession}
            )
        frame = self._frame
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
        for key in (*TINS, SAND.tote, SAGE.tote):
            obj = observed.get(key)
            if obj is None or obj.body_path != f"/apartment/{key}":
                continue
            px, py, pz = obj.snapshot.pose[:3]
            collection = None
            destinations = {}
            if key in TINS:
                tin = TINS[key]
                name = tin.label
                hint = "Move closer to this tin"
                if self.active is self.tins:
                    hint = ""
                    if self.tins.in_selection(tin, now):
                        collection = "tins_in_strip"
                        destinations = tin.destinations
            else:
                site = SAND if key == SAND.tote else SAGE
                name = site.label
                hint = "Face this end of the table"
                if self.active is self.totes and self.totes.site is site:
                    hint = ""
            objects.append(
                ActionObject(
                    target=key,
                    name=name,
                    position=(px, py, pz),
                    distance_m=hypot(px - x, py - y),
                    hint=hint,
                    collection=collection,
                    destinations=destinations,
                )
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
        if root is None or not self.unloaded:
            return
        sample = self.tins.latest.get(name)
        if sample is None or not 0 <= now - sample.observation.time <= MAX_AGE:
            return
        frame = sample.frame
        x, y, _ = frame.rotation.apply(root) + frame.origin
        # Select by the current observations. A tin can change supports or
        # exchange positions with its neighbour. Keep active grasps pinned.
        nearest = min(
            (
                hypot(x - m.observation.object_position[0], y - m.observation.object_position[1])
                for key, m in self.tins.latest.items()
                if key not in self.tins.invalid and 0 <= now - m.observation.time <= MAX_AGE
            ),
            default=float("inf"),
        )
        tote_distance = min(hypot(x - site.center[0], y - site.center[1]) for site in (SAND, SAGE))
        margin = 0.10 if self.active is self.tins else 0.0
        selected: WorkArea = (
            self.tins if nearest < min(1.05, tote_distance) + margin else self.totes
        )
        if selected is not self.active:
            self.active = selected
            self.active.revision = uuid.uuid4().hex

    def start(self, action: Action, execution: ProgramExecution) -> ActionResult:
        result = self.active.start(action, execution)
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
    ) -> PoseProgram | None:
        if isinstance(self.active, TinActions):
            return self.active.prepare(
                action, previous, neutral, now, linear, angular, actual=actual
            )
        if action.verb in FREE_MOVES:
            return self.active.prepare_move(action, previous, neutral, now, linear, angular)
        if action.verb == "pick":
            return self.active.prepare(actual, now)
        # A carry or place resumes the original grasp with all corrections.
        return None
