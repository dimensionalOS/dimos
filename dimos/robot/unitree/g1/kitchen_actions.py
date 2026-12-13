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

from pathlib import Path
import uuid

from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.robot.unitree.g1.kitchen_workspace import MAX_AGE
from dimos.robot.unitree.g1.manipulation import PoseProgram
from dimos.robot.unitree.g1.tin_actions import TinActions
from dimos.robot.unitree.g1.tin_program import RIGHT, TINS
from dimos.robot.unitree.g1.tote_actions import FREE_MOVES, ToteActions
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame, KitchenObject
from dimos.spec.actions import Action

WorkArea = ToteActions | TinActions


class KitchenActions:
    def __init__(self, bundle: Path | None, model_directory: Path) -> None:
        self.totes = ToteActions(bundle, model_directory)
        self.tins = TinActions()
        self.active: WorkArea = self.totes

    @property
    def unloaded(self) -> bool:
        """The operator is free to walk away without carrying or recovering an object."""
        return self.active.state in ("ready", "retreated", "delivered") and not (
            self.active.execution and self.active.execution.running
        )

    def observe_frame(
        self, frame: KitchenFrame, now: float, wall: float, root: FloatArray | None
    ) -> None:
        for obj in frame.objects:
            self.observe(obj, now, wall, root)

    def observe(
        self, message: KitchenObject, now: float, wall: float, root: FloatArray | None
    ) -> None:
        name = message.snapshot.entity
        if name not in TINS:
            self.totes.observe(message, now, wall, root)
            return
        self.tins.observe(message, now, wall)
        # One decision per object frame. Derive position from the measured
        # spawn, never from the identity of the last object to move.
        if name != RIGHT.name or root is None or not self.unloaded:
            return
        sample = self.tins.latest.get(name)
        if sample is None or self.tins.invalid or not 0 <= now - sample.observation.time <= MAX_AGE:
            return
        frame = sample.frame
        x, y, _ = frame.rotation.apply(root) + frame.origin
        margin = 0.12 if self.active is self.tins else 0.0
        selected: WorkArea = (
            self.tins
            if abs(x + 1.30) < 0.56 + margin and 0.48 - margin < y < 1.38 + margin
            else self.totes
        )
        if selected is not self.active:
            self.active = selected
            self.active.revision = uuid.uuid4().hex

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
            return self.active.prepare(action, previous, neutral, now, linear, angular)
        if action.verb in FREE_MOVES:
            return self.active.prepare_move(action, previous, neutral, now, linear, angular)
        if action.verb == "pick":
            return self.active.prepare(actual, now)
        # A carry or place resumes the original grasp with all corrections.
        return None
