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


"""Experiment instrumentation at the applied reference boundary, separate from scoring."""

from __future__ import annotations

from collections.abc import Callable
import json
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, FloatArray
from dimos.robot.unitree.g1.packing import PackingProgram
from dimos.robot.unitree.g1.packing_control import PickupGuidance
from dimos.robot.unitree.g1.pickup_policy import PickupRequest
from dimos.robot.unitree.g1.visual_motion import VisualMotion


def save_references(output: Path, refs: list[dict[str, Any]]) -> None:
    """Save inputs for the next fit from the standard stepped recording."""
    hands = np.full((len(refs), 6, 3), np.nan)
    targets = np.full_like(hands, np.nan)
    wire = np.full((len(refs), 17), np.nan)
    observed = np.full((len(refs), 3), np.nan)
    with (output / "stages.jsonl").open("w") as stages:
        for i, row in enumerate(refs):
            if "inventory" in row:
                observed[i] = row["inventory"]
            if "sonic_wire17" in row:
                hands[i] = row["measured_m"]
                targets[i] = row["target_m"][0]
                wire[i] = row["sonic_wire17"]
            if i and refs[i - 1]["phase"] == row["phase"]:
                continue
            stock = row.get("stock")
            stage: dict[str, Any] = dict(
                phase=row["phase"], t=i / CONTROL_RATE, arm=None, bottle=None, slot=None
            )
            if stock is not None and stock.bottle is not None:
                stage.update(
                    arm=stock.hand, bottle=stock.bottle.tolist(), slot=stock.insertion.tolist()
                )
            print(json.dumps(stage), file=stages)
    np.savez_compressed(
        output / "motion.npz", hand=hands, target=targets, wire=wire, inventory=observed
    )


class MotionTrace(PickupGuidance):
    def __init__(
        self, submit: Callable[[PickupRequest], None], actor: VisualMotion, tick: Callable[[], int]
    ) -> None:
        super().__init__(submit)
        self.actor = actor
        self.tick = tick
        self.samples: list[dict[str, Any]] = []
        self.rows: list[dict[str, Any]] = []

    def track(
        self,
        program: PackingProgram,
        wrists: FloatArray,
        turns: FloatArray,
        inverse: Rotation,
        pitch: float,
    ) -> tuple[float, float | None]:
        hand = program.hand
        before = wrists[hand].copy()
        initial = turns[hand].copy()
        now = self.tick()
        amount, aperture = super().track(program, wrists, turns, inverse, pitch)
        if self.motion is not None and self.actor.samples > len(self.samples):
            self.samples.append(
                dict(
                    image=self.actor.image,
                    history=self.actor.history,
                    capture=round(self.motion.capture * CONTROL_RATE),
                    inference=now,
                    action=self.motion.action,
                    phase=program.phase,
                    hand=hand,
                )
            )
        prior = self.command.opening if program.phase == "lower" else program.openings[hand]
        change = (
            Rotation.from_quat(turns[hand], scalar_first=True)
            * Rotation.from_quat(initial, scalar_first=True).inv()
        ).as_rotvec()
        self.rows.append(
            dict(
                tick=now,
                attempt=self.attempt,
                sample=len(self.samples) - 1 if self.motion is not None else -1,
                applied=np.r_[
                    wrists[hand] - before,
                    change,
                    amount - pitch,
                    0.0 if aperture is None else aperture - prior,
                ],
                filtered=self.applied.copy(),
                active=program.phase,
                arm=hand,
            )
        )
        return amount, aperture

    def save(self, path: Path, count: int) -> None:
        rows: dict[str, Any] = {}
        if self.rows:
            for k in self.rows[0]:
                a = np.asarray([r[k] for r in self.rows])
                z = np.zeros((count, *a.shape[1:]), dtype=a.dtype)
                if k in ("sample", "arm"):
                    z.fill(-1)
                z[[r["tick"] for r in self.rows]] = a
                rows[k] = z
        if self.samples:
            for k in self.samples[0]:
                rows[k] = np.asarray([r[k] for r in self.samples])
        np.savez_compressed(path, **rows)
