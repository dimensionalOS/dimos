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

"""Compile the demonstrated control references once and run from a sensor-only candidate.

The training tape includes absolute object poses, exact joint states and
actuator commands. A camera program uses the retired body requests and
relative targets for each gesture. It has no need for a live simulation,
model body identifiers or a copy of the training rollout.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
from typing import Any

from delivery_motion import Follower, Pinch, Reach, Segment
from insertion import Insertion, Lower
import numpy as np
from numpy.typing import NDArray

from dimos.robot.unitree.g1.body_reference import BodyTarget


@dataclass(frozen=True)
class Program:
    segments: list[Segment]
    phase: NDArray[np.str_]
    actions: list[Reach | Pinch]
    placement: dict[int, Insertion]

    def follower(self, k: int, targets: list[BodyTarget | None]) -> Follower:
        action = self.actions[k]
        if k in self.placement:
            assert isinstance(action, Reach)
            return Lower(self.segments[k], targets, action, self.placement[k])
        return Follower(self.segments[k], targets, action)

    def write(self, directory: Path) -> list[dict[str, Any]]:
        """Return the portable recipe and write the corresponding sampled references."""
        recipe = []
        for s, move in zip(self.segments, self.actions, strict=True):
            step = dict(hand=s.hand, ticks=s.ticks, stop=s.stop, motion=asdict(move))
            if s.index in self.placement:
                step["placement"] = asdict(self.placement[s.index])
            recipe.append(step)
        np.savez_compressed(
            directory / "references.npz",
            grips=np.concatenate([s.grips for s in self.segments]),
            placed=np.concatenate([s.placed for s in self.segments]),
            phases=self.phase,
        )
        return recipe

    @classmethod
    def read(cls, entrypoint: Path) -> Program:
        steps = json.loads(entrypoint.read_bytes())["steps"]
        with np.load(entrypoint.with_name("references.npz")) as arrays:
            grips, placed, phase = arrays["grips"], arrays["placed"], arrays["phases"]
        start = 0
        segments = []
        moves: list[Reach | Pinch] = []
        placement = {}
        for k, row in enumerate(steps):
            hand, stop = row["hand"], row["stop"]
            segments.append(
                Segment(k, start, stop, hand, row["ticks"], grips[start:stop], placed[start:stop])
            )
            moves.append((Pinch if hand is None else Reach)(**row["motion"]))
            if "placement" in row:
                placement[k] = Insertion(**row["placement"])
            start = stop
        return cls(segments, phase, moves, placement)
