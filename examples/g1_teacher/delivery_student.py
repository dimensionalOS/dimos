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

"""Camera decisions at the same pickup and insertion boundaries used in rehearsal."""

from __future__ import annotations

from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

from delivery_motion import Array, Follower, Reach, Segment, View
from delivery_vision import Tracker, layout, rim
from insertion import Insertion
from metric_landmarks import image_input, network
import numpy as np
from placement import InHand, Seat, place_from, seats

from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.robot.unitree.g1.body_reference import BodyTarget


@dataclass(frozen=True)
class Decision:
    stage: str
    bottle: int
    tick: int
    action: str
    scores: list[float]
    observation: list[float]


@dataclass(frozen=True)
class Selector:
    actions: list[str]
    coefficients: list[list[float]]

    def decide(self, stage: str, k: int, tick: int, observation: Array) -> Decision:
        weights = np.asarray(self.coefficients)
        scores = observation @ weights[:-1] + weights[-1]
        return Decision(
            stage,
            k,
            tick,
            self.actions[int(scores.argmax())],
            scores.tolist(),
            observation.tolist(),
        )


class Scene:
    """Visible neighbours in the tote frame, from registered head RGB-D alone."""

    def __init__(self, path: Path) -> None:
        self.net = network(path)
        self.samples: list[tuple[Array, Array, Array]] = []

    def observe(self, tracker: Tracker, s: Segment, tick: int) -> None:
        e = s.ticks
        if s.hand is None or not e["over"] + 15 <= tick <= e["move"] + 20:
            return
        if tick == e["over"] + 15:
            self.samples.clear()
        logits = self.net.run(None, {"overhead": image_input(tracker.overhead)})[0][0]
        xy, probability, edge = layout(logits, tracker.center)
        t, rotation = rim(edge)
        self.samples.append((xy, probability, (xy - t) @ rotation[:2, :2]))
        bases, evidence, local = zip(*self.samples, strict=True)
        self.local = np.median(np.asarray(local), axis=0)
        self.inside = np.median(np.asarray(evidence), axis=0)[:, 1]
        if s.index in (4, 5) and tick < e["lower"]:
            tracker.bottles[s.index, :2] = np.median(np.asarray(bases), axis=0)[s.index]


def gap_target(k: int, local: Array, inside: Array) -> Seat:
    """Aim between the observed neighbours, allowing for the jaw travel time."""
    motion = seats(k)[0]
    x, y, _ = motion.pocket
    side = 1 - 2 * (k % 2)
    if k == 2:
        x = float(local[:2, 0].mean() * np.prod(inside[:2]))
        y = 0.037
    elif k == 3:
        x = 0.48 * local[2, 0] * inside[2]
    else:
        edge = (0.131 + (0.032 + side * local[3, 0])) * 0.5
        x += inside[3] * (side * edge - x)
        opposite = k % 2
        mid = (local[opposite, 1] - 0.035 - 0.080) * 0.5
        y += inside[opposite] * (mid - y)
    cal = Dex1Calibration()
    stroke = 0.005 if k < 4 else 0.003
    lead = round((cal.motor_position(stroke) - cal.command_closed_rad) / 3.0 * 50)
    gap = (cal.motor_position(stroke + 0.007) - cal.command_closed_rad) / (
        cal.command_open_rad - cal.command_closed_rad
    )
    return replace(
        motion,
        pocket=(x, y, 0.048),
        gain=0.175,
        axis_gain=0.09,
        turn_deg=-side * 7.0,
        travel_ticks=97,
        sink_start=119,
        sink_ticks=135,
        pitch_rad=0.147,
        opening=gap,
        open_lead=lead,
        lift_m=0.075,
        lift_start=27,
    )


def held_view(tracker: Tracker, hand: int, view: View) -> InHand:
    body = tracker.body
    wrist = body.wrists[hand]
    return InHand(
        view.pelvis,
        view.wrists_from_load,
        view.bottle_from_tote,
        view.tote_rotation,
        body.grips[hand] - body.root,
        wrist,
        wrist @ tracker.axis,
    )


def placement_observation(tracker: Tracker, view: InHand) -> Array:
    """Bottle up and base in tote axes, followed by the wrist network measurement."""
    return np.concatenate(
        (
            view.up @ view.tote_rotation,
            view.bottle_from_tote @ view.tote_rotation,
            tracker.offset_mm,
            tracker.axis,
            [tracker.contact_logit],
        )
    )


class Student:
    """One forward execution. No access to the evaluator, returned rewards or saved states."""

    def __init__(self, assets: Path, policy: dict[str, Any]) -> None:
        self.scene = Scene(assets / "layout.onnx")
        self.pick = {int(k): Selector(**v) for k, v in policy["pick"].items()}
        self.place = {int(k): Selector(**v) for k, v in policy["place"].items()}
        self.reaches = {
            int(k): {key: Reach(**value) for key, value in m.items()}
            for k, m in policy["reaches"].items()
        }
        self.placement_reaches = {
            int(k): Reach(**v) for k, v in policy["placement_reaches"].items()
        }
        self.decisions: list[Decision] = []

    def pickup(self, s: Segment, tick: int, tracker: Tracker) -> Reach:
        k = s.index
        body = tracker.body
        x = (tracker.bottles[k] - body.root) @ body.pelvis
        decision = self.pick[k].decide("pick", k, tick, x)
        self.decisions.append(decision)
        return self.reaches[k][decision.action]

    def insertion(self, s: Segment, tick: int, tracker: Tracker, view: InHand) -> Seat | Insertion:
        k = s.index
        decision = self.place[k].decide("place", k, tick, placement_observation(tracker, view))
        self.decisions.append(decision)
        if decision.action == "gap":
            return gap_target(k, self.scene.local, self.scene.inside)
        if decision.action == "lower":
            return (Insertion(0.050, 0), Insertion(0.056, 5, 0.011))[k - 2]
        return seats(k)[("straight", "turned").index(decision.action)]


class StudentFollower(Follower):
    """Reuse the pickup controller and transfer its residuals to the chosen placement."""

    def __init__(
        self,
        s: Segment,
        targets: list[BodyTarget | None],
        style: Reach,
        student: Student,
        tracker: Tracker,
    ) -> None:
        super().__init__(s, targets, style)
        self.targets = targets
        self.student = student
        self.tracker = tracker
        self.active: Follower | None = None

    def command(self, i: int, nominal: BodyTarget, view: View) -> BodyTarget:
        s = self.segment
        hand = s.hand
        assert hand is not None
        if i == s.start and s.index in self.student.pick:
            reach = self.student.pickup(s, i, self.tracker)
            self.active = Follower(s, self.targets, reach)
        if s.ticks["move"] + 65 <= i < s.ticks["retract"]:
            held = held_view(self.tracker, hand, view)
            if i == s.ticks["move"] + 65:
                motion = self.student.insertion(s, i, self.tracker, held)
                self.active = place_from(
                    self.active or self,
                    self.targets,
                    motion,
                    reference=self.student.placement_reaches.get(s.index),
                )
            view = held
        if self.active is None:
            return super().command(i, nominal, view)
        return self.active.command(i, nominal, view)
