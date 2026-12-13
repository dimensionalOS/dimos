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

"""One-handed clearing of the two measured tins at the long kitchen table edge.

The Global tracker owns all motion. Its finite reference clock does not judge
the result. This binding separately requires fresh contact, displacement,
settled support, an undisturbed neighbour and cleared hands.
"""

from dataclasses import replace
from pathlib import Path
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.robot.unitree.g1.kitchen_workspace import MAX_AGE, Measurement
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution
from dimos.robot.unitree.g1.tin_program import (
    APPROACH,
    AWAY,
    DIAMETER,
    EDGE,
    HEIGHT,
    MIN_SLIDE,
    RIGHT,
    TINS,
    Tin,
)
from dimos.simulation.scenes.kitchen_living.observations import KitchenObject
from dimos.spec.actions import Action, ActionContext, ActionOffer, ActionResult


def _tilted(m: Measurement, degrees: float) -> bool:
    q = m.observation.object_orientation
    return q is None or bool(
        Rotation.from_quat(q, scalar_first=True).as_matrix()[2, 2] < np.cos(np.deg2rad(degrees))
    )


def _resting(m: Measurement) -> bool:
    obs = m.observation
    return (
        abs(obs.clearance) < 0.005
        and 1.0 <= obs.support_force <= 2.7
        and m.speed < 0.02
        and m.spin < 0.22
        and m.robot_force < 0.2
        and not _tilted(m, 3)
    )


def _alignment(root: FloatArray, quat: FloatArray) -> str | None:
    _, angle = EDGE.errors(root, quat)
    offset = abs(root[0] - EDGE.root[0])
    if angle > 0.083:
        return f"Line up at the tins first. Heading error {np.degrees(angle):.1f}°"
    if offset > 0.037:
        return f"Line up at the tins first. Sideways offset {offset * 100:.1f} cm"
    if not 0.698 <= root[1] <= 0.753:
        depth = float(root[1] - np.clip(root[1], 0.698, 0.753))
        direction = "far from" if depth > 0 else "close to"
        return f"Line up at the tins first. {abs(depth) * 1000:.1f} mm too {direction} the edge"
    return None


class TinActions:
    """Bind the two hands to observed tins, with one active physical outcome."""

    def __init__(self) -> None:
        self.digest = digest(Path(__file__).with_name("tin_program.py"))
        self.revision = uuid.uuid4().hex
        self.latest: dict[str, Measurement] = {}
        self.capture: dict[str, float] = {}
        self.invalid: dict[str, str] = {}
        self.settled: dict[str, float] = {}
        self.execution: ProgramExecution | None = None
        self.current: ActionResult | None = None
        self.state = "ready"
        self.selected: Tin | None = None
        self.initial: dict[str, Measurement] = {}
        self.touched = False
        self.problem: str | None = None

    def observe(self, message: KitchenObject, now: float, wall: float) -> None:
        name, stamp = message.snapshot.entity, message.snapshot.ts
        if name not in TINS or stamp <= self.capture.get(name, -float("inf")):
            return
        gap = stamp - self.capture.get(name, stamp)
        self.capture[name] = stamp
        if gap > 0.04 + 1e-6:
            self.settled.pop(name, None)
        try:
            age = wall - stamp
            if not -0.005 <= age <= MAX_AGE:
                raise ValueError("Tin capture clock is stale or ahead of the host")
            m = Measurement.cylinder(
                message, now - max(0.0, age), name, diameter=DIAMETER, height=HEIGHT
            )
            self.latest[name] = m
            self.invalid.pop(name, None)
            if _resting(m):
                self.settled.setdefault(name, stamp)
            else:
                self.settled.pop(name, None)
            if self.execution and self.execution.running:
                if gap > MAX_AGE:
                    raise ValueError("Observation gap during the interaction")
                self._watch(name, m)
        except ValueError as exc:
            self.settled.pop(name, None)
            if self.execution and self.execution.running:
                self.problem = self.problem or str(exc)
            else:
                self.invalid[name] = str(exc)

    def _watch(self, name: str, m: Measurement) -> None:
        start = self.initial[name]
        if (
            np.linalg.norm(start.frame.origin - m.frame.origin) > 1e-5
            or (start.frame.rotation.inv() * m.frame.rotation).magnitude() > 1e-5
        ):
            raise ValueError("Work frame changed during the interaction")
        if _tilted(m, 8) or abs(m.observation.clearance) > 0.01:
            raise ValueError(f"{TINS[name].label} tipped or left the work surface")
        delta = np.asarray(m.observation.object_position) - start.observation.object_position
        if self.selected is None or name != self.selected.name:
            if m.robot_force > 0.2 or np.linalg.norm(delta) > 0.004:
                raise ValueError(f"Unexpected contact or motion at the {TINS[name].label.lower()}")
            return
        hand = self.selected.hand
        if m.robot_force - m.pad_loads[hand] > 0.2:
            raise ValueError("Tin contact outside the selected fingers")
        if m.pad_loads[hand] > 0.2:
            if not self.execution or self.execution.program.phase not in (
                "lower",
                "slide",
                "unload",
            ):
                raise ValueError("Unexpected finger contact outside the slide")
            self.touched = True
        if not self.touched and np.linalg.norm(delta) > 0.006:
            raise ValueError("Tin moved before finger contact")
        if abs(delta[1]) > 0.05 or not -0.008 <= self.selected.direction * delta[0] <= 0.16:
            raise ValueError("Tin left the slide corridor")

    def fresh(self, now: float) -> Measurement:
        if self.execution and self.execution.running and self.problem:
            raise ValueError(self.problem)
        if self.invalid:
            raise ValueError(next(iter(self.invalid.values())))
        if len(self.latest) != 2:
            raise ValueError("Waiting for both tins")
        if any(not 0 <= now - m.observation.time <= MAX_AGE for m in self.latest.values()):
            raise ValueError("Tin measurements have expired")
        a, b = self.latest.values()
        if (
            np.linalg.norm(a.frame.origin - b.frame.origin) > 1e-5
            or (a.frame.rotation.inv() * b.frame.rotation).magnitude() > 1e-5
        ):
            raise ValueError("Tin measurements disagree about the work frame")
        return self.latest[self.selected.name if self.selected else RIGHT.name]

    def _stable(self) -> bool:
        return all(
            name in self.settled and self.capture[name] - self.settled[name] >= 0.45
            for name in TINS
        )

    def context(
        self, now: float, root: FloatArray, quat: FloatArray, reason: str | None
    ) -> ActionContext:
        robot = None
        aligned = back = None
        try:
            frame = self.fresh(now).frame
            robot = frame.rotation.apply(root) + frame.origin
            turn = frame.rotation * Rotation.from_quat(quat, scalar_first=True)
            orientation = turn.as_quat(scalar_first=True)
            distance, angle = EDGE.errors(robot, orientation)
            if not self._stable():
                reason = (
                    reason or "Wait for both tins to stand still, supported and clear of the hands"
                )
            if (
                abs(robot[0] - EDGE.root[0]) > 0.43
                or not 0.63 <= robot[1] <= 1.31
                or abs(robot[2] - 0.77) > 0.10
                or angle > 0.81
                or turn.as_matrix()[2, 2] < 0.94
            ):
                reason = reason or "Face the tins from the clear side of the table"
            aligned = _alignment(robot, orientation)
            if distance > 0.19 or angle > 0.2:
                back = "Line up before stepping back"
        except ValueError as error:
            reason = reason or str(error)
        running = self.current and self.current.state == "running"
        offers: list[ActionOffer] = []

        def offer(
            verb: str,
            target: str,
            label: str,
            name: str,
            point: FloatArray,
            blocked: str | None = None,
        ) -> None:
            offers.append(
                ActionOffer(
                    verb=verb,
                    target=target,
                    label=label,
                    object_name=name,
                    position=(float(point[0]), float(point[1]), float(point[2])),
                    distance_m=float(np.linalg.norm(robot[:2] - point[:2]))
                    if robot is not None
                    else None,
                    requires=("interrupted",) if verb == "recover" else ("ready",),
                    produces="ready",
                    reason=(
                        "An action is running"
                        if running
                        else reason
                        or blocked
                        or (
                            "Reset the stance first"
                            if self.state == "interrupted" and verb != "recover"
                            else None
                        )
                    ),
                )
            )

        if self.state == "interrupted":
            offer("recover", "tins", "Reset stance", "Sorting table", EDGE.root)
        for tin in TINS.values():
            obj = self.latest.get(tin.name)
            if obj:
                offer(
                    "slide",
                    tin.name,
                    "Slide right" if tin.hand else "Slide left",
                    tin.label,
                    np.asarray(obj.observation.object_position),
                    tin.blocked(obj) or aligned,
                )
        cleared = None
        if (
            not (running or reason)
            and self.state == "ready"
            and not any(tin.in_strip(self.latest[tin.name]) for tin in TINS.values())
        ):
            status = (
                "Tins apart"
                if all(tin.apart(self.latest[tin.name]) for tin in TINS.values())
                else "Tins outside the starting strip"
            )
            cleared = status + (". Walk to another side of the table" if back else ". Back away")
        offer("approach", "tins", "Line up at tins", "Sorting table", EDGE.root, cleared)
        offer("step_back", "tins", "Back away", "Sorting table", AWAY.root, back)
        if not running and aligned:
            offers.sort(key=lambda item: item.verb not in ("approach", "recover"))
        elif (
            not running
            and self.state == "ready"
            and not any(o.verb == "slide" and not o.reason for o in offers)
        ):
            offers.sort(key=lambda item: item.verb != "step_back")
        return ActionContext(
            revision=self.revision,
            frame_id="apartment",
            source="simulator_truth",
            candidate_name="Tin slide",
            candidate_sha256=self.digest,
            state=self.state,
            age_s=max(
                (max(0.0, now - m.observation.time) for m in self.latest.values()), default=None
            ),
            detail=self._detail()
            if running
            else reason or cleared or "Slide the tins apart with one hand",
            offers=tuple(offers),
            current=self.current,
        )

    def prepare(
        self,
        action: Action,
        previous: KeypointPoses,
        neutral: KeypointPoses,
        now: float,
        linear: float,
        angular: float,
    ) -> PoseProgram:
        frame = self.fresh(now).frame
        if action.verb == "slide":
            tin = TINS[action.target]
            return tin.slide(neutral, self.latest[tin.name].observation.object_position)
        station = AWAY if action.verb == "step_back" else EDGE
        if action.verb == "approach":
            station = APPROACH
        stages = station.move(frame.task(previous), neutral, linear, angular, work_root=EDGE.root)
        if action.verb == "recover":
            # Stay narrow until both hands are clear of the gap.
            stages = (*(replace(s, opening=0.0) for s in stages[:-1]), stages[-1])
        # At the end of the walk the pelvis can still oscillate 5 mm
        # through the entry limit for half a second. Hold the final pose
        # through that transient, then check the original entry band.
        return PoseProgram(stages, settle_seconds=0.85 if action.verb == "approach" else 0.38)

    def start(self, action: Action, execution: ProgramExecution) -> ActionResult:
        self.initial = self.latest.copy()
        self.touched = False
        self.problem = None
        self.selected = TINS.get(action.target)
        self.execution = execution
        self.current = ActionResult(
            id=uuid.uuid4().hex,
            action=action,
            state="running",
            phase=execution.program.phase,
            detail=self._detail(),
        )
        self.revision = uuid.uuid4().hex
        return self.current

    def _displacement(self) -> float:
        if self.selected is None:
            return 0.0
        name = self.selected.name
        return self.selected.direction * (
            self.latest[name].observation.object_position[0]
            - self.initial[name].observation.object_position[0]
        )

    def _detail(self) -> str:
        if self.selected is None:
            return "Checking stance and hand clearance"
        return f"{self.selected.label} · {self._displacement() * 100:.1f} cm · {self.latest[self.selected.name].observation.support_force:.1f} N support"

    def _result(self, actual: KeypointPoses | None) -> str | None:
        assert self.execution and self.current
        if actual is None or not self._stable():
            return "Missing stance or sustained hands-free support"
        pose = self.latest[RIGHT.name].frame.task(actual)
        goal = self.execution.program.stages[-1].target
        if np.max(np.linalg.norm(pose.positions[4:6] - goal.positions[:2], axis=1)) > 0.11:
            return "Hands did not return to rest"
        root, quat = pose.positions[0], pose.orientations[0]
        if self.selected:
            if not self.touched:
                return "No measured finger contact"
            if self._displacement() < MIN_SLIDE:
                return "Tin moved less than 5.5 cm"
        if self.current.action.verb == "approach":
            return _alignment(root, quat) or EDGE.alignment(root, quat)
        station = AWAY if self.current.action.verb == "step_back" else EDGE
        return station.alignment(root, quat)

    def refresh(self, actual: KeypointPoses | None = None) -> None:
        run, current = self.execution, self.current
        if not run or not current or current.state != "running":
            return
        if run.running:
            if current.phase != run.program.phase:
                self.current = current.model_copy(
                    update={"phase": run.program.phase, "detail": self._detail()}
                )
            return
        issue = run.reason or "Motion stopped" if run.state == "cancelled" else self._result(actual)
        self.state = "interrupted" if issue else "ready"
        self.revision = uuid.uuid4().hex
        self.current = current.model_copy(
            update={
                "phase": self.state,
                "state": "cancelled"
                if run.state == "cancelled"
                else "failed"
                if issue
                else "succeeded",
                "detail": issue
                or (self._detail() if self.selected else "Stance and hand clearance verified"),
            }
        )
