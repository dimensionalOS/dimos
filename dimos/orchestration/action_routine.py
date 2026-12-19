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

"""Compile an ordered choice of advertised actions into an orchestrator definition."""

import hashlib
import json
from typing import Literal, Self

from pydantic import BaseModel, ConfigDict, Field, model_validator

from dimos.orchestration.checks import CheckedDefinition, check
from dimos.orchestration.definition import Activity, Node, OrchestratorDefinition, Transition
from dimos.spec.actions import Action, ActionContext, ActionOffer, Identifier

CANCEL = "Operator.cancel"


class RepeatPrefix(BaseModel):
    """Run steps 1 through `through` again if the provider reports `while_state` on success."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    through: int = Field(ge=1)
    while_state: Identifier


class Routine(BaseModel):
    """Only action arguments are editable. RPCs, resources and expressions are fixed."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    version: Literal[1, 2, 3] = 1
    name: str = Field(pattern=r"^[\w][\w .-]{0,62}$")
    steps: tuple[Action, ...] = Field(min_length=1, max_length=16)
    for_each: Identifier | None = None
    repeat: RepeatPrefix | None = None

    @model_validator(mode="after")
    def check_version(self) -> Self:
        if (self.for_each is not None) != (self.version == 2):
            raise ValueError("Only version 2 routines bind a collection")
        if (self.repeat is not None) != (self.version == 3):
            raise ValueError("Only version 3 routines repeat an observed prefix")
        if self.repeat and self.repeat.through > len(self.steps):
            raise ValueError("Repeat must end at an existing step")
        if self.for_each and not any(step.target == "item" for step in self.steps):
            raise ValueError("A loop must act on the selected item")
        return self

    @property
    def digest(self) -> str:
        # Preserve the hashes of saved routines without optional fields.
        return hashlib.sha256(self.model_dump_json(exclude_none=True).encode()).hexdigest()

    def expand(self, context: ActionContext) -> Self:
        """Freeze one observation's items in provider order before the first motion."""
        if self.for_each is None:
            return self
        items = [obj for obj in context.objects if self.for_each in obj.collections]
        if not items:
            raise ValueError("No matching objects in the current work area")
        if len({obj.target for obj in items}) != len(items):
            raise ValueError("Ambiguous object identity")
        if len(items) * len(self.steps) > 16:
            raise ValueError("Select fewer items or shorten the routine (16 actions per run)")
        bound: list[Action] = []
        for obj in items:
            for step in self.steps:
                target = obj.target if step.target == "item" else obj.destinations.get(step.target)
                if target is None:
                    raise ValueError(f"{obj.name} has no destination for {step.target}")
                bound.append(Action(verb=step.verb, target=target))
        routine = type(self)(name=self.name, steps=tuple(bound))
        offers = routine.validate_order(context)
        if offers[-1].produces not in offers[0].requires:
            raise ValueError("Finish each item in a state ready for the next one")
        return routine

    def bind(self, targets: list[str] | None) -> Self:
        """Optionally bind a new target for each step, subject to normal checks."""
        if self.for_each:
            raise ValueError("Resolve the collection before binding individual targets")
        if targets is None:
            return self
        if len(targets) != len(self.steps):
            raise ValueError("Provide one target per step")
        return type(self)(
            version=self.version,
            name=self.name,
            repeat=self.repeat,
            steps=tuple(
                Action(verb=step.verb, target=target)
                for step, target in zip(self.steps, targets, strict=True)
            ),
        )

    def validate_order(self, context: ActionContext) -> tuple[ActionOffer, ...]:
        """Validate capability and order at authoring time. Live gates still apply per step."""
        if self.for_each:
            raise ValueError("Resolve the collection before validating physical steps")
        offers = {(a.verb, a.target): a for a in context.offers}
        result: list[ActionOffer] = []
        for i, step in enumerate(self.steps, start=1):
            offer = offers.get((step.verb, step.target))
            if offer is None:
                raise ValueError(f"Step {i} is unavailable for {step.target}")
            if result and result[-1].produces not in offer.requires:
                raise ValueError(
                    f"Step {i} requires {' or '.join(offer.requires)}, after step {i - 1} the state is {result[-1].produces}"
                )
            result.append(offer)
        if self.repeat and self.repeat.while_state not in result[0].requires:
            raise ValueError("The repeat state must allow the first action")
        return tuple(result)

    @property
    def step_names(self) -> tuple[str, ...]:
        """Stable orchestrator node names, including across repeated dispatches."""
        return tuple(f"step_{index + 1}" for index in range(len(self.steps)))

    def compile(self, context: ActionContext) -> CheckedDefinition:
        self.validate_order(context)
        names = self.step_names
        nodes = [Node(name="routine", children=names, initial=names[0], outcomes=("done",))]
        for i, (name, action) in enumerate(zip(names, self.steps, strict=True)):
            last = i + 1 == len(names)
            loop: tuple[Transition, ...] = ()
            if self.repeat and self.repeat.through == i + 1:
                loop = (
                    Transition.model_validate(
                        {
                            "on": "succeeded",
                            "if": f"observed_state == {json.dumps(self.repeat.while_state)}",
                            "goto": names[0],
                        }
                    ),
                )
            nodes.append(
                Node(
                    name=name,
                    activity="act",
                    args={"verb": json.dumps(action.verb), "target": json.dumps(action.target)},
                    result="observed_state" if loop else None,
                    transitions=(
                        *loop,
                        Transition(
                            on="succeeded",
                            goto="done" if last else names[i + 1],
                            set={"state": "'succeeded'"} if last else {},
                        ),
                        Transition(on="failed", goto="done", set={"state": "'failed'"}),
                        Transition(on=CANCEL, goto="done", set={"state": "'cancelled'"}),
                        Transition(after="90", goto="done", set={"state": "'timeout'"}),
                    ),
                )
            )
        checked = check(
            OrchestratorDefinition(
                root="routine",
                resources=("robot",),
                vars={"state": "running"},
                activities=(
                    Activity(
                        name="act",
                        start="Provider.start_action",
                        cancel="Provider.cancel_action",
                        uses=("robot",),
                    ),
                ),
                nodes=tuple(nodes),
            )
        )
        if checked.problems:
            raise ValueError("; ".join(checked.problems))
        return checked
