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

from pydantic import BaseModel, ConfigDict, Field

from dimos.orchestration.checks import CheckedDefinition, check
from dimos.orchestration.definition import Activity, Node, OrchestratorDefinition, Transition
from dimos.spec.actions import Action, ActionContext, ActionOffer

CANCEL = "Operator.cancel"


class Routine(BaseModel):
    """Only action arguments are editable. RPCs, resources and expressions are fixed."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    version: Literal[1] = 1
    name: str = Field(pattern=r"^[\w][\w .-]{0,62}$")
    steps: tuple[Action, ...] = Field(min_length=1, max_length=16)

    @property
    def digest(self) -> str:
        return hashlib.sha256(self.model_dump_json().encode()).hexdigest()

    def bind(self, targets: list[str] | None) -> Self:
        """Optionally bind a new target for each step, subject to normal checks."""
        if targets is None:
            return self
        if len(targets) != len(self.steps):
            raise ValueError("Provide one target per step")
        return type(self)(
            name=self.name,
            steps=tuple(
                Action(verb=step.verb, target=target)
                for step, target in zip(self.steps, targets, strict=True)
            ),
        )

    def validate_order(self, context: ActionContext) -> tuple[ActionOffer, ...]:
        """Validate capability and order at authoring time. Live gates still apply per step."""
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
        return tuple(result)

    def compile(self, context: ActionContext) -> CheckedDefinition:
        self.validate_order(context)
        names = tuple(f"step_{index + 1}" for index in range(len(self.steps)))
        nodes = [Node(name="routine", children=names, initial=names[0], outcomes=("done",))]
        for i, (name, action) in enumerate(zip(names, self.steps, strict=True)):
            last = i + 1 == len(names)
            nodes.append(
                Node(
                    name=name,
                    activity="act",
                    args={"verb": json.dumps(action.verb), "target": json.dumps(action.target)},
                    transitions=(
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
