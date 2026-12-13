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

"""Recover sampled physical outcomes from the operator's recorded action menu.

The recording marker describes a saved episode. It says nothing about a
particular grasp. Keep that distinction, even for an episode saved with R.
"""

from dataclasses import dataclass, replace
import json
from math import isfinite
from typing import Any

from dimos.imitation.dataprep.schema import Episode
from dimos.memory.store.base import Store
from dimos.orchestration.action_routine import Routine
from dimos.spec.actions import ActionContext, ActionOffer, ActionResult


@dataclass(frozen=True)
class RecordedAction:
    """One provider receipt, with observation times in seconds into the episode.

    Windows bracket changes between menu samples on the recording clock.
    Missing bounds mean we did not see the transition. A later loss of a
    held object supersedes an earlier pickup success. The offer is the
    first observation of the target and may move after dispatch.
    """

    result: ActionResult
    offer: ActionOffer | None
    frame_id: str
    source: str
    candidate_sha256: str | None
    first_s: float
    start_window_s: tuple[float, float] | None = None
    end_window_s: tuple[float, float] | None = None
    max_gap_s: float = 0.0
    run_id: str | None = None
    request_id: str | None = None
    step: int | None = None
    routine: Routine | None = None

    def _bind(self, run: dict[str, Any] | None) -> "RecordedAction":
        # A previous result can still be on screen as a new run starts.
        # Older recordings lack this link. Never guess based on a verb.
        if run is not None and not isinstance(run, dict):
            raise ValueError("Invalid recorded run")
        if not run or run.get("action_id") != self.result.id:
            return self
        step = run.get("step")
        run_id = run.get("id")
        request_id = run.get("request_id")
        routine = Routine.model_validate({"name": run.get("name"), "steps": run.get("steps")})
        if (
            not isinstance(run_id, str)
            or not run_id
            or (request_id is not None and not isinstance(request_id, str))
            or type(step) is not int
            or not 1 <= step <= len(routine.steps)
            or len(routine.steps) != run.get("total")
            or routine.steps[step - 1] != self.result.action
        ):
            raise ValueError(f"Inconsistent recorded routine for action {self.result.id}")
        bound = replace(self, run_id=run_id, step=step, routine=routine, request_id=request_id)
        if self.run_id is not None and self != bound:
            raise ValueError("A provider receipt was assigned to two different routine steps")
        return bound


def recorded_actions(store: Store, episode: Episode) -> tuple[RecordedAction, ...]:
    """Read one episode without replaying commands or inferring unobserved results.

    A running action at the cut stays running. An old terminal result without
    a sampled start is retained with missing bounds. A menu error or lost
    observation breaks continuity. Never use a receipt alone as a training label.
    """
    a, b = episode.start_ts, episode.end_ts
    if not isfinite(a) or not isfinite(b) or a >= b:
        raise ValueError("Require one finite episode interval")
    if "action_menu" not in store.list_streams():
        raise ValueError("Recording has no action_menu stream")
    actions: dict[str, RecordedAction] = {}
    previous: float | None = None
    active: str | None = None
    usable = False
    for row in store.streams["action_menu"].time_range(a, b):
        t = row.ts - a
        if not 0 <= t <= b - a or (previous is not None and t <= previous):
            raise ValueError("Action menu requires strictly increasing recording times")
        menu = json.loads(row.data.data)
        if not isinstance(menu, dict) or menu.get("version") != 2:
            raise ValueError("Unsupported recorded action menu")
        if "error" in menu:
            if active is not None and actions[active].result.state == "running":
                actions[active] = replace(actions[active], start_window_s=None)
            active, previous, usable = None, t, False
            continue
        context = ActionContext.model_validate(menu.get("context"))
        window = (previous, t) if previous is not None and usable else None
        usable = True
        result = context.current
        if result is None:
            active, previous = None, t
            continue

        key = result.id
        old = actions.get(key)
        gap = t - previous if previous is not None else 0.0
        if old is None:
            offers = [
                o
                for o in context.offers
                if (o.verb, o.target) == (result.action.verb, result.action.target)
            ]
            if len(offers) > 1:
                raise ValueError("Ambiguous recorded action target")
            current = RecordedAction(
                result,
                offers[0] if offers else None,
                context.frame_id,
                context.source,
                context.candidate_sha256,
                t,
                start_window_s=window if result.state == "running" else None,
                max_gap_s=gap,
            )
        elif (
            old.result.action != result.action
            or old.source != context.source
            or old.frame_id != context.frame_id
            or old.candidate_sha256 != context.candidate_sha256
        ):
            raise ValueError(f"Recorded action {key} changed identity")
        elif old.result.state == result.state and result.state != "running":
            current = old
        else:
            if old.result.state != "running" and not (
                old.result.state == "succeeded" and result.state in ("failed", "cancelled")
            ):
                raise ValueError("A completed provider receipt cannot be reused")
            current = replace(
                old,
                result=result,
                max_gap_s=max(gap, old.max_gap_s),
                start_window_s=old.start_window_s if active == key else None,
                end_window_s=window if result.state != "running" and active == key else None,
            )
        actions[key] = current._bind(menu.get("run"))
        previous, active = t, key
    return tuple(actions.values())
