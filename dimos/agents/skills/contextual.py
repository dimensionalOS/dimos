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

"""Bind observed actions to the normal orchestrator and agent tool lifecycle.

The provider owns all motion and all evidence. An activity returns when that
provider reports the outcome for its specific action ID. The orchestrator owns
step transitions, timeouts, resource arbitration, cancellation and state.
"""

import asyncio
from collections.abc import AsyncIterator
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import json
from pathlib import Path
import threading
import time
from typing import Any
import uuid

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.constants import CONFIG_DIR
from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.msgs.std_msgs.String import String
from dimos.orchestration.action_routine import CANCEL, Routine
from dimos.orchestration.checks import CheckedDefinition
from dimos.orchestration.engine import Call, Effect, FaultReport, ReturnItem, Runtime, StreamItem
from dimos.orchestration.orchestrator import Orchestrator, OrchestratorConfig
from dimos.spec.actions import Action, ActionContext, ActionProvider, ActionResult
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


# Desktop already expires an unrefreshed menu after 1.2 s. The publisher
# and first dispatch share a monotonic clock even across a remote browser.
MENU_LIFETIME_MS = 1200


def _menu_clock_ms() -> int:
    return time.monotonic_ns() // 1_000_000


class ContextualSkillsConfig(OrchestratorConfig):
    file: None = None
    routines: Path = CONFIG_DIR / "routines"


@dataclass
class _Run:
    id: str
    routine: Routine
    tool: str
    revision: str
    state: str = "running"
    step: int = 0  # one-based position in the saved sequence
    iteration: int = 0
    detail: str = "Starting"
    pending: tuple[Call, str] | None = None
    # Keep the accepted provider ID after the pending call is retired.
    # Recordings can then join a routine step to its observed physical result.
    action_id: str | None = None
    # Keep one receipt per completed dispatch, including repeated actions.
    results: list[ActionResult] = field(default_factory=list)
    cancelling: bool = False
    request_id: str | None = None
    menu_time_ms: int | None = None

    def check_first_dispatch(self) -> None:
        if self.step or self.menu_time_ms is None:
            return
        if not 0 <= _menu_clock_ms() - self.menu_time_ms <= MENU_LIFETIME_MS:
            raise ValueError("Request expired before dispatch. Check the current actions.")

    def summary(self) -> dict[str, Any]:
        summary = {
            "id": self.id,
            "request_id": self.request_id,
            "action_id": self.action_id,
            "name": self.routine.name,
            "state": self.state,
            "step": self.step,
            "total": len(self.routine.steps),
            "detail": self.detail,
            "steps": self.routine.model_dump(mode="json")["steps"],
            "results": [result.model_dump(mode="json") for result in self.results],
        }
        if self.routine.repeat:
            summary.update(repeat=self.routine.repeat.model_dump(), iteration=self.iteration)
        return summary


class ContextualSkills(Orchestrator):
    """Offer, run and compose a robot's contextual actions. Starts idle."""

    config: ContextualSkillsConfig
    _provider: ActionProvider
    action_menu: Out[String]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._guard = threading.RLock()
        self._dispatch = threading.Condition(self._guard)
        self._monitoring = False
        self._job: _Run | None = None
        self._saved: dict[str, Routine] = {}

    def _load_definition(self) -> None:
        # The operator supplies a routine when starting a run.
        return None

    async def main(self) -> AsyncIterator[None]:
        for path in sorted(self.config.routines.glob("*.json")):
            try:
                routine = Routine.model_validate_json(path.read_bytes())
                if path.stem != routine.digest:
                    raise ValueError("Routine content has changed")
                self._saved[routine.digest] = routine
            except (OSError, ValueError) as error:
                logger.warning("Cannot read saved routine", file=str(path), error=str(error))
        # The module owns this executor. Do not retain threads on the shared
        # asyncio loop after a blueprint is stopped or this skill is restarted.
        with ThreadPoolExecutor(max_workers=1, thread_name_prefix="action-observer") as executor:
            monitor = asyncio.create_task(self._observe(executor))
            self._monitoring = True
            try:
                yield
            finally:
                monitor.cancel()
                await asyncio.gather(monitor, return_exceptions=True)
                self._monitoring = False

    @rpc
    def interaction_state(self) -> dict[str, Any]:
        """Read-only action menu, current progress and saved routine revisions."""
        return self._menu(self._provider.action_context())

    def _menu(self, context: ActionContext) -> dict[str, Any]:
        with self._guard:
            return {
                "version": 2,
                "context": context.model_dump(mode="json"),
                "run": self._job.summary() if self._job else None,
                "routines": [
                    self._preview(key, routine, context) for key, routine in self._saved.items()
                ],
            }

    @staticmethod
    def _preview(key: str, routine: Routine, context: ActionContext) -> dict[str, Any]:
        data = {"id": key, **routine.model_dump(mode="json", exclude_none=True)}
        if routine.for_each:
            try:
                data["resolved"] = routine.expand(context).model_dump(mode="json")["steps"]
            except ValueError as error:
                data["reason"] = str(error)
        return data

    @skill
    def list_actions(self) -> str:
        """List observed actions, required states, targets, saved routines and the current run. Use the current revision when requesting an action. A reason means unavailable."""
        return json.dumps(self.interaction_state(), ensure_ascii=False)

    @rpc
    def save_routine(
        self,
        name: str,
        steps: list[dict[str, str]],
        for_each: str | None = None,
        repeat: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """Save a sequence, optionally binding a collection or repeating a prefix.

        A repeat has a one-based inclusive through step and a while_state
        checked on that step's successful receipt. The prefix runs at least once.
        """
        routine = Routine.model_validate(
            {
                "version": 3 if repeat is not None else 2 if for_each is not None else 1,
                "name": name.strip(),
                "steps": steps,
                "for_each": for_each,
                "repeat": repeat,
            }
        )
        context = self._provider.action_context()
        routine.expand(context).compile(context)
        with self._guard:
            key = routine.digest
            if key not in self._saved:
                directory = self.config.routines
                directory.mkdir(parents=True, exist_ok=True)
                path = directory / f"{key}.json"
                temp = directory / f".{key}-{uuid.uuid4().hex}.tmp"
                try:
                    temp.write_text(routine.model_dump_json(indent=2, exclude_none=True) + "\n")
                    temp.replace(path)
                finally:
                    temp.unlink(missing_ok=True)
                self._saved[key] = routine
            return self._preview(key, routine, context)

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def pick(self, target: str, revision: str) -> str:
        """Pick up and hold an offered object. Use target and revision from list_actions. Returns a run ID. Check list_actions for the measured grasp."""
        return self._single("pick", Action(verb="pick", target=target), revision)

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def carry(self, target: str, revision: str) -> str:
        """Move a held object to an offered destination while maintaining the grasp. Use target and revision from list_actions. Check the returned run ID there for arrival."""
        return self._single("carry", Action(verb="carry", target=target), revision)

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def place(self, target: str, revision: str) -> str:
        """Set down and release a held object. Use target and revision from list_actions. Check the returned run ID there for measured completion."""
        return self._single("place", Action(verb="place", target=target), revision)

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def run_action(
        self,
        verb: str,
        target: str,
        revision: str,
        request_id: str | None = None,
        menu_time_ms: int | None = None,
    ) -> str:
        """Start one available action using the verb, target and revision from list_actions. Returns a run ID. Check list_actions for measured completion."""
        return self._single(
            "run_action", Action(verb=verb, target=target), revision, request_id, menu_time_ms
        )

    def _single(
        self,
        tool: str,
        action: Action,
        revision: str,
        request_id: str | None = None,
        menu_time_ms: int | None = None,
    ) -> str:
        return self._begin(
            tool,
            Routine(name="Single action", steps=(action,)),
            revision,
            request_id,
            menu_time_ms,
        )

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def run_routine(
        self,
        routine_id: str,
        revision: str,
        targets: list[str] | None = None,
        request_id: str | None = None,
        menu_time_ms: int | None = None,
    ) -> str:
        """Start a saved routine using its ID and current revision. For collections send the exact resolved target list from list_actions. Ordinary routines allow replacement targets. Check list_actions for progress."""
        with self._guard:
            saved = self._saved.get(routine_id)
        if saved is None:
            raise ValueError("Unknown routine version. Check list_actions.")
        return self._begin("run_routine", saved, revision, request_id, menu_time_ms, targets)

    def _begin(
        self,
        tool: str,
        routine: Routine,
        revision: str,
        request_id: str | None,
        menu_time_ms: int | None,
        targets: list[str] | None = None,
    ) -> str:
        # Agents read list_actions and use a revision. A streamed button
        # press also carries the original menu clock and a per-press UUID.
        if (request_id is None) != (menu_time_ms is None):
            raise ValueError("Send the menu time and request ID together")
        if request_id is not None and str(uuid.UUID(request_id)) != request_id:
            raise ValueError("A request ID must be a canonical UUID")
        job = _Run(
            uuid.uuid4().hex,
            routine,
            tool,
            revision,
            request_id=request_id,
            menu_time_ms=menu_time_ms,
        )
        job.check_first_dispatch()
        context = self._provider.action_context()
        if routine.for_each:
            # Selection can change without a new controller revision. Never add
            # a new item, lose one, or silently change its destination on Run.
            routine = routine.expand(context)
            if targets != [step.target for step in routine.steps]:
                raise ValueError("Review the current collection and confirm all resolved targets")
        else:
            routine = routine.bind(targets)
        job.routine = routine
        context.resolve(routine.steps[0], revision)
        checked = routine.compile(context)
        with self._guard:
            if self._job and self._job.state == "running":
                raise ValueError("A routine is already running")
            if self._job and self._job.pending:
                if context.current is None or context.current.state == "running":
                    raise ValueError("Waiting for confirmation that the previous action stopped")
            if self._thread is not None and self._thread.is_alive():
                raise ValueError("The previous routine is finishing")
            job.check_first_dispatch()
            self.start_tool(tool)
            try:
                self._job = job
                self._start_engine(checked)
            except Exception:
                self._job = None
                self.stop_tool(tool)
                raise
            return job.id

    @skill
    def cancel_run(self, run_id: str) -> str:
        """Cancel the matching action or routine and hold the current reference. Use the run ID from list_actions. This does not release a grasp or clear an emergency stop."""
        with self._guard:
            job = self._job
            if job is None or job.id != run_id:
                raise ValueError("Run ID does not match the current run")
            if job.state == "running" and not job.cancelling:
                job.cancelling = True
                self._add(StreamItem(CANCEL))
                return "Cancellation requested"
            return (
                "Cancellation requested" if job.cancelling and job.state == "running" else job.state
            )

    def _send(self, call: Call) -> None:
        """Bind only the two operations declared by ActionProvider.

        A start returning an ID acknowledges the request. The orchestrator's
        ReturnItem is deferred until the corresponding observation arrives.
        """
        with self._guard:
            job = self._job
            assert job is not None
            try:
                if call.kind == "cancel":
                    self._cancel_pending(job)
                    self._add(ReturnItem(call))
                    return
                if not self._running or job.cancelling:
                    return  # The queued cancel transition owns this start.
                action = Action.model_validate(call.args)
                assert call.node is not None
                step = job.routine.step_names.index(call.node) + 1
                if job.pending or action != job.routine.steps[step - 1]:
                    raise RuntimeError("Unexpected action from orchestrator")
                job.check_first_dispatch()
                # If admission fails, report the attempted step without
                # attributing the previous step's receipt to it.
                job.step = step
                if step == 1:
                    job.iteration += 1
                job.action_id = None
                result = self._provider.start_action(action, job.revision)
                job.pending = (call, result.id)
                self._dispatch.notify_all()
                job.action_id = result.id
                job.detail = result.detail
                self.tool_update(
                    job.tool, f"{job.step}/{len(job.routine.steps)} {action.verb} {action.target}"
                )
            except Exception as error:
                job.detail = str(error)
                self._add(ReturnItem(call, raised=True))

    def _cancel_pending(self, job: _Run) -> None:
        if job.pending:
            _, action_id = job.pending
            result = self._provider.cancel_action(action_id)
            if (
                result.id == action_id
                and result.action == job.routine.steps[job.step - 1]
                and result.state != "running"
            ):
                job.results.append(result)
            job.pending = None

    def _cancel_all(self) -> None:
        with self._guard:
            if self._job:
                self._cancel_pending(self._job)

    def _pending(self) -> tuple[_Run | None, tuple[Call, str] | None]:
        with self._guard:
            return self._job, self._job.pending if self._job else None

    def _sample(self) -> ActionContext | Exception:
        try:
            return self._provider.action_context()
        except Exception as error:
            return error

    def _record(
        self,
        job: _Run | None,
        pending: tuple[Call, str] | None,
        observation: ActionContext | Exception,
    ) -> None:
        if not job or not pending:
            return
        if isinstance(observation, ActionContext):
            self._outcome(job, pending, observation)
            return
        # A failed observation cannot complete an action. Also guard against
        # a late response from a provider that was cancelled or replaced.
        with self._guard:
            if job is self._job and job.pending == pending:
                job.detail = f"Cannot observe the action: {observation}"
                try:
                    self._cancel_pending(job)
                except Exception as cancel_error:
                    job.detail += f". Cancellation unconfirmed: {cancel_error}"
                self._add(ReturnItem(pending[0], raised=True))

    async def _observe(self, executor: ThreadPoolExecutor) -> None:
        loop = asyncio.get_running_loop()
        while True:
            await asyncio.sleep(0.1 if self._running else 0.25)
            job, pending = self._pending()
            observed_at = _menu_clock_ms()
            observation = await loop.run_in_executor(executor, self._sample)
            self._record(job, pending, observation)
            if isinstance(observation, Exception):
                menu: dict[str, Any] = {"version": 2, "error": str(observation)}
            else:
                menu = self._menu(observation)
                menu["menu_time_ms"] = observed_at
            # Observers do not poll a motor worker or need command permission.
            if self.action_menu.transport is not None:
                self.action_menu.publish(String(json.dumps(menu, ensure_ascii=False)))

    def step_run(self, run_id: str, *, observe: bool, timeout_s: float) -> dict[str, Any]:
        """Advance the local observer between simulation steps.

        Use only on an isolated instance without the asynchronous monitor.
        Set observe=False just after start or cancel to await dispatch without
        consuming an observation. Otherwise read the pending provider once.
        The orchestrator still owns all transitions. A timeout only bounds
        the wait for its acknowledgement, never the action's own deadline.
        """
        if self._monitoring:
            raise RuntimeError("The live action observer is already running")
        job, pending = self._pending()
        if job is None or job.id != run_id:
            raise ValueError("Run ID does not match the current run")
        failed_observation = False
        if observe and pending and job.state == "running" and not job.cancelling:
            observation = self._sample()
            failed_observation = isinstance(observation, Exception)
            self._record(job, pending, observation)

        def acknowledged() -> bool:
            return (
                job is not self._job
                or job.state != "running"
                or (job.pending is not None and not job.cancelling and not failed_observation)
            )

        with self._dispatch:
            if not self._dispatch.wait_for(acknowledged, timeout_s):
                raise TimeoutError(
                    "No matching action or terminal acknowledgement from the orchestrator"
                )
            if job is not self._job:
                raise ValueError("Another operator replaced the run")
            return job.summary()

    def _outcome(self, job: _Run, pending: tuple[Call, str], context: ActionContext) -> None:
        with self._guard:
            if job is not self._job or job.pending != pending or job.cancelling:
                return
            call, action_id = pending
            result = context.current
            if (
                result is None
                or result.id != action_id
                or result.action != job.routine.steps[job.step - 1]
            ):
                job.detail = "The action was replaced by another operator"
                job.pending = None
                self._add(ReturnItem(call, raised=True))
                return
            if result.state == "running":
                job.detail = result.phase
                return
            job.results.append(result)
            job.detail = result.detail
            job.pending = None
            job.revision = context.revision
            self._add(ReturnItem(call, value=context.state, raised=result.state != "succeeded"))

    def _publish(
        self,
        checked: CheckedDefinition,
        runtime: Runtime,
        now: float,
        handled: str,
        effects: list[Effect],
        error: str | None = None,
    ) -> None:
        super()._publish(checked, runtime, now, handled, effects, error)
        if handled == "state request":
            return
        state = runtime.blackboard.get("state")
        fault = error or next(
            (effect.rule for effect in effects if isinstance(effect, FaultReport)), None
        )
        if not fault and (state == "running" or runtime.calls):
            return
        with self._guard:
            job = self._job
            if job and job.state == "running":
                self._halt()
                job.state = "failed" if fault else str(state)
                self._dispatch.notify_all()
                if fault:
                    job.detail = fault
                elif state == "timeout":
                    job.detail = "The current action exceeded its time limit"
                elif state == "cancelled":
                    job.detail = "Operator cancelled the routine"
                self.tool_update(job.tool, f"{job.state}. {job.detail}")
                self.stop_tool(job.tool)
