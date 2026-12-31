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

"""A real robot driven through ``dimos run``, with an operator in the loop.

The operator readies the scene before each case and confirms it; the code never
moves the robot to reset it. When a case ends the robot is halted in place, then
dimos stops the way ``dimos stop`` does, so each module's stop() runs (a Go2 lies down).
"""

from __future__ import annotations

import re
import sys
from typing import TYPE_CHECKING

from pydantic import Field, field_validator

from dimos.evals.environments.live import LiveEnvironment, LiveEnvironmentConfig
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Sequence

    from dimos.e2e_tests.dimos_cli_call import DimosCliCall
    from dimos.evals.agents.base import EvalSubject
    from dimos.evals.types import RunningEnvironment
    from dimos.porcelain.dimos import Dimos

logger = setup_logger()


class HardwareEnvironmentConfig(LiveEnvironmentConfig):
    task: str
    """The case's instruction, shown to the operator before the robot starts."""
    stop_tool: str | None = None
    """Skill that halts motion before the robot disconnects, e.g. ``cancel``."""
    stop_rpc: str | None = None
    """``Module.method`` that halts motion in a stack without skills,
    e.g. ``LeRobotPolicyModule.stop_rollout``."""
    module_env: dict[str, str] = Field(default_factory=dict)
    launch_timeout_s: float = 300.0
    graceful_stop: bool = True

    @field_validator("stop_rpc")
    @classmethod
    def stop_rpc_names_a_module_and_a_method(cls, stop_rpc: str | None) -> str | None:
        if stop_rpc is not None and not re.fullmatch(r"\w+\.\w+", stop_rpc):
            raise ValueError(f"stop_rpc must be 'Module.method', got {stop_rpc!r}")
        return stop_rpc


class HardwareEnvironment(LiveEnvironment):
    """A real robot; the operator resets the scene and confirms it is ready."""

    config: HardwareEnvironmentConfig

    def preflight(self, agent: EvalSubject) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("hardware evals need an operator at an interactive terminal")
        super().preflight(agent)

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        question = (
            f"\nNext eval task: {self.config.task}\n"
            "Is the scene reset and the robot ready, with the area clear? "
            "Type start to begin, or n to skip: "
        )
        while (answer := input(question).strip().lower()) != "start":
            if answer == "n":
                raise RuntimeError("operator did not confirm the robot is ready")
        return super().start(modules, requires_mcp=requires_mcp)

    def configure_launch(self, proc: DimosCliCall) -> None:
        proc.simulator = None  # the real robot: no --simulation
        proc.extra_env.update(self.config.module_env)

    def stop(self) -> None:
        try:
            # A recording means start() finished and the agent may have moved the robot.
            halts = self.config.stop_tool or self.config.stop_rpc
            if halts and self._recording is not None:
                try:
                    # The client loads OpenCV; only a case that ran needs it.
                    from dimos.porcelain.dimos import Dimos

                    app = Dimos.connect(timeout=5.0)
                    try:
                        # Each halt runs whatever the other did: one that fails must not skip it.
                        problems: list[str] = []
                        for halt in (self._halt_by_tool, self._halt_by_rpc):
                            try:
                                halt(app)
                            except Exception as exc:
                                problems.append(f"{type(exc).__name__}: {exc}")
                        if problems:
                            raise RuntimeError("; ".join(problems))
                    finally:
                        app.stop()
                except Exception as e:
                    logger.error(
                        "HALT FAILED: the robot may still be moving, use the e-stop",
                        tool=halts,
                        error=e,
                    )
        finally:
            super().stop()

    def _halt_by_tool(self, app: Dimos) -> None:
        if self.config.stop_tool is not None:
            getattr(app.skills, self.config.stop_tool)()

    def _halt_by_rpc(self, app: Dimos) -> None:
        if self.config.stop_rpc is None:
            return
        module, method = self.config.stop_rpc.split(".")
        status = getattr(app.get_module(module), method)()
        if not isinstance(status, dict):
            return
        # A policy's own failure stays in last_error after a clean stop; stop_error is the halt's.
        failed = status.get("stop_error") if "stop_error" in status else status.get("last_error")
        if status.get("active") or failed:
            raise RuntimeError(f"{self.config.stop_rpc}: {failed or 'still active'}")
