# Copyright 2026-2027 Dimensional Inc.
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

"""Launch a configured simulation blueprint for a pinned, independently graded trial."""

from __future__ import annotations

from collections.abc import Callable, Sequence
from pathlib import Path
from typing import TYPE_CHECKING

from dimos.autoresearch.session import Trial
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.rollout import RolloutSubject, RunningRollout
from dimos.evals.environments.base import Environment

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint


class RolloutEnvironment(Environment):
    """The provider owns sensors and control. Only the grader sees the evidence files."""

    def __init__(
        self,
        blueprint: Blueprint | MetaBlueprint,
        artifacts: dict[str, Path],
        *,
        instance_name: str,
    ) -> None:
        super().__init__()
        self.instance_name = instance_name
        self.blueprint = blueprint
        self.artifacts = artifacts

    @property
    def has_robot(self) -> bool:
        return True

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningRollout:
        coordinator = ModuleCoordinator.build(self.blueprint)
        self._resources.callback(coordinator.stop)
        coordinator.start_rpc_service()
        return RunningRollout(
            mcp_url="", streams=(), artifacts=self.artifacts, instance_name=self.instance_name
        )


class TrialEnvironment(Environment):
    """Bind the submitted file and attempt directory before launching the usual blueprint."""

    def __init__(self, configure: Callable[[Trial], RolloutEnvironment]) -> None:
        super().__init__()
        self.configure = configure

    @property
    def has_robot(self) -> bool:
        return True

    def preflight(self, agent: EvalSubject) -> None:
        if not isinstance(agent, RolloutSubject) or agent.trial is None:
            raise ValueError("A rollout requires the submitted trial")
        self.rollout = self.configure(agent.trial)

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningRollout:
        self._resources.callback(self.rollout.stop)
        return self.rollout.start(modules, requires_mcp=requires_mcp)
