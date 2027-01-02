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

"""Operator RPCs for a stepped simulation. The simulation owns its control loop and halt."""

from __future__ import annotations

from abc import abstractmethod
from pathlib import Path
from threading import Event, RLock, Thread
from typing import Any

from dimos.autoresearch.artifact import digest
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.protocols.rollout import RolloutControlSpec, RolloutStatus


class SimulationConfig(ModuleConfig):
    candidate: Path
    task: str
    output: Path


class SimulationRollout(Module, RolloutControlSpec):
    config: SimulationConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.lock = RLock()
        self.cancelled = Event()
        self.worker: Thread | None = None
        self.status: RolloutStatus = dict(
            task=self.config.task,
            active=False,
            policy_ready=False,
            observations_ready=False,
            last_error=None,
            rollout_error=None,
            stop_error=None,
            chunks_accepted=0,
        )

    @abstractmethod
    def prepare(self) -> None:
        """Load the candidate and check the actual observations before accepting motion."""

    @abstractmethod
    def execute(self) -> None:
        """Step until completion or cancellation. Confirm the provider halt on exit."""

    @rpc
    def set_task(self, task: str) -> RolloutStatus:
        if task != self.config.task:
            raise ValueError(f"Expected {self.config.task!r}, received {task!r}")
        with self.lock:
            if self.status["active"]:
                raise RuntimeError("Cannot set a task during execution")
            # Accept the instruction. The previous episode's error lives until the next start.
            self.status["last_error"] = None
            return self.status.copy()

    @rpc
    def preflight_rollout(self) -> RolloutStatus:
        with self.lock:
            if self.status["active"]:
                raise RuntimeError("Cannot load a candidate during execution")
            self.status.update({"policy_ready": False, "observations_ready": False})
            identity = digest(self.config.candidate)
            self.prepare()
            if digest(self.config.candidate) != identity:
                raise RuntimeError("Candidate changed during preflight")
            self.status.update(
                {"candidate_sha256": identity, "policy_ready": True, "observations_ready": True}
            )
            return self.status.copy()

    @rpc
    def start_rollout(self) -> RolloutStatus:
        with self.lock:
            if (
                self.status["active"]
                or not self.status["policy_ready"]
                or self.status["stop_error"]
            ):
                raise RuntimeError("Rollout requires a successful preflight and a confirmed stop")
            if digest(self.config.candidate) != self.status["candidate_sha256"]:
                raise RuntimeError("Candidate changed since preflight")
            self.cancelled.clear()
            self.status.update(
                {"active": True, "last_error": None, "rollout_error": None, "chunks_accepted": 0}
            )
            self.worker = Thread(target=self._run_episode, name=self.config.task)
            self.worker.start()
            return self.status.copy()

    def _run_episode(self) -> None:
        try:
            self.execute()
        except Exception as exc:
            with self.lock:
                reason = f"{type(exc).__name__}: {exc}"
                self.status.update({"rollout_error": reason, "last_error": reason})
        finally:
            with self.lock:
                self.status.update(
                    {"active": False, "policy_ready": False, "observations_ready": False}
                )

    @rpc
    def rollout_status(self) -> RolloutStatus:
        with self.lock:
            return self.status.copy()

    @rpc
    def stop_rollout(self) -> RolloutStatus:
        with self.lock:
            self.cancelled.set()
            worker = self.worker
        if worker is not None:
            worker.join()
        return self.rollout_status()

    @rpc
    def stop(self) -> None:
        self.stop_rollout()
        super().stop()
