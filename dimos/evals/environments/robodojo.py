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

"""RoboDojo simulation tasks, run live by RoboDojo in Isaac Sim with dimos driving its arms.

Each case starts RoboDojo's own eval of one task with the dimos policy
(dimos/simulation/robodojo/runner/dimos_agent), then ``dimos run`` on the RoboDojo
blueprints. RoboDojo scores the episode itself and writes ``_result.json``; that file is
the grader's ``robodojo_results`` artifact and is never given to the agent.

The agent's task is RoboDojo's own text for the episode, the instruction and the official
description with its public scoring, as RoboDojo gives them to every policy. It arrives
over the bridge when the episode starts and is the agent's ``task`` artifact.

RoboDojo runs in its own Python (Isaac Sim 5.1, Python 3.11). ``ROBODOJO_DIR`` names its
checkout; ``ROBODOJO_EVAL_ENV`` and ``ROBODOJO_POLICY_ENV`` the environments its harness
starts the simulator and the policy server in. zenoh and msgpack must be importable in the
simulator's environment.
"""

from __future__ import annotations

from collections.abc import Sequence
import contextlib
from dataclasses import replace
import os
from pathlib import Path
import random
import shlex
import shutil
import signal
import socket
import subprocess
import tempfile
import threading
import time
from typing import TYPE_CHECKING, Any

from pydantic import Field

from dimos.constants import STATE_DIR
from dimos.evals.environments.sim import Sim, SimConfig
from dimos.evals.types import RunningEnvironment
from dimos.simulation.robodojo.install import ENV_CFG, POLICY_NAME, install
from dimos.simulation.robodojo.protocol import (
    DEFAULT_CAMERA,
    DEFAULT_PREFIX,
    EpisodeStart,
    open_session,
    pack_release,
    unpack,
)
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    import zenoh

    from dimos.e2e_tests.dimos_cli_call import DimosCliCall
    from dimos.memory.store.base import Store

logger = setup_logger()

# RoboDojo's results and log, kept after each case (copied once the agent is done).
KEPT_DIR = STATE_DIR / "robodojo"
RESULTS_FILE = "_result.json"


def runner_port() -> int:
    """A free port for RoboDojo's runner, below the ports Linux gives to outgoing connections.

    The runner binds it minutes later, when Isaac is up. A port from the kernel's own range
    (32768 and up) can go to another process in that time; with several cases on one
    machine it did.
    """
    while True:
        port = random.randrange(14500, 17500)
        with socket.socket() as s:
            try:
                s.bind(("127.0.0.1", port))
            except OSError:
                continue
        return port


def task_text(episode: EpisodeStart) -> str:
    """The agent's task file: RoboDojo's own words for the episode, nothing added."""
    parts = [f"# Task\n\n{episode.instruction.strip()}"]
    if episode.detailed_instruction.strip():
        parts.append(f"## Description and scoring\n\n{episode.detailed_instruction.strip()}")
    return "\n\n".join(parts) + "\n"


class RoboDojoEnvironmentConfig(SimConfig):
    task: str
    # RoboDojo's eval seed: which set of scene layouts the task is run on.
    seed: int = 0
    robodojo_dir: str = Field(
        default_factory=lambda: os.environ.get("ROBODOJO_DIR", "/opt/robodojo")
    )
    # The environments RoboDojo's harness runs the simulator and the policy server in: a
    # conda env name, "uv", or a path (its --eval-env and --policy-env).
    eval_env: str = Field(default_factory=lambda: os.environ.get("ROBODOJO_EVAL_ENV", "RoboDojo"))
    policy_env: str = Field(
        default_factory=lambda: os.environ.get("ROBODOJO_POLICY_ENV", "RoboDojo")
    )
    # A command put in front of RoboDojo's eval command, e.g. a script that runs it in
    # RoboDojo's Docker image. Empty: the command runs on this machine.
    launcher: str = Field(default_factory=lambda: os.environ.get("ROBODOJO_LAUNCHER", ""))
    # Extra entries for the simulator's PYTHONPATH, e.g. where zenoh and msgpack are installed.
    robodojo_pythonpath: str = Field(
        default_factory=lambda: os.environ.get("ROBODOJO_PYTHONPATH", "")
    )
    # RoboDojo's cameras the bridge sends; the first is the one RoboDojoSimModule publishes.
    cameras: tuple[str, ...] = (DEFAULT_CAMERA,)
    settle_on_joints: bool = True
    module_env: dict[str, str] = Field(default_factory=dict)
    ready_streams: tuple[str, ...] = ("color_image", "coordinator_joint_state")
    recorded_topics: tuple[str, ...] = (
        "color_image",
        "camera_info",
        "coordinator_joint_state",
        "tf",
    )
    # After the agent: time for RoboDojo to settle the scene and write its results.
    results_timeout_s: float = 300.0
    # The agent gets RoboDojo's task text, not the recording.
    agent_artifacts: tuple[str, ...] = ("task",)


class RoboDojoEnvironment(Sim):
    """One RoboDojo episode of ``task``, scored by RoboDojo."""

    config: RoboDojoEnvironmentConfig

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._runner: subprocess.Popen[bytes] | None = None
        self._endpoint = ""
        self._out = Path()
        self._started = 0.0
        self._session: zenoh.Session | None = None
        self._episode: EpisodeStart | None = None
        self._episode_started = threading.Event()

    def configure_launch(self, proc: DimosCliCall) -> None:
        proc.simulator = "robodojo"
        proc.global_args = ["--record-topics", ",".join(self.config.recorded_topics)]
        # Each case has its own port: tell both modules that talk to the runner.
        proc.extra_env["ROBODOJOCONNECTION__ADDRESS"] = self._endpoint
        proc.extra_env["ROBODOJOSIMMODULE__ADDRESS"] = self._endpoint
        proc.extra_env.update(self.config.module_env)

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        self._out = Path(tempfile.mkdtemp(prefix=f"robodojo-{self.config.task}-"))
        self._endpoint = f"tcp/127.0.0.1:{runner_port()}"
        self._start_runner()
        running = super().start(modules, requires_mcp=requires_mcp)
        artifacts = {
            **running.artifacts,
            "robodojo_results": self._out / RESULTS_FILE,
            "robodojo_log": self._out / "runner.log",
        }
        return replace(running, artifacts=artifacts)

    def runner_command(self) -> list[str]:
        """RoboDojo's own eval of one episode of the task, with the dimos policy."""
        return [
            *shlex.split(self.config.launcher),
            "bash",
            "scripts/robodojo.sh",
            "eval",
            "--policy-dir",
            f"XPolicyLab/policy/{POLICY_NAME}",
            "--task",
            self.config.task,
            # The policy loads no checkpoint; RoboDojo's harness wants a name.
            "--ckpt",
            "none",
            "--policy-env",
            self.config.policy_env,
            "--eval-env",
            self.config.eval_env,
            "--env-cfg",
            ENV_CFG,
            "--seed",
            str(self.config.seed),
            "--eval-num",
            "1",
        ]

    def _start_runner(self) -> None:
        install(self.config.robodojo_dir, self.config.cameras)
        env = {
            **os.environ,
            "ROBODOJO_DIR": self.config.robodojo_dir,
            "ROBODOJO_ENDPOINT": self._endpoint,
            "ROBODOJO_PREFIX": DEFAULT_PREFIX,
            "ROBODOJO_DIMOS_CAMERAS": ",".join(self.config.cameras),
            "OMNI_KIT_ACCEPT_EULA": "YES",
            "ACCEPT_EULA": "Y",
        }
        if self.config.robodojo_pythonpath:
            env["PYTHONPATH"] = os.pathsep.join(
                p for p in (self.config.robodojo_pythonpath, os.environ.get("PYTHONPATH", "")) if p
            )
        log = (self._out / "runner.log").open("wb")
        self._resources.callback(log.close)
        self._started = time.time()
        self._runner = subprocess.Popen(
            self.runner_command(),
            cwd=self.config.robodojo_dir,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        self._resources.callback(self._stop_runner)
        logger.info("RoboDojo runner started", task=self.config.task, endpoint=self._endpoint)

    def _on_status(self, sample: Any) -> None:
        message = unpack(sample)
        if message.get("event") == "episode_start" and not self._episode_started.is_set():
            self._episode = EpisodeStart.decode(message)
            self._episode_started.set()

    def prepare_recording(self, recording: Store, path: Path, deadline: float) -> dict[str, Path]:
        def runner_is_alive() -> None:
            if self._runner is not None and self._runner.poll() is not None:
                raise RuntimeError(f"RoboDojo exited early; see {self._out / 'runner.log'}")

        if not self.wait_for_fresh_streams(
            recording, self.config.ready_streams, deadline=deadline, check=runner_is_alive
        ):
            raise TimeoutError(
                f"RoboDojo did not publish fresh {', '.join(self.config.ready_streams)}"
            )
        # The streams are up, so the runner listens: ask it for the episode's task. It
        # sends the task again every second while it waits for dimos.
        self._session = open_session(
            self._endpoint, timeout_s=max(1.0, deadline - time.monotonic())
        )
        if self._session is None:
            raise TimeoutError(f"RoboDojo's runner did not answer at {self._endpoint}")
        self._resources.callback(self._close_session)
        self._session.declare_subscriber(f"{DEFAULT_PREFIX}/status", self._on_status)
        while not self._episode_started.wait(1.0):
            runner_is_alive()
            if time.monotonic() >= deadline:
                raise TimeoutError("RoboDojo did not send the episode's task")
        assert self._episode is not None
        task = self._out / "TASK.md"
        task.write_text(task_text(self._episode))
        return {"task": task}

    def settle(self, budget_s: float) -> None:
        """Let the arms come to rest, then let RoboDojo end the episode and score it."""
        super().settle(budget_s)
        if self._session is not None:
            self._session.declare_publisher(f"{DEFAULT_PREFIX}/cmd").put(pack_release())
            time.sleep(0.5)
        runner = self._runner
        if runner is None:
            return
        try:
            runner.wait(timeout=self.config.results_timeout_s)
        except subprocess.TimeoutExpired:
            logger.warning("RoboDojo did not finish the episode in time", task=self.config.task)
        self._collect_results()

    def _collect_results(self) -> None:
        """Copy the ``_result.json`` RoboDojo wrote for this run next to its log."""
        results = Path(self.config.robodojo_dir) / "eval_result" / "RoboDojo" / self.config.task
        written = [
            path
            for path in (results / POLICY_NAME).rglob(RESULTS_FILE)
            if path.stat().st_mtime >= self._started
        ]
        if not written:
            logger.warning("RoboDojo wrote no results", task=self.config.task, where=str(results))
            return
        shutil.copyfile(
            max(written, key=lambda path: path.stat().st_mtime), self._out / RESULTS_FILE
        )

    def stop(self) -> None:
        try:
            super().stop()
        finally:
            self._keep_output()

    def _keep_output(self) -> None:
        """Copy RoboDojo's results and log out of the temp dir, so a failed case can be read."""
        if not self._out.name:
            return
        dest = KEPT_DIR / self._out.name
        try:
            shutil.copytree(self._out, dest, dirs_exist_ok=True)
        except OSError as e:
            logger.warning("could not keep RoboDojo output", error=str(e))
            return
        logger.info("RoboDojo output kept", path=str(dest))

    def _close_session(self) -> None:
        session, self._session = self._session, None
        if session is not None:
            session.close()

    def _stop_runner(self) -> None:
        runner, self._runner = self._runner, None
        if runner is None or runner.poll() is not None:
            return
        with contextlib.suppress(ProcessLookupError):
            os.killpg(runner.pid, signal.SIGINT)
        try:
            runner.wait(timeout=30)
        except subprocess.TimeoutExpired:
            with contextlib.suppress(ProcessLookupError):
                os.killpg(runner.pid, signal.SIGKILL)
            runner.wait()
