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

"""The coding agent run by the autoresearch module itself: Pi (``dimos.evals.agents.pi``) driving
the module's tools over MCP with the autoresearch prompt. It has no shell and cannot write files,
so those tools are its only way to the stack."""

from __future__ import annotations

from dataclasses import asdict
import json
import os
from pathlib import Path
import shutil
import threading
from typing import ClassVar

from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.autoresearch.mujoco.prompt import RoundBudget, actor_prompt
from dimos.autoresearch.session import Session
from dimos.core.coordination.process_lifecycle import kill_run_processes
from dimos.evals.agents.lib.pi_config import RunPaths
from dimos.evals.agents.pi import PiAdapter
from dimos.evals.constants import PROVIDERS
from dimos.evals.types import RunningEnvironment, Trajectory

# pi.py tags the Pi process and everything it starts with this variable, set to the run directory.
RUN_ID_ENV = "DIMOS_EVAL_RUN_ID"
# How often the stop watcher looks at the stop event, seconds.
STOP_POLL_S = 0.5
# The autoresearch module's skills. Any other tool the stack serves stays out of reach.
MODULE_TOOLS = (
    "task", "scene", "submit", "run", "stop_run", "results", "leaderboard", "freeze", "note",
)  # fmt: skip
# What the coding agent may call: Pi's file readers, the module's skills, and mcp_tools.js's wait.
ACTOR_TOOLS = ("read", "grep", "ls", *MODULE_TOOLS, "wait")


class Actor(PiAdapter):
    """Pi with the module's skills as its own tools, through the extension mcp_tools.js."""

    tool_names: ClassVar[tuple[str, ...] | None] = ACTOR_TOOLS
    robot_via_bash: ClassVar[bool] = False

    def _configure(self, env: RunningEnvironment, paths: RunPaths, proxy_url: str) -> None:
        super()._configure(env, paths, proxy_url)
        served = McpAdapter(env.mcp_url).list_tools()
        tools = [tool for tool in served if tool["name"] in MODULE_TOOLS]
        extensions = paths.config / "extensions"
        shutil.copyfile(Path(__file__).with_name("mcp_tools.js"), extensions / "mcp_tools.js")
        (extensions / "mcp-tools.json").write_text(json.dumps({"url": env.mcp_url, "tools": tools}))

    def _build_pi_command(self, inputs: str, system_prompt: str, paths: RunPaths) -> list[str]:
        cli, *arguments = super()._build_pi_command(inputs, system_prompt, paths)
        return [cli, "--extension", str(paths.config / "extensions/mcp_tools.js"), *arguments]


def provider_key(provider: str) -> str:
    """The environment variable that holds ``provider``'s API key, for example
    ``ANTHROPIC_API_KEY`` for ``"anthropic"``. Refuses a provider that
    ``dimos.evals.constants.PROVIDERS`` does not list."""
    if provider not in PROVIDERS:
        raise ValueError(f"provider must be one of {sorted(PROVIDERS)}, not {provider!r}")
    return PROVIDERS[provider][0]


def run_actor(
    mcp_url: str,
    session: Session,
    model: str,
    provider: str = "anthropic",
    max_steps: int = 600,
    *,
    timeout_s: float,
    run_dir: Path,
    stop: threading.Event,
) -> Trajectory:
    """Run Pi on the session's task against the autoresearch module at ``mcp_url``, with at
    most ``max_steps`` model calls in ``timeout_s`` seconds, and return its
    trajectory, also written to ``run_dir/trajectory.json``. Setting ``stop``
    kills the Pi process, and the run returns what it has. Raises before
    launching anything when the provider's key is not in the environment or
    the ``pi`` command is not on PATH."""
    key = provider_key(provider)
    if not os.environ.get(key):
        raise RuntimeError(f"{key} is not set: put it in the .env of the dimos directory")
    agent = Actor(
        provider=provider,
        model=model,
        max_steps=max_steps,
        allowed_tools=ACTOR_TOOLS,
        builtin_guidance=False,
    )
    if shutil.which(agent.config.cli) is None:
        raise RuntimeError(
            f"{agent.config.cli!r} is not on PATH (npm install -g @earendil-works/pi-coding-agent)"
        )
    info = session.info()
    env = RunningEnvironment(mcp_url=mcp_url, streams=(), artifacts={"session": session.dir})
    run_dir.mkdir(parents=True, exist_ok=True)
    ended = threading.Event()
    watcher = threading.Thread(
        target=_kill_on_stop, args=(stop, ended, run_dir), name="autoresearch-actor-stop"
    )
    watcher.start()
    try:
        trajectory = agent.run(
            actor_prompt(info.task, RoundBudget.model_validate(info.settings["rounds"])),
            env,
            run_dir,
            timeout_s=timeout_s,
        )
    finally:
        ended.set()
        watcher.join()
    (run_dir / "trajectory.json").write_text(json.dumps(asdict(trajectory), indent=2, default=str))
    return trajectory


def _kill_on_stop(stop: threading.Event, ended: threading.Event, run_dir: Path) -> None:
    """Kill Pi and whatever it started while ``stop`` is set, until the run has ended."""
    while not ended.is_set():
        if stop.wait(STOP_POLL_S):
            kill_run_processes(str(run_dir), env_var=RUN_ID_ENV)
