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

"""Run RoboDojo episodes with the robot-use agent on the TypeScript harness, unattended.

Starts the DimOS policy server (``arx-x5-robodojo-harness``: the rig, McpServer, HarnessRuntime
and CellsModule) and an agent gateway of its own, on one McpServer port and one zenoh domain, so
several run side by side on one host. For each task the robot publishes, it creates a
conversation with the ``robot-use`` profile (Gemini on Vertex) and sends the task card with the
pictures all cameras take, through ``dimos agent run``. The model works through ``python``; the
episode ends when the conversation's run ends:

* a reply without a tool call: the first time, the launcher sends "Continue. ..." and the next
  one ends the episode (``done``);
* a run that the profile's reply limit ended (``limit``), or ``--episode-minutes`` (``limit``);
* the benchmark ending the trial while the agent works (``over``; the run is aborted);
* a model that keeps failing for ``--patience-min`` (``error``); before that, each failed run is
  retried with "Continue. ..." after a growing pause.

The end publishes ``TaskDone`` to RoboDojo's connection. After ``--episodes`` trials have closed
(the benchmark's trial end, or ``--grace-s`` after TaskDone), or when the policy server exits,
both processes stop.

    .venv/bin/python experimental/robodojo/run_harness_episode.py \\
        --mcp-port 9991 --state-dir logs/robodojo/gateway/8001 --model gemini-4-hydrogen -- \\
        --viewer none --zenoh-domain robodojo-8001 run arx-x5-robodojo-harness \\
        --robodojoconnection.port 8001 --robodojoconnection.host localhost \\
        --robodojoconnection.xpolicylab-root <RoboDojo>/XPolicyLab \\
        --sam3segmentation.model-path <SAM 3 checkpoint>

Everything after ``--`` is the ``dimos`` command line; its ``--zenoh-domain`` is the one the
launcher joins. The state directory keeps the gateway's directories (``agent/``), the policy
server's run registry (``dimos-state/``), the cells' logs (``cells/``), ``dimos.log`` and
``gateway.log``. The episode's ``transcript.jsonl`` (the ``dimos agent run --json`` items),
opening pictures, cells log and ``events.jsonl`` go to the task's log folder. Needs Node 24 or 26
on PATH (``dimos agent`` builds the gateway on first use).

The model: pi-ai's ``google-vertex`` provider does not list ``gemini-4-hydrogen`` or
``gemini-4-neon``, so ``models.json`` beside this script (pi's models.json format) adds them to
it. The gateway's config directory gets ``config.json``, ``models.json`` and the ``robot-use``
profile (``dimos/agents/robot_use/profile/``). Vertex authenticates from the
service-account file (``--credentials``, default ``GOOGLE_APPLICATION_CREDENTIALS``;
``GOOGLE_CLOUD_PROJECT`` is read from it; ``GOOGLE_CLOUD_LOCATION`` is ``--location``).

RoboDojo's ``setup_eval_policy_server.sh`` (``policy/`` beside this script) runs this script
for every episode.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
import functools
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Any

from dimos.agents.mcp.constants import mcp_url
from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.agents.robot_use.client import RobotUseClient, find_robot_use, opening
from dimos.core.global_config import global_config
from dimos.msgs.agent_msgs.RobotTask import RobotTask
from dimos.msgs.agent_msgs.TaskDone import TaskDone
from dimos.porcelain.dimos import Dimos

CHECKOUT = Path(__file__).resolve().parents[2]
MODELS_JSON = Path(__file__).with_name("models.json")
DIMOS = CHECKOUT / ".venv" / "bin" / "dimos"
#: A Unix socket path longer than this does not bind.
MAX_SOCKET_PATH = 107

PROFILE_SOURCE = CHECKOUT / "dimos" / "agents" / "robot_use" / "profile"
#: The profile's ``dimos.id`` in its SKILL.md, which ``dimos agent run --profile`` takes.
PROFILE_ID = "robot-use"

CONTINUE = "Continue. Reply without a tool call only when the task is finished or cannot be done."
OVER_SUMMARY = "the benchmark ended the episode (step limit or task complete)"


class Stop(Exception):  # noqa: N818 - not an error: the launcher's way out
    """Everything stops: a signal, the policy server or gateway exiting, or the overall timeout."""

    def __init__(self, reason: str, code: int) -> None:
        super().__init__(reason)
        self.code = code


def _parse(argv: Sequence[str]) -> tuple[argparse.Namespace, list[str]]:
    argv = list(argv)
    split = argv.index("--") if "--" in argv else len(argv)
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("--mcp-port", type=int, required=True, help="McpServer port, one per run")
    parser.add_argument("--state-dir", type=Path, required=True, help="Per-run gateway state")
    parser.add_argument("--model", default="gemini-4-hydrogen", help="Vertex model id")
    parser.add_argument("--thinking", default="high", help="Thinking level")
    parser.add_argument(
        "--credentials",
        type=Path,
        default=os.environ.get("GOOGLE_APPLICATION_CREDENTIALS"),
        help="Vertex service-account file (default: $GOOGLE_APPLICATION_CREDENTIALS)",
    )
    parser.add_argument("--location", default="global", help="Vertex location")
    parser.add_argument(
        "--episodes",
        type=int,
        default=1,
        help="Trials to finish before exiting; 0: until dimos exits",
    )
    parser.add_argument(
        "--grace-s",
        type=float,
        default=120.0,
        help="After TaskDone, how long to wait for trial end",
    )
    parser.add_argument("--episode-minutes", type=float, default=90.0, help="One episode's limit")
    parser.add_argument(
        "--patience-min", type=float, default=30.0, help="How long a failing model is retried"
    )
    parser.add_argument("--timeout-min", type=float, default=120.0, help="Stop everything after")
    parser.add_argument("--no-build", action="store_true", help="Skip `dimos agent version`")
    parser.add_argument(
        "--dimos", type=Path, default=DIMOS, help="The dimos executable the policy server runs with"
    )
    args = parser.parse_args(argv[:split])
    dimos_args = argv[split + 1 :]
    if not dimos_args:
        parser.error("give the dimos command line after --")
    if args.credentials is None:
        parser.error("give --credentials or set GOOGLE_APPLICATION_CREDENTIALS")
    return args, dimos_args


def zenoh_domain(dimos_args: Sequence[str]) -> str | None:
    """The ``--zenoh-domain`` of the dimos command line, if it has one."""
    for index, arg in enumerate(dimos_args):
        if arg == "--zenoh-domain" and index + 1 < len(dimos_args):
            return dimos_args[index + 1]
        if arg.startswith("--zenoh-domain="):
            return arg.split("=", 1)[1]
    return None


@dataclass(frozen=True)
class Homes:
    root: Path
    agent: Path
    dimos_state: Path
    cells: Path

    @classmethod
    def make(cls, root: Path) -> Homes:
        homes = cls(root, root / "agent", root / "dimos-state", root / "cells")
        for name in ("config", "state", "cache", "data", "runtime"):
            (homes.agent / name).mkdir(parents=True, exist_ok=True)
        (homes.agent / "runtime").chmod(0o700)
        homes.dimos_state.mkdir(parents=True, exist_ok=True)
        homes.cells.mkdir(parents=True, exist_ok=True)
        return homes


def write_agent_config(
    config_home: Path,
    model: dict[str, str],
    thinking: str,
    models: dict[str, Any],
    workspace: Path,
) -> None:
    """The gateway's ``config.json`` (model, thinking level, workspace), ``models.json`` (pi's
    format, provider overrides) and the robot-use profile, under ``config_home/dimos/agent``."""
    agent_config = config_home / "dimos" / "agent"
    agent_config.mkdir(parents=True, exist_ok=True)
    settings = {"model": dict(model), "thinkingLevel": thinking, "workspace": str(workspace)}
    (agent_config / "config.json").write_text(json.dumps(settings, indent=2) + "\n")
    (agent_config / "models.json").write_text(json.dumps(models, indent=2) + "\n")
    shutil.copytree(PROFILE_SOURCE, agent_config / "profiles" / PROFILE_ID, dirs_exist_ok=True)


def agent_env(
    *,
    config: Path,
    data: Path,
    state: Path,
    cache: Path,
    runtime: Path,
    mcp_host: str,
    mcp_port: int,
) -> dict[str, str]:
    """The variables that give `dimos agent` its own directories, its socket under ``runtime``,
    and link it to one McpServer."""
    return {
        "MCPSERVER__HOST": mcp_host,
        "MCPSERVER__PORT": str(mcp_port),
        "XDG_CONFIG_HOME": str(config),
        "XDG_DATA_HOME": str(data),
        "XDG_STATE_HOME": str(state),
        "XDG_CACHE_HOME": str(cache),
        "XDG_RUNTIME_DIR": str(runtime),
    }


def _environments(args: argparse.Namespace, homes: Homes) -> tuple[dict[str, str], dict[str, str]]:
    """The policy server's environment and the gateway's.

    The gateway's state home is its own, so its run watcher never sees the policy server and
    never loads the agent's modules into it: the blueprint carries them.
    """
    socket = homes.agent / "runtime" / "dimos-agent.sock"
    if len(str(socket)) > MAX_SOCKET_PATH:
        sys.exit(f"--state-dir is too long for the gateway socket {socket}")
    write_agent_config(
        homes.agent / "config",
        {"provider": "google-vertex", "modelId": args.model},
        args.thinking,
        json.loads(MODELS_JSON.read_text()),
        workspace=CHECKOUT,
    )
    credentials = args.credentials.expanduser().resolve()
    project = json.loads(credentials.read_text())["project_id"]
    dimos_env = {
        **os.environ,
        "MCPSERVER__PORT": str(args.mcp_port),
        "XDG_STATE_HOME": str(homes.dimos_state),
        "CELLSMODULE__LOG_DIR": str(homes.cells),
    }
    gateway_env = {
        **os.environ,
        **agent_env(
            config=homes.agent / "config",
            data=homes.agent / "data",
            state=homes.agent / "state",
            cache=homes.agent / "cache",
            runtime=homes.agent / "runtime",
            mcp_host="127.0.0.1",
            mcp_port=args.mcp_port,
        ),
        "GOOGLE_APPLICATION_CREDENTIALS": str(credentials),
        "GOOGLE_CLOUD_PROJECT": project,
        "GOOGLE_CLOUD_LOCATION": args.location,
    }
    return dimos_env, gateway_env


def _stop(process: subprocess.Popen[Any], first: int, wait_s: float) -> None:
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, first)
        process.wait(timeout=wait_s)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()
    except ProcessLookupError:
        pass


@dataclass
class AgentRun:
    """One ``dimos agent run --json``: its conversation, items and outcome."""

    conversation: int | None = None
    items: list[dict[str, Any]] = field(default_factory=list)
    outcome: dict[str, Any] | None = None
    #: Why the launcher stopped it early (the episode ended meanwhile), or None.
    interrupted: str | None = None
    stderr: list[str] = field(default_factory=list)


def has_tool_calls(item: dict[str, Any]) -> bool:
    content = item.get("message", {}).get("content", [])
    return isinstance(content, list) and any(
        isinstance(block, dict) and block.get("type") == "toolCall" for block in content
    )


def reply_text(item: dict[str, Any]) -> str:
    content = item.get("message", {}).get("content", [])
    if isinstance(content, str):
        return content
    return "".join(
        block.get("text", "")
        for block in content
        if isinstance(block, dict) and block.get("type") == "text"
    )


def classify(run: AgentRun) -> str:
    """``text``: the run ended with a reply without a tool call. ``limit``: it ended on a tool
    round (the profile's reply limit). ``failed``: unanswered, or no outcome at all."""
    if run.outcome is None or run.outcome.get("status") != "done":
        return "failed"
    replies = [item for item in run.items if item.get("kind") == "assistant"]
    return "limit" if replies and has_tool_calls(replies[-1]) else "text"


class Gateway:
    """``dimos agent`` commands against the launcher's own gateway."""

    def __init__(self, env: dict[str, str]) -> None:
        self.env = env

    def run(
        self,
        text: str,
        *,
        conversation: int | None,
        images: Sequence[Path],
        interrupt: Callable[[], str | None],
    ) -> AgentRun:
        command = [str(DIMOS), "agent", "run", "--json"]
        if conversation is None:
            command += ["--profile", PROFILE_ID]
        else:
            command += ["--conversation", str(conversation)]
        for image in images:
            command += ["--image", str(image)]
        command += ["--", text]
        run = AgentRun(conversation=conversation)
        process = subprocess.Popen(
            command,
            cwd=CHECKOUT,
            env=self.env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )
        readers = [
            threading.Thread(target=self._read_stdout, args=(process, run), daemon=True),
            threading.Thread(target=self._read_stderr, args=(process, run), daemon=True),
        ]
        for reader in readers:
            reader.start()
        try:
            while process.poll() is None:
                reason = interrupt()
                if reason is not None:
                    run.interrupted = reason
                    break
                time.sleep(0.5)
        finally:
            # Interrupted, or everything is stopping: the conversation's run stops with the command.
            if process.poll() is None:
                if run.conversation is not None:
                    self.abort(run.conversation)
                _stop(process, signal.SIGTERM, 10.0)
            for reader in readers:
                reader.join(timeout=10.0)
        return run

    def abort(self, conversation: int) -> None:
        subprocess.run(
            [str(DIMOS), "agent", "abort", "--conversation", str(conversation)],
            cwd=CHECKOUT,
            env=self.env,
            capture_output=True,
            timeout=60,
        )

    @staticmethod
    def _read_stdout(process: subprocess.Popen[str], run: AgentRun) -> None:
        assert process.stdout is not None
        for line in process.stdout:
            try:
                record = json.loads(line)
            except ValueError:
                continue
            if "item" in record:
                run.items.append(record["item"])
            elif "outcome" in record:
                run.outcome = record["outcome"]

    @staticmethod
    def _read_stderr(process: subprocess.Popen[str], run: AgentRun) -> None:
        assert process.stderr is not None
        for line in process.stderr:
            run.stderr.append(line.rstrip())
            match = re.fullmatch(r"Conversation (\d+)", line.strip())
            if match is not None:
                run.conversation = int(match.group(1))


class Tasks:
    """RoboDojo's ``robot_task`` stream: the latest task, and which episodes are over."""

    def __init__(self, app: Dimos) -> None:
        self._lock = threading.Lock()
        self._latest: RobotTask | None = None
        self._over: set[int] = set()
        self._robot_task = _stream(app, "robot_task", "out")
        self._task_done = _stream(app, "task_done", "in")
        self._unsubscribe = self._robot_task.subscribe(self._on_task)

    def _on_task(self, task: RobotTask) -> None:
        with self._lock:
            self._latest = task
            if task.over:
                self._over.add(task.episode)

    def latest(self) -> RobotTask | None:
        with self._lock:
            return self._latest

    def over(self, episode: int) -> bool:
        with self._lock:
            latest = self._latest
            return episode in self._over or (latest is not None and latest.episode != episode)

    def done(self, episode: int, status: str) -> None:
        self._task_done.transport.broadcast(None, TaskDone(episode=episode, status=status))

    def close(self) -> None:
        self._unsubscribe()


def _stream(app: Dimos, name: str, direction: str) -> Any:
    for info in app.list_streams():
        if info.name == name and info.direction == direction and info.module_name is not None:
            return app.get_module(info.module_name).get_stream(name)
    raise LookupError(f"no module has the {direction} stream {name!r}")


class Episode:
    """One task as one conversation, from the opening to TaskDone."""

    def __init__(
        self,
        task: RobotTask,
        *,
        app: Dimos,
        tasks: Tasks,
        gateway: Gateway,
        homes: Homes,
        args: argparse.Namespace,
        check: Callable[[], None],
    ) -> None:
        self.task = task
        self.app = app
        self.tasks = tasks
        self.gateway = gateway
        self.homes = homes
        self.args = args
        self.check = check
        self.log_dir = Path(task.log_dir or homes.root / "episodes" / str(task.episode)).resolve()
        (self.log_dir / "images").mkdir(parents=True, exist_ok=True)
        self.started = time.monotonic()
        self.replies = 0
        self.conversation: int | None = None

    def log(self, kind: str, **data: Any) -> None:
        with (self.log_dir / "transcript.jsonl").open("a") as stream:
            stream.write(json.dumps({"t": time.time(), "kind": kind, **data}, default=str) + "\n")

    def event(self, kind: str, data: dict[str, Any]) -> None:
        try:
            robot_use: Any = find_robot_use(self.app)
            robot_use.event(kind, data)
        except Exception as error:
            print(f"[harness] could not log {kind}: {error}", flush=True)

    @property
    def minutes(self) -> float:
        return (time.monotonic() - self.started) / 60

    def _interrupt(self) -> str | None:
        self.check()
        if self.tasks.over(self.task.episode):
            return f"over: {OVER_SUMMARY}"
        if self.minutes >= self.args.episode_minutes:
            return f"limit: reached {self.minutes:.0f} minutes"
        return None

    def _opening(self) -> tuple[str, list[Path]]:
        client = RobotUseClient(lambda: find_robot_use(self.app))
        card, pictures = opening(client, self.task)
        paths = []
        for index, (label, data) in enumerate(pictures, 1):
            name = f"opening_{index}_{re.sub(r'[^A-Za-z0-9_.-]+', '_', label)[:60]}.jpg"
            path = self.log_dir / "images" / name
            path.write_bytes(data)
            paths.append(path)
        self.log("opening", card=card, pictures=[label for label, _ in pictures])
        return card, paths

    def run(self) -> str:
        """Runs the episode and returns its TaskDone status."""
        try:
            text, images = self._opening()
            status = self._converse(text, images)
        except Stop:
            raise
        except Exception as error:
            status = f"error: {type(error).__name__}: {error}"
        self._end(status)
        return status

    def _converse(self, text: str, images: list[Path]) -> str:
        continued = False
        failures = 0
        failing_since: float | None = None
        while True:
            run = self.gateway.run(
                text, conversation=self.conversation, images=images, interrupt=self._interrupt
            )
            if run.conversation is not None and self.conversation is None:
                self.conversation = run.conversation
                self.log("conversation", conversation=run.conversation)
            for item in run.items:
                self.log("item", item=item)
            self.replies += sum(1 for item in run.items if item.get("kind") == "assistant")
            if run.interrupted is not None:
                return run.interrupted
            kind = classify(run)
            self.log("run_end", outcome=run.outcome, end=kind)
            if kind == "limit":
                return f"limit: reached {self.replies} replies"
            if kind == "text":
                failures, failing_since = 0, None
                if not continued:
                    continued = True
                    text, images = CONTINUE, []
                    continue
                replies = [item for item in run.items if item.get("kind") == "assistant"]
                summary = reply_text(replies[-1]).strip() if replies else ""
                return f"done: {summary[:500]}"
            # Unanswered (the model kept failing past the harness's retries) or no outcome.
            now = time.monotonic()
            failing_since = now if failing_since is None else failing_since
            reason = (
                (run.outcome or {}).get("reason") or " / ".join(run.stderr[-3:]) or "no outcome"
            )
            if (now - failing_since) / 60 >= self.args.patience_min:
                return f"error: the model kept failing ({reason})"
            pause = min(30.0 * 2**failures, 300.0)
            failures += 1
            print(f"[harness] run failed ({reason}); retrying in {pause:.0f} s", flush=True)
            deadline = time.monotonic() + pause
            while time.monotonic() < deadline:
                interrupted = self._interrupt()
                if interrupted is not None:
                    return interrupted
                time.sleep(1.0)
            text, images = CONTINUE, []

    def _end(self, status: str) -> None:
        kind, _, summary = status.partition(": ")
        result = {
            "status": kind,
            "summary": summary,
            "replies": self.replies,
            "minutes": round(self.minutes, 2),
            "conversation": self.conversation,
        }
        self.log("finish", **result)
        self.event("planner_result", result)
        self.event("agent_finished", {"status": status})
        self.tasks.done(self.task.episode, status)
        if self.conversation is not None:
            cells = self.homes.cells / f"conversation-{self.conversation}"
            if cells.is_dir():
                shutil.copytree(cells, self.log_dir / "cells", dirs_exist_ok=True)
        print(f"[harness] episode {self.task.episode}: {status}", flush=True)


def _wait(check: Callable[[], None], ready: Callable[[], Any], what: str, timeout_s: float) -> Any:
    deadline = time.monotonic() + timeout_s
    while True:
        check()
        try:
            value = ready()
        except Exception:
            value = None
        if value:
            return value
        if time.monotonic() > deadline:
            raise Stop(f"timed out waiting for {what}", 1)
        time.sleep(1.0)


def _gateway_linked(env: dict[str, str]) -> bool:
    status = subprocess.run(
        [str(DIMOS), "agent", "status", "--json"],
        cwd=CHECKOUT,
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
    )
    if status.returncode != 0:
        return False
    # A dependency can print a load warning ahead of the JSON (the HTTP/3 transport does on glibc < 2.38).
    start = status.stdout.find("\n{") + 1 if not status.stdout.startswith("{") else 0
    link = json.loads(status.stdout[start:]).get("gateway", {}).get("link", {})
    return bool(link.get("state") == "up")


def main(argv: Sequence[str]) -> int:
    args, dimos_args = _parse(argv)
    homes = Homes.make(args.state_dir.resolve())
    dimos_env, gateway_env = _environments(args, homes)
    domain = zenoh_domain(dimos_args)
    if domain is not None:
        global_config.update(zenoh_domain=domain)
    if not args.no_build:
        # Builds the gateway bundle when its sources changed; nothing to do otherwise.
        subprocess.run([str(DIMOS), "agent", "version"], env=gateway_env, check=True)
    stopping: list[str] = []
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda number, _: stopping.append(signal.Signals(number).name))
    deadline = time.monotonic() + args.timeout_min * 60
    processes: list[tuple[subprocess.Popen[bytes], int]] = []
    app: Dimos | None = None
    tasks: Tasks | None = None
    with (
        (homes.root / "dimos.log").open("ab") as dimos_log,
        (homes.root / "gateway.log").open("ab") as gateway_log,
    ):
        policy = subprocess.Popen(
            [str(args.dimos), *dimos_args],
            cwd=CHECKOUT,
            env=dimos_env,
            stdout=dimos_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        processes.append((policy, signal.SIGINT))
        gateway: subprocess.Popen[bytes] | None = None

        def check() -> None:
            if stopping:
                raise Stop(f"received {stopping[0]}", 0)
            if policy.poll() is not None:
                raise Stop(f"the policy server exited with {policy.returncode}", policy.returncode)
            if gateway is not None and gateway.poll() is not None:
                raise Stop(f"the gateway exited with {gateway.returncode}; see gateway.log", 1)
            if time.monotonic() > deadline:
                raise Stop(f"--timeout-min {args.timeout_min} passed", 1)

        code = 0
        try:
            server = McpAdapter(mcp_url("127.0.0.1", args.mcp_port), timeout=10)
            _wait(
                check,
                lambda: any(tool["name"] == "python" for tool in server.list_tools()),
                "McpServer to offer python",
                deadline - time.monotonic(),
            )
            app = _wait(check, lambda: Dimos.connect(timeout=5.0), "the stack", 120.0)
            assert app is not None
            tasks = Tasks(app)
            gateway = subprocess.Popen(
                [str(DIMOS), "agent", "gateway"],
                cwd=CHECKOUT,
                env=gateway_env,
                stdout=gateway_log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            processes.append((gateway, signal.SIGTERM))
            _wait(check, lambda: _gateway_linked(gateway_env), "the gateway's DimOS link", 300.0)
            # The link refreshes the tool catalog at once; give it a moment to register python.
            time.sleep(3.0)
            seen: set[int] = set()
            closed = 0
            while args.episodes == 0 or closed < args.episodes:
                task = _wait(
                    check,
                    functools.partial(_new_task, tasks, seen),
                    "a task",
                    deadline - time.monotonic(),
                )
                seen.add(task.episode)
                Episode(
                    task,
                    app=app,
                    tasks=tasks,
                    gateway=Gateway(gateway_env),
                    homes=homes,
                    args=args,
                    check=check,
                ).run()
                _wait(
                    check,
                    functools.partial(
                        _trial_ended, tasks, task.episode, time.monotonic(), args.grace_s
                    ),
                    "the trial's end",
                    args.grace_s + 10.0,
                )
                closed += 1
            reason = f"{closed} episode(s) done"
        except Stop as stop:
            reason, code = str(stop), stop.code
        print(f"[harness] stopping: {reason}", flush=True)
        if tasks is not None:
            tasks.close()
        if app is not None:
            app.stop()
        for process, first in processes:
            _stop(process, first, 30.0)
    shutil.rmtree(homes.agent / "runtime", ignore_errors=True)
    return code


def _trial_ended(tasks: Tasks, episode: int, ended: float, grace_s: float) -> bool:
    """The benchmark ended the trial, or ``grace_s`` passed since the episode ended."""
    return tasks.over(episode) or time.monotonic() - ended > grace_s


def _new_task(tasks: Tasks, seen: set[int]) -> RobotTask | None:
    task = tasks.latest()
    if task is None or task.over or task.episode in seen:
        return None
    return task


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
