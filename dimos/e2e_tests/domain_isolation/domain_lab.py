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

"""Subprocess and network fixtures for the domain acceptance tests."""

from __future__ import annotations

from collections.abc import Callable, Iterator, Sequence
from contextlib import ExitStack, contextmanager
import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import tempfile
import termios
import time
from typing import Any, ClassVar
import unittest
from uuid import uuid4

import pexpect
from pexpect.fdpexpect import fdspawn
import zenoh

HERE = Path(__file__).resolve().parent
PYTHON = sys.executable
CLI = str(Path(PYTHON).with_name("dimos"))


def free_endpoint() -> str:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return f"tcp/127.0.0.1:{sock.getsockname()[1]}"


def zenoh_session(mode: str, endpoint: str) -> zenoh.Session:
    options = zenoh.Config()
    options.insert_json5("mode", json.dumps(mode))
    options.insert_json5("scouting/multicast/enabled", "false")
    options.insert_json5("scouting/gossip/enabled", "false")
    key = "listen/endpoints" if mode == "router" else "connect/endpoints"
    options.insert_json5(key, json.dumps([endpoint]))
    return zenoh.open(options)


def eventually(check: Callable[[], None], timeout: float = 15) -> None:
    deadline = time.monotonic() + timeout
    while True:
        try:
            check()
            return
        except AssertionError:
            if time.monotonic() >= deadline:
                raise
        time.sleep(0.15)


def diagnostic(output: str) -> str:
    return "\n".join(
        line
        for line in output.splitlines()
        if line.strip() and not line.startswith(("│", "╭", "╰", "  File ", "    "))
    )[-3000:]


def records(output: str) -> list[Any]:
    return [
        json.loads(line.removeprefix("DOMAIN_E2E "))
        for line in output.splitlines()
        if line.startswith("DOMAIN_E2E ")
    ]


def stop_group(process: subprocess.Popen[Any]) -> None:
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=4)
    except (ProcessLookupError, PermissionError):
        # macOS may deny the signal if the child exited after poll().
        if process.poll() is None:
            raise


@contextmanager
def terminal(args: list[str], cwd: Path, env: dict[str, str]) -> Iterator[fdspawn[str]]:
    master, slave = os.openpty()
    try:
        termios.tcsetwinsize(slave, (24, 100))
        process = subprocess.Popen(
            args, stdin=slave, stdout=slave, stderr=slave, cwd=cwd, env=env, start_new_session=True
        )
    except BaseException:
        os.close(master)
        raise
    finally:
        os.close(slave)
    screen: fdspawn[str] = fdspawn(master, encoding="utf-8", timeout=20)
    try:
        yield screen
        if screen.flag_eof:
            process.wait(timeout=4)
    finally:
        screen.close()
        stop_group(process)


class Child:
    def __init__(self, command: list[str], cwd: Path, env: dict[str, str], log: Path) -> None:
        self.log = log
        self.closed = False
        with log.open("wb") as output:
            self.process = subprocess.Popen(
                command,
                cwd=cwd,
                env=env,
                stdin=subprocess.PIPE,
                stdout=output,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                text=True,
            )

    def output(self) -> str:
        return self.log.read_text(errors="replace")

    def check_running(self) -> None:
        if self.process.poll() is not None:
            raise RuntimeError(
                f"process exited {self.process.returncode}\n{diagnostic(self.output())}"
            )

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        stop_group(self.process)
        if self.process.stdin is not None:
            self.process.stdin.close()


class DomainLab(unittest.TestCase):
    blueprints: ClassVar[dict[str, str]] = {
        name: f"domain_fixture:{name}" for name in ("alpha", "beta", "isolated")
    }
    root: ClassVar[Path]
    alpha: ClassVar[Path]
    beta: ClassVar[Path]
    env: ClassVar[dict[str, str]]
    router: ClassVar[zenoh.Session]
    endpoint: ClassVar[str]

    @classmethod
    def setUpClass(cls) -> None:
        resources = ExitStack()
        cls.addClassCleanup(resources.close)
        cls.root = Path(
            resources.enter_context(tempfile.TemporaryDirectory(prefix="dimos-domain-"))
        )
        cls.alpha = cls.root / "checkout A"
        cls.beta = cls.root / "checkout B"
        (cls.root / "runtime").mkdir(mode=0o700)
        cls.endpoint = free_endpoint()
        cls.router = resources.enter_context(zenoh_session("router", cls.endpoint))
        cls.env = {
            key: value
            for key, value in os.environ.items()
            if key
            in (
                "PATH",
                "LANG",
                "LC_ALL",
                "LD_LIBRARY_PATH",
                "COVERAGE_PROCESS_START",
                "COVERAGE_FILE",
            )
        }
        cls.env.update(
            {
                "HOME": str(cls.root),
                "XDG_STATE_HOME": str(cls.root / "state"),
                "XDG_RUNTIME_DIR": str(cls.root / "runtime"),
                "XDG_CONFIG_HOME": str(cls.root / "config"),
                "XDG_CACHE_HOME": str(cls.root / "cache"),
                "PYTHONPATH": os.pathsep.join(
                    [str(HERE), str(cls.root), os.environ.get("PYTHONPATH", "")]
                ),
                "PYTHONDONTWRITEBYTECODE": "1",
                "PYTHONUNBUFFERED": "1",
                "NO_COLOR": "1",
                "ZENOH_MODE": "client",
                "ZENOH_CONNECT": cls.endpoint,
                "ZENOH_SCOUTING": "0",
                "ZENOH_SHM": "0",
                "DIMOS_TRANSPORT": "zenoh",
                "RAYON_NUM_THREADS": "2",
                "OPENBLAS_NUM_THREADS": "1",
                "OMP_NUM_THREADS": "1",
            }
        )
        registry = cls.root / "domain_fixture-1.dist-info"
        registry.mkdir()
        (registry / "METADATA").write_text(
            "Metadata-Version: 2.1\nName: domain-fixture\nVersion: 1\n"
        )
        (registry / "entry_points.txt").write_text(
            "[dimos.blueprints]\n"
            + "".join(f"domain-e2e-{name} = {entry}\n" for name, entry in cls.blueprints.items())
        )
        repo = cls.root / "empty-repo"
        cls.execute(["git", "init", "-q", str(repo)])
        cls.execute(
            [
                "git",
                "-c",
                "user.name=Fixture",
                "-c",
                "user.email=fixture@localhost",
                "commit",
                "--allow-empty",
                "-qm",
                "Empty fixture",
            ],
            cwd=repo,
        )
        for checkout in (cls.alpha, cls.beta):
            cls.execute(["git", "worktree", "add", "-q", "--detach", str(checkout)], cwd=repo)

    @classmethod
    def execute(
        cls,
        args: list[str],
        *,
        cwd: Path | None = None,
        env: dict[str, str] | None = None,
        check: bool = True,
        timeout: float = 20,
    ) -> subprocess.CompletedProcess[str]:
        result = subprocess.run(
            args,
            cwd=cwd or cls.root,
            env=cls.env | (env or {}),
            stdin=subprocess.DEVNULL,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout,
        )
        if check and result.returncode:
            raise AssertionError(
                f"{args[0]} exited {result.returncode}\n{diagnostic(result.stdout)}"
            )
        return result

    @classmethod
    def child(
        cls, args: list[str], *, cwd: Path | None = None, env: dict[str, str] | None = None
    ) -> Child:
        child = Child(args, cwd or cls.root, cls.env | (env or {}), cls.root / f"{uuid4().hex}.log")
        cls.addClassCleanup(child.close)
        return child

    @classmethod
    def stack(
        cls,
        name: str,
        cwd: Path,
        *,
        flags: Sequence[str] = (),
        env: dict[str, str] | None = None,
        prefix: Sequence[str] = (),
        extra: Sequence[str] = (),
    ) -> Child:
        return cls.child(
            [
                *prefix,
                CLI,
                "--viewer",
                "none",
                "--n-workers",
                "1",
                *flags,
                "run",
                f"domain-fixture.domain-e2e-{name}",
                *extra,
            ],
            cwd=cwd,
            env={"DOMAIN_E2E_ROBOT": name} | (env or {}),
        )

    @classmethod
    def client(
        cls,
        *args: str,
        cwd: Path | None = None,
        env: dict[str, str] | None = None,
        prefix: Sequence[str] = (),
    ) -> Any:
        result = cls.execute(
            [*prefix, PYTHON, str(HERE / "domain_client.py"), *args], cwd=cwd, env=env
        )
        data = records(result.stdout)
        if not data:
            raise AssertionError(f"no client result\n{diagnostic(result.stdout)}")
        return data[-1]

    @classmethod
    def ready(
        cls,
        server: Child,
        *args: str,
        cwd: Path | None = None,
        env: dict[str, str] | None = None,
        prefix: Sequence[str] = (),
    ) -> None:
        def check() -> None:
            server.check_running()
            cls.client(*args, cwd=cwd, env=env, prefix=prefix)

        try:
            eventually(check, 35)
        except AssertionError as exc:
            raise AssertionError(f"{exc}\nserver: {diagnostic(server.output())}") from None

    @classmethod
    def config(
        cls,
        cwd: Path,
        *,
        env: dict[str, str] | None = None,
        flags: Sequence[str] = (),
        prefix: Sequence[str] = (),
    ) -> dict[str, str]:
        result = cls.execute([*prefix, CLI, *flags, "show-config"], cwd=cwd, env=env)
        return dict(re.findall(r"^(\w+):[ \t]*([^\n]*)$", result.stdout, re.MULTILINE))

    def shell_robot(self, cwd: Path, flags: Sequence[str] = ()) -> str:
        with terminal(
            [CLI, *flags, "shell"], cwd, self.env | {"IPY_TEST_SIMPLE_PROMPT": "1", "TERM": "dumb"}
        ) as shell:
            shell.expect(r"In \[\d+\]:")
            shell.sendline("print('CONNECTED=' + app.DomainProbe.identify())")
            shell.expect(r"\r?\nCONNECTED=(\w+)\r?\n")
            assert isinstance(shell.match, re.Match)
            identity = shell.match.group(1)
            shell.sendline("exit")
            shell.expect(pexpect.EOF)
            return identity
