# Copyright 2025-2026 Dimensional Inc.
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

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from threading import Event, Thread
import time
from typing import TYPE_CHECKING, Any
from unittest.mock import Mock

import numpy as np
import zenoh

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.global_config import TransportBackend, global_config
from dimos.core.module import Module
from dimos.core.native_module import NativeModule
from dimos.core.stream import In, Out
from dimos.core.transport_factory import rpc_backend
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.utils.testing.install import link_dimos

if TYPE_CHECKING:
    import pytest

# As many points as a Go2 scan, so that the LCM transport still has to split the message.
SCAN_POINTS = 28_000

# A stand-in for a native executable. It writes the CLI arguments it got to a file.
NATIVE_ECHO = str(Path(__file__).parent / "demos" / "native_echo.py")


class MockRobotClient(Module):
    """A robot for the tests of core. Ten times a second it publishes a pose and a scan."""

    odometry: Out[PoseStamped]
    lidar: Out[PointCloud2]
    mov: In[Vector3]

    mov_msg_count = 0

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop_event = Event()
        self._thread: Thread | None = None

    def mov_callback(self, msg) -> None:  # type: ignore[no-untyped-def]
        self.mov_msg_count += 1

    @rpc
    def start(self) -> None:
        super().start()

        # The loop builds a scan between poses, and the first one imports open3d.
        # Pay it before the loop publishes anything so the tests' 10 s waits for
        # the next pose never sit behind it.
        PointCloud2.lcm_warmup()

        self._stop_event.clear()
        self._thread = Thread(target=self.odomloop)
        self._thread.start()
        self.mov.subscribe(self.mov_callback)

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)

        super().stop()

    def odomloop(self) -> None:
        points = np.random.default_rng(0).uniform(-5.0, 5.0, (SCAN_POINTS, 3))
        step = 0
        while not self._stop_event.wait(0.1):
            now = time.time()
            # Each pose differs from the one before it.
            self.odometry.publish(
                PoseStamped(ts=now, frame_id="world", position=[0.1 * step, 0.0, 0.0])
            )
            self.lidar.publish(PointCloud2.from_numpy(points, frame_id="world", timestamp=now))
            step += 1


def offline(monkeypatch: "pytest.MonkeyPatch", transport: TransportBackend) -> None:
    """Global config and RPC set so a module can be built and serialized without a network."""

    def unexpected_open(*args: Any, **kwargs: Any) -> None:
        raise AssertionError("Serializing native configuration must not open a Zenoh session")

    monkeypatch.setattr(zenoh, "open", unexpected_open)
    monkeypatch.setattr(global_config, "transport", transport)
    monkeypatch.setattr(global_config, "robot_ip", "192.0.2.10")
    monkeypatch.setattr(global_config, "robot_ips", None)
    monkeypatch.setattr(global_config, "zenoh_interface", "")
    monkeypatch.setattr(global_config, "zenoh_scouting", False)
    monkeypatch.setattr(global_config, "zenoh_mode", "peer")
    monkeypatch.setattr(global_config, "zenoh_connect", "")
    # Construction starts RPC even without ports. Serialization needs neither
    # a live RPC server nor a session retained in the process-default pool.
    backend = rpc_backend()
    monkeypatch.setattr(backend, "start", Mock())
    monkeypatch.setattr(backend, "serve_module_rpc", Mock())
    monkeypatch.setattr(backend, "stop", Mock())


def native_launch_line(
    monkeypatch: "pytest.MonkeyPatch",
    transport: TransportBackend,
    module_cls: type[NativeModule],
    **config_kwargs: Any,
) -> dict[str, Any]:
    """The launch line the native subprocess would get, without spawning it."""
    offline(monkeypatch, transport)
    module = module_cls(executable=NATIVE_ECHO, stdin_config=True, **config_kwargs)
    try:
        launch: dict[str, Any] = json.loads(module._stdin_blob({}))
        return launch
    finally:
        module.stop()


def make_prebuilt(native_dir: Path, name: str) -> Path:
    """An empty file where DIMOS_NATIVE_DIR holds the prebuilt binary of a native module."""
    exe = native_dir / name / "bin" / name
    exe.parent.mkdir(parents=True)
    exe.touch()
    return exe


_PING_COORDINATOR = """
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC

client = CoordinatorRPC.connect(timeout=30)
print(client.call("ping"))
client.stop()
"""


def _sweep_leftover_daemons(state_dir: Path) -> None:
    """Kill any daemon process group a failed run left behind."""
    for entry_path in state_dir.glob("dimos/runs/*.json"):
        try:
            pid = json.loads(entry_path.read_text())["pid"]
        except (json.JSONDecodeError, KeyError, OSError):
            continue
        for sig in (signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(os.getpgid(pid), sig)
            except (ProcessLookupError, PermissionError):
                break
            time.sleep(1.0)


def run_daemon_over_zenoh(
    tmp_path: Path, name: str, *options: str, dotenv: bool = False
) -> tuple[str, str]:
    """Start `dimos run <name> --daemon` on zenoh, ping its coordinator, then stop it.

    Returns the log of the run and the output of `dimos status`.

    Everything runs in subprocesses: the daemon must survive a real double fork
    (zenoh's tokio runtime does not survive fork, so the daemon process must not
    inherit any zenoh state), and the client must be a genuinely separate process.
    This also keeps zenoh threads out of the pytest process.

    With `dotenv` the state directory is named only by a .env file in the working
    directory, so the run also covers a registry path that comes from dotenv alone.
    """
    env = os.environ | {
        "DIMOS_TRANSPORT": "zenoh",
        # Never touch the developer's real registry/config, even without xdist.
        "XDG_STATE_HOME": str(tmp_path / "state"),
        "XDG_CONFIG_HOME": str(tmp_path / "config"),
    }
    cwd = None
    if dotenv:
        # The CLI reads the temporary working directory's file, not the developer's .env.
        (tmp_path / ".env").write_text(f"XDG_STATE_HOME={env.pop('XDG_STATE_HOME')}\n")
        env.pop("PYTEST_VERSION", None)
        env["HOME"] = str(tmp_path / "home")
        env["PYTHONPATH"] = os.pathsep.join([link_dimos(tmp_path), env.get("PYTHONPATH", "")])
        cwd = tmp_path
    dimos = [sys.executable, "-m", "dimos.cli.dimos"]
    # File, not pipe: the daemon's forkserver inherits the CLI's stdout/stderr
    # and holds them open forever, so a pipe would block subprocess.run.
    run_log = tmp_path / "run.log"
    try:
        with run_log.open("w") as log:
            run = subprocess.run(
                [
                    *dimos,
                    "--replay",
                    "run",
                    name,
                    "--daemon",
                    *options,
                    "--viewer",
                    "none",
                    "--n-workers",
                    "1",
                ],
                env=env,
                cwd=cwd,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=120,
            )
        assert run.returncode == 0, f"dimos run --daemon failed:\n{run_log.read_text()}"

        client = subprocess.run(
            [sys.executable, "-c", _PING_COORDINATOR],
            env=env,
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=60,
        )
        assert "pong" in client.stdout, (
            f"Coordinator/ping unreachable from an out-of-process zenoh client:\n"
            f"{client.stdout}\n{client.stderr}"
        )
        status = subprocess.run(
            [*dimos, "status"], env=env, cwd=cwd, capture_output=True, text=True, timeout=30
        )
        assert name in status.stdout, status.stdout + status.stderr
        assert list((tmp_path / "state/dimos/runs").glob("*.json"))
    finally:
        stopped = subprocess.run(
            [*dimos, "stop"], env=env, cwd=cwd, capture_output=True, text=True, timeout=60
        )
        _sweep_leftover_daemons(tmp_path / "state")
        _sweep_leftover_daemons(tmp_path / "home/.local/state")
    assert stopped.returncode == 0, stopped.stdout + stopped.stderr
    return run_log.read_text(), status.stdout
