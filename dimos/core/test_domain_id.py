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

"""Unit and multi-process behavioral tests for transport-agnostic DIMOS_DOMAIN_ID."""

from __future__ import annotations

from collections.abc import Callable
from contextlib import ExitStack
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time
from typing import Any
import uuid

import pytest
from typer.testing import CliRunner
import zenoh

from dimos.cli.dimos import main as cli_main
from dimos.core import domain_id
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.domain_id import (
    DDS_MAX_DOMAIN_ID,
    DEFAULT_LCM_PORT,
    DOMAIN_ID_PATTERN,
    LCM_DOMAIN_PORT_BASE,
    LCM_DOMAIN_PORT_BUCKETS,
    dds_domain_id,
    default_domain_id,
    lcm_port_for_domain,
    lcm_url_for_domain,
    sanitize_domain_segment,
    zenoh_prefix_for_domain,
)
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module, ModuleConfig
from dimos.core.native_module import LogFormat, NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.core.transport_factory import make_transport, transport_topic
from dimos.msgs.std_msgs.String import String
from dimos.protocol.pubsub.impl.zenohpubsub import Zenoh
from dimos.robot.deeprobotics.m20.blueprints.m20 import m20
from dimos.robot.manipulators.openarm.blueprints.mini_teleop import (
    teleop_openarm_mini_follower,
    teleop_openarm_mini_joycon_leader,
    teleop_openarm_mini_leader,
)
from dimos.robot.unitree.go2.dds.blueprints import go2_dds, go2_nav, go2_nav_viewer
from dimos.utils.testing.domain_process import run_domain_probe
from dimos.utils.testing.waiting import wait_until
from dimos.visualization.rerun.bridge import RerunBridgeModule
from experimental.gateway import live as gateway_live

_DOMAIN_RE = re.compile(DOMAIN_ID_PATTERN)
_REPO_ROOT = Path(__file__).resolve().parents[2]


class _DummyConfig(ModuleConfig):
    value: int = 1


class _DummyModule(Module):
    config: _DummyConfig


class _TalkerConfig(ModuleConfig):
    label: str = "a"


class _Talker(Module):
    config: _TalkerConfig
    chatter: Out[String]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.wait(0.05):
            self.chatter.publish(String(self.config.label))

    @rpc
    def worker_pid(self) -> int:
        return os.getpid()

    @rpc
    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        super().stop()


class _Listener(Module):
    chatter: In[String]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._lock = threading.Lock()
        self._messages: list[str] = []
        self._unsub: Callable[[], None] | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self._unsub = self.chatter.subscribe(self._on_msg)

    def _on_msg(self, msg: String) -> None:
        with self._lock:
            self._messages.append(msg.data)

    @rpc
    def received(self) -> list[str]:
        with self._lock:
            return list(self._messages)

    @rpc
    def worker_pid(self) -> int:
        return os.getpid()

    @rpc
    def stop(self) -> None:
        if self._unsub is not None:
            self._unsub()
            self._unsub = None
        super().stop()


class _ProbeNativeConfig(NativeModuleConfig):
    executable: str = ""
    output_file: str = ""
    log_format: LogFormat = LogFormat.TEXT


class _ProbeNative(NativeModule):
    config: _ProbeNativeConfig
    chatter: In[String]


_pinned_empty_domain_bp = autoconnect(
    _Talker.blueprint(label="from-pinned"),
    _Listener.blueprint(),
).global_config(domain_id="", n_workers=1, viewer="none")


def _make_git_worktrees(root: Path) -> tuple[Path, Path, Path, Path]:
    """Create a real git repo ``dimos-a``, subdir ``scripts``, worktree ``dimos-b``, and ``outside``."""
    repo_a = root / "dimos-a"
    repo_a.mkdir()
    git_env = os.environ | {
        "GIT_AUTHOR_NAME": "Test",
        "GIT_AUTHOR_EMAIL": "test@example.com",
        "GIT_COMMITTER_NAME": "Test",
        "GIT_COMMITTER_EMAIL": "test@example.com",
    }
    subprocess.run(["git", "init", "-q"], cwd=repo_a, env=git_env, check=True)
    (repo_a / "README.md").write_text("worktree test\n")
    subprocess.run(["git", "add", "README.md"], cwd=repo_a, env=git_env, check=True)
    subprocess.run(["git", "commit", "-q", "-m", "init"], cwd=repo_a, env=git_env, check=True)

    sub_a = repo_a / "scripts"
    sub_a.mkdir()

    worktree_b = root / "dimos-b"
    subprocess.run(
        ["git", "worktree", "add", "-q", "-b", "branch-b", str(worktree_b)],
        cwd=repo_a,
        env=git_env,
        check=True,
    )

    outside = root / "outside"
    outside.mkdir()
    return repo_a, sub_a, worktree_b, outside


def _sweep_leftover_daemons(state_dir: Path) -> None:
    """Kill any daemon process group left behind by a test failure."""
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
            time.sleep(0.5)


def _write_native_probe_script(path: Path) -> Path:
    path.write_text(
        f"#!{sys.executable}\n"
        "import json, os, signal, sys, threading\n"
        "from pathlib import Path\n"
        "stop = threading.Event()\n"
        "signal.signal(signal.SIGTERM, lambda *_: stop.set())\n"
        "args = sys.argv[1:]\n"
        "out = args[args.index('--output_file') + 1]\n"
        "Path(out).write_text(json.dumps({\n"
        "    'argv': args,\n"
        "    'pid': os.getpid(),\n"
        "    'DIMOS_TRANSPORT': os.environ.get('DIMOS_TRANSPORT'),\n"
        "    'LCM_DEFAULT_URL': os.environ.get('LCM_DEFAULT_URL'),\n"
        "}))\n"
        "stop.wait(60)\n"
    )
    path.chmod(0o755)
    return path


def _clean_env(
    extra: dict[str, str] | None = None, *, strip: set[str] | None = None
) -> dict[str, str]:
    drop = {"DIMOS_DOMAIN_ID", "DOMAIN_ID", "ZENOH_DOMAIN"} | (strip or set())
    env = {k: v for k, v in os.environ.items() if k not in drop}
    if extra:
        env.update(extra)
    return env


def test_default_domain_id_isolates_worktrees_and_binds_same_checkout(tmp_path: Path) -> None:
    repo_a, sub_a, worktree_b, _outside = _make_git_worktrees(tmp_path)

    domain_a = default_domain_id(repo_a, machine_id="machine-1")
    domain_sub_a = default_domain_id(sub_a, machine_id="machine-1")
    domain_b = default_domain_id(worktree_b, machine_id="machine-1")

    assert domain_a == domain_sub_a
    assert domain_a != domain_b
    assert domain_a.startswith("dimos-a-")
    assert domain_b.startswith("dimos-b-")
    assert _DOMAIN_RE.fullmatch(domain_a)
    assert _DOMAIN_RE.fullmatch(domain_b)


def test_default_domain_id_isolates_same_basename_at_different_paths(tmp_path: Path) -> None:
    ws_1 = tmp_path / "agent-1" / "dimos"
    ws_2 = tmp_path / "agent-2" / "dimos"
    ws_1.mkdir(parents=True)
    ws_2.mkdir(parents=True)

    d1 = default_domain_id(ws_1, machine_id="machine-1")
    d2 = default_domain_id(ws_2, machine_id="machine-1")

    assert d1.startswith("dimos-")
    assert d2.startswith("dimos-")
    assert d1 != d2


def test_default_domain_id_isolates_different_machines_with_same_directory(tmp_path: Path) -> None:
    checkout = tmp_path / "dimos"
    checkout.mkdir()

    laptop = default_domain_id(checkout, machine_id="laptop-0001")
    robot = default_domain_id(checkout, machine_id="robot-0002")

    assert laptop != robot
    assert laptop == default_domain_id(checkout, machine_id="laptop-0001")


def test_default_domain_id_ignores_random_node_addresses(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(domain_id, "_LINUX_MACHINE_ID_PATHS", ())
    monkeypatch.setattr(domain_id, "_read_macos_machine_id", lambda: None)
    monkeypatch.setattr(domain_id.socket, "gethostname", lambda: "test-host")
    # Recompute as a fresh process would, without changing the shared cache.
    monkeypatch.setattr(domain_id, "_compute_machine_id", domain_id._compute_machine_id.__wrapped__)
    expected = default_domain_id(tmp_path, machine_id="test-host")
    for node in (0x010000000001, 0x010000000002):
        monkeypatch.setattr(uuid, "getnode", lambda node=node: node)
        assert default_domain_id(tmp_path) == expected


@pytest.mark.parametrize("raw_name", ["dimos", "my workspace (2)!"])
def test_sanitize_and_autogen_yield_valid_zenoh_key_segment(tmp_path: Path, raw_name: str) -> None:
    slug = sanitize_domain_segment(raw_name)
    assert slug
    assert _DOMAIN_RE.fullmatch(slug)

    workspace = tmp_path / raw_name
    workspace.mkdir()
    generated = default_domain_id(workspace, machine_id="m1")
    assert _DOMAIN_RE.fullmatch(generated)
    assert "/" not in generated
    assert zenoh.KeyExpr(f"dimos-domains/{generated}/rpc/Coordinator/ping")


def test_zenoh_prefix_keeps_string_domains_and_hosted_run_ids() -> None:
    assert zenoh_prefix_for_domain("") == "dimos/"
    assert zenoh_prefix_for_domain("office2") == "dimos-domains/office2/"
    assert (
        zenoh_prefix_for_domain("20260101-000000-abcd-daemon")
        == "dimos-domains/20260101-000000-abcd-daemon/"
    )
    with pytest.raises(ValueError, match="Invalid domain id"):
        zenoh_prefix_for_domain("bad/domain")


def test_lcm_port_mapping_is_deterministic_and_disjoint_from_stock() -> None:
    assert lcm_port_for_domain("") == DEFAULT_LCM_PORT
    assert lcm_url_for_domain("") == "udpm://239.255.76.67:7667?ttl=0"

    port_a = lcm_port_for_domain("worktree-alpha")
    port_b = lcm_port_for_domain("worktree-beta")
    port_hosted = lcm_port_for_domain("20260101-000000-abcd-daemon")

    for port in (port_a, port_b, port_hosted):
        assert LCM_DOMAIN_PORT_BASE <= port < LCM_DOMAIN_PORT_BASE + LCM_DOMAIN_PORT_BUCKETS
        assert port != DEFAULT_LCM_PORT
    assert port_a == lcm_port_for_domain("worktree-alpha")
    assert port_a != port_b


def test_dds_domain_id_mapping_covers_0_to_101() -> None:
    assert dds_domain_id("") == 0
    assert dds_domain_id("0") == 0
    assert dds_domain_id("1") == 1
    assert dds_domain_id("42") == 42
    assert dds_domain_id("101") == 101

    for name in ("102", "office2", "dimos-a-1234abcd", "20260101-000000-abcd-daemon", "00"):
        mapped = dds_domain_id(name)
        assert 1 <= mapped <= DDS_MAX_DOMAIN_ID
        assert mapped == dds_domain_id(name)

    with pytest.raises(ValueError, match="Invalid domain id"):
        dds_domain_id("bad/domain")


def test_blueprint_config_parser_handles_domain_id_and_legacy_aliases(tmp_path: Path) -> None:
    parser = BlueprintConfigParser(_DummyModule.blueprint())

    parsed_ab = parser.parse(environ={"DIMOS_DOMAIN_ID": "winner", "ZENOH_DOMAIN": "loser"})
    parsed_ba = parser.parse(environ={"ZENOH_DOMAIN": "loser", "DIMOS_DOMAIN_ID": "winner"})
    assert parsed_ab.global_config["domain_id"] == "winner"
    assert parsed_ba.global_config["domain_id"] == "winner"

    assert parser.parse(environ={"ZENOH_DOMAIN": "legacy-only"}).global_config["domain_id"] == (
        "legacy-only"
    )
    assert parser.parse(environ={"DIMOS_DOMAIN_ID": ""}).global_config["domain_id"] == ""
    assert (
        parser.parse(["--domain-id", "cli-dom"], environ={}).global_config["domain_id"] == "cli-dom"
    )
    assert (
        parser.parse(["--zenoh-domain", "legacy-cli"], environ={}).global_config["domain_id"]
        == "legacy-cli"
    )
    assert parser.parse(["--domain-id="], environ={}).global_config["domain_id"] == ""

    cfg_file = tmp_path / "cfg.json"
    cfg_file.write_text(json.dumps({"g": {"zenoh_domain": "from-json"}}))
    assert parser.parse(config_path=cfg_file, environ={}).global_config["domain_id"] == "from-json"
    assert (
        BlueprintConfigParser.preparse_global_config(config_path=cfg_file, environ={})["domain_id"]
        == "from-json"
    )

    bp = _DummyModule.blueprint().global_config(zenoh_domain="from-bp")
    assert BlueprintConfigParser(bp).parse(environ={}).global_config["domain_id"] == "from-bp"


def test_cli_root_accepts_domain_id_and_zenoh_domain_flags() -> None:
    runner = CliRunner()

    res_new = runner.invoke(cli_main, ["--domain-id", "lab-alpha", "show-config"])
    assert res_new.exit_code == 0, res_new.output
    assert "domain_id: lab-alpha" in res_new.output

    res_legacy = runner.invoke(cli_main, ["--zenoh-domain", "lab-beta", "show-config"])
    assert res_legacy.exit_code == 0, res_legacy.output
    assert "domain_id: lab-beta" in res_legacy.output

    res_empty = runner.invoke(cli_main, ["--domain-id", "", "show-config"])
    assert res_empty.exit_code == 0, res_empty.output
    assert "domain_id: \n" in res_empty.output


def test_m20_simulation_uses_the_checkout_domain_and_allows_override() -> None:
    parser = BlueprintConfigParser(m20.solidify(choices={"M20Mode": "sim"}))
    assert parser.parse(environ={}).global_config["domain_id"] == default_domain_id()
    override = parser.parse(["--domain-id", "m20-cell"], environ={})
    assert override.global_config["domain_id"] == "m20-cell"


def test_fixed_key_and_split_blueprints_pin_default_namespace_and_allow_override() -> None:
    for bp in (go2_dds, go2_nav, go2_nav_viewer):
        solid = bp.solidify() if hasattr(bp, "solidify") else bp
        parsed = BlueprintConfigParser(solid).parse([], environ={})
        assert parsed.global_config["domain_id"] == ""
        overridden = BlueprintConfigParser(solid).parse([], environ={"DIMOS_DOMAIN_ID": "go2-lab"})
        assert overridden.global_config["domain_id"] == "go2-lab"

    viewer_g = GlobalConfig.model_validate(
        BlueprintConfigParser(go2_nav_viewer.solidify()).parse([], environ={}).global_config
    )
    assert transport_topic("tf", viewer_g) == "dimos/tf"

    for bp in (
        teleop_openarm_mini_leader,
        teleop_openarm_mini_joycon_leader,
    ):
        solid = bp.solidify() if hasattr(bp, "solidify") else bp
        assert BlueprintConfigParser(solid).parse([], environ={}).global_config["domain_id"] == ""

    follower_parsed = BlueprintConfigParser(teleop_openarm_mini_follower.solidify()).parse(
        [
            "--openarmconnection.left-can-port",
            "can0",
            "--openarmconnection.right-can-port",
            "can1",
        ],
        environ={},
    )
    assert follower_parsed.global_config["domain_id"] == ""


_STACK_RUNNER = """
import json
import os
from pathlib import Path
import signal
import sys
import threading

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import global_config
from dimos.core.test_domain_id import _Listener, _ProbeNative, _Talker

label, native_exe, native_out, ready_file = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
stop_event = threading.Event()
signal.signal(signal.SIGTERM, lambda *_: stop_event.set())

bp = autoconnect(
    _Talker.blueprint(label=label),
    _Listener.blueprint(),
    _ProbeNative.blueprint(executable=native_exe, output_file=native_out),
).global_config(n_workers=2, viewer="none")

coordinator = ModuleCoordinator.build(bp, reserve_rpc_name=CoordinatorRPC.NAME)
try:
    coordinator.start_rpc_service()
    talker_pid = coordinator.get_instance("_talker").worker_pid()
    listener_pid = coordinator.get_instance("_listener").worker_pid()
    Path(ready_file).write_text(
        json.dumps(
            {
                "coordinator_pid": os.getpid(),
                "domain_id": global_config.domain_id,
                "talker_pid": talker_pid,
                "listener_pid": listener_pid,
            }
        )
    )
    stop_event.wait()
finally:
    coordinator.stop()
"""

_ATTACH_PROBE = """
import json
import sys
import time

from dimos.core.global_config import global_config
from dimos.porcelain.dimos import Dimos

timeout = float(sys.argv[1])
expected = sys.argv[2] if len(sys.argv) > 2 else None
app = Dimos.connect(timeout=timeout)
try:
    listener = app.get_module("_Listener")
    deadline = time.monotonic() + 5.0
    msgs = []
    while time.monotonic() < deadline:
        msgs = listener.received()
        if (expected is not None and expected in msgs) or (expected is None and msgs):
            break
        time.sleep(0.05)
    print(
        "PROBE_JSON:"
        + json.dumps(
            {
                "domain_id": global_config.domain_id,
                "listener_pid": listener.worker_pid(),
                "messages": msgs,
            }
        ),
        flush=True,
    )
finally:
    app.stop()
"""

_DUPLICATE_STACK_CHECK = """
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.test_domain_id import _Listener

ModuleCoordinator.build(
    autoconnect(_Listener.blueprint()).global_config(n_workers=1, viewer="none"),
    reserve_rpc_name=CoordinatorRPC.NAME,
)
"""


def _parse_probe_json(stdout: str) -> dict[str, Any]:
    for line in reversed(stdout.splitlines()):
        if line.startswith("PROBE_JSON:"):
            return dict(json.loads(line.removeprefix("PROBE_JSON:")))
    raise AssertionError(f"PROBE_JSON marker not found in stdout:\n{stdout}")


@pytest.mark.parametrize("backend", ["zenoh", "lcm"])
def test_real_module_coordinator_workers_and_native_module_isolate_by_worktree(
    tmp_path: Path, backend: str
) -> None:
    """Real ModuleCoordinator + 2 forkserver workers + real NativeModule isolate per worktree."""
    # Ensure distinct LCM ports if running on LCM.
    repo_a, sub_a, worktree_b, outside = _make_git_worktrees(tmp_path)
    domain_a = default_domain_id(repo_a)
    domain_b = default_domain_id(worktree_b)
    assert domain_a != domain_b
    if backend == "lcm" and lcm_port_for_domain(domain_a) == lcm_port_for_domain(domain_b):
        pytest.skip("transient 1-in-5000 LCM port collision for tmp_path")

    probe_exe = _write_native_probe_script(tmp_path / "native_probe.py")
    native_out_a = tmp_path / "native_a.json"
    native_out_b = tmp_path / "native_b.json"

    strip = {"LCM_DEFAULT_URL"} if backend == "lcm" else set()
    base_env = _clean_env(
        {
            "DIMOS_TRANSPORT": backend,
            "PYTHONPATH": os.pathsep.join([str(_REPO_ROOT), os.environ.get("PYTHONPATH", "")]),
        },
        strip=strip,
    )

    with ExitStack() as cleanup:
        stacks: dict[str, dict[str, Any]] = {}
        for label, cwd, native_out in (
            ("from-a", repo_a, native_out_a),
            ("from-b", worktree_b, native_out_b),
        ):
            ready_file = tmp_path / f"ready_{label}.json"
            log_file = tmp_path / f"stack_{label}.log"
            log_handle = cleanup.enter_context(log_file.open("w"))
            proc = subprocess.Popen(
                [
                    sys.executable,
                    "-c",
                    _STACK_RUNNER,
                    label,
                    str(probe_exe),
                    str(native_out),
                    str(ready_file),
                ],
                cwd=cwd,
                env=base_env,
                stdin=subprocess.DEVNULL,
                stdout=log_handle,
                stderr=log_handle,
                text=True,
            )

            def _stop_proc(p: subprocess.Popen[str] = proc) -> None:
                if p.poll() is None:
                    p.terminate()
                    try:
                        p.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        p.kill()
                        p.wait(timeout=5)

            cleanup.callback(_stop_proc)

            def _is_ready(rf: Path = ready_file, p: subprocess.Popen[str] = proc) -> bool:
                return rf.exists() or p.poll() is not None

            wait_until(_is_ready, timeout=30.0)
            assert ready_file.exists(), log_file.read_text()
            info = json.loads(ready_file.read_text())
            # Modules really ran in forkserver worker processes, not in the coordinator process.
            assert info["talker_pid"] != info["coordinator_pid"]
            assert info["listener_pid"] != info["coordinator_pid"]
            stacks[label] = info

        assert stacks["from-a"]["domain_id"] == domain_a
        assert stacks["from-b"]["domain_id"] == domain_b

        # Verify each real NativeModule subprocess received domain-scoped wire config.
        wait_until(lambda: native_out_a.exists() and native_out_b.exists(), timeout=10.0)
        for dom, native_out in ((domain_a, native_out_a), (domain_b, native_out_b)):
            native_info = json.loads(native_out.read_text())
            argv = native_info["argv"]
            chatter_arg = argv[argv.index("--chatter") + 1]
            if backend == "zenoh":
                assert chatter_arg == f"dimos-domains/{dom}/chatter/std_msgs.String"
            else:
                assert chatter_arg == "/chatter#std_msgs.String"
                assert native_info["LCM_DEFAULT_URL"] == lcm_url_for_domain(dom)

        # Dimos.connect() from dimos-a/scripts reaches stack A only, and Listener worker saw only A.
        attach_a = _parse_probe_json(
            subprocess.run(
                [sys.executable, "-c", _ATTACH_PROBE, "8.0"],
                cwd=sub_a,
                env=base_env,
                capture_output=True,
                text=True,
                timeout=30,
                check=True,
            ).stdout
        )
        assert attach_a["domain_id"] == domain_a
        assert attach_a["listener_pid"] == stacks["from-a"]["listener_pid"]
        assert attach_a["messages"] and set(attach_a["messages"]) == {"from-a"}

        # Dimos.connect() from dimos-b reaches stack B only, and Listener worker saw only B.
        attach_b = _parse_probe_json(
            subprocess.run(
                [sys.executable, "-c", _ATTACH_PROBE, "8.0"],
                cwd=worktree_b,
                env=base_env,
                capture_output=True,
                text=True,
                timeout=30,
                check=True,
            ).stdout
        )
        assert attach_b["domain_id"] == domain_b
        assert attach_b["listener_pid"] == stacks["from-b"]["listener_pid"]
        assert attach_b["messages"] and set(attach_b["messages"]) == {"from-b"}

        # From outside with no flags, attach fails.
        attach_out = subprocess.run(
            [sys.executable, "-c", _ATTACH_PROBE, "0.6"],
            cwd=outside,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert attach_out.returncode != 0
        assert "No running DimOS coordinator found" in attach_out.stderr

        # From outside, explicit DIMOS_DOMAIN_ID and ZENOH_DOMAIN each reach stack A.
        for env_key in ("DIMOS_DOMAIN_ID", "ZENOH_DOMAIN"):
            attached = _parse_probe_json(
                subprocess.run(
                    [sys.executable, "-c", _ATTACH_PROBE, "8.0"],
                    cwd=outside,
                    env=base_env | {env_key: domain_a},
                    capture_output=True,
                    text=True,
                    timeout=30,
                    check=True,
                ).stdout
            )
            assert attached["listener_pid"] == stacks["from-a"]["listener_pid"]
            assert set(attached["messages"]) == {"from-a"}

        # CLI `dimos topic send` with --domain-id and --zenoh-domain from outside reaches B only.
        # A short-lived publisher may occasionally race multicast peer scouting on a single shot,
        # so retry send + poll until Listener B observes delivery.
        for flag, payload in (
            ("--domain-id", "outside-flag-b"),
            ("--zenoh-domain", "outside-legacy-b"),
        ):
            delivered = False
            deadline = time.monotonic() + 20.0
            while time.monotonic() < deadline:
                send = subprocess.run(
                    [
                        sys.executable,
                        "-m",
                        "dimos.cli.dimos",
                        flag,
                        domain_b,
                        "topic",
                        "send",
                        "/chatter",
                        f'String("{payload}")',
                    ],
                    cwd=outside,
                    env=base_env,
                    capture_output=True,
                    text=True,
                    timeout=30,
                    check=True,
                )
                assert "Sent to /chatter" in send.stdout
                probe = _parse_probe_json(
                    subprocess.run(
                        [sys.executable, "-c", _ATTACH_PROBE, "8.0", payload],
                        cwd=worktree_b,
                        env=base_env,
                        capture_output=True,
                        text=True,
                        timeout=30,
                        check=True,
                    ).stdout
                )
                if payload in probe["messages"]:
                    delivered = True
                    break
            assert delivered, f"Listener B never received {payload!r}"

        attach_a_after = _parse_probe_json(
            subprocess.run(
                [sys.executable, "-c", _ATTACH_PROBE, "8.0"],
                cwd=sub_a,
                env=base_env,
                capture_output=True,
                text=True,
                timeout=30,
                check=True,
            ).stdout
        )
        assert set(attach_a_after["messages"]) == {"from-a"}

        # A second stack on an occupied domain exits with CoordinatorAlreadyRunningError.
        dup = subprocess.run(
            [sys.executable, "-c", _DUPLICATE_STACK_CHECK],
            cwd=repo_a,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert dup.returncode != 0
        assert "CoordinatorAlreadyRunningError" in dup.stderr
        assert f"domain '{domain_a}'" in dup.stderr


def test_daemons_in_sibling_worktrees_isolate_registry_mcp_and_restart(tmp_path: Path) -> None:
    """Two real `dimos run --daemon` stacks in sibling worktrees isolate status/stop/restart/MCP."""
    repo_a, sub_a, worktree_b, outside = _make_git_worktrees(tmp_path)
    domain_a = default_domain_id(repo_a)
    domain_b = default_domain_id(worktree_b)

    state_dir = tmp_path / "state"
    config_dir = tmp_path / "config"
    # Pop MCPSERVER__PORT so both daemons exercise real default-port binding + fallback.
    base_env = _clean_env(
        {
            "DIMOS_TRANSPORT": "zenoh",
            "XDG_STATE_HOME": str(state_dir),
            "XDG_CONFIG_HOME": str(config_dir),
        },
        strip={"MCPSERVER__PORT"},
    )

    def _run_daemon(cwd: Path, log_path: Path) -> str:
        with log_path.open("w") as log:
            res = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.dimos",
                    "run",
                    "demo-mcp-stress-test",
                    "--daemon",
                    "--viewer",
                    "none",
                    "--n-workers",
                    "1",
                ],
                cwd=cwd,
                env=base_env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        output = log_path.read_text()
        assert res.returncode == 0, output
        return output

    def _cli(args: list[str], *, cwd: Path, check: bool = True) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", *args],
            cwd=cwd,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=check,
        )

    def _worker_pid_via_bus(cwd: Path) -> str:
        res = subprocess.run(
            [
                sys.executable,
                "-c",
                "import json\n"
                "from dimos.porcelain.dimos import Dimos\n"
                "app = Dimos.connect(timeout=10.0)\n"
                "try:\n"
                "    info = app.get_module('StressTestModule').info()\n"
                "    print('PROBE_JSON:' + json.dumps({'info': info}))\n"
                "finally:\n"
                "    app.stop()\n",
            ],
            cwd=cwd,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        return str(_parse_probe_json(res.stdout)["info"])

    try:
        out_a = _run_daemon(repo_a, tmp_path / "daemon_a.log")
        out_b = _run_daemon(worktree_b, tmp_path / "daemon_b.log")
        assert f"Domain:    {domain_a}" in out_a
        assert f"Domain:    {domain_b}" in out_b

        entries = {
            data["domain_id"]: data
            for data in (json.loads(p.read_text()) for p in state_dir.glob("dimos/runs/*.json"))
        }
        assert set(entries) == {domain_a, domain_b}
        entry_a, entry_b = entries[domain_a], entries[domain_b]
        assert entry_a["mcp_url"] and entry_b["mcp_url"]
        assert entry_a["mcp_url"] != entry_b["mcp_url"]

        # Daemon B must have bound a fallback MCP port cleanly without Errno 98 in its log.
        b_log = Path(entry_b["log_dir"]) / "main.jsonl"
        if b_log.exists():
            assert "Errno 98" not in b_log.read_text()

        # `dimos status` binds to the caller's checkout/subdirectory domain.
        status_a = _cli(["status"], cwd=sub_a).stdout
        assert entry_a["run_id"] in status_a and entry_b["run_id"] not in status_a
        status_b = _cli(["status"], cwd=worktree_b).stdout
        assert entry_b["run_id"] in status_b and entry_a["run_id"] not in status_b

        status_out = _cli(["status"], cwd=outside).stdout
        assert "Running in other domains" in status_out
        assert domain_a in status_out and domain_b in status_out

        # `dimos status --all` / `-a` lists every running instance regardless of active domain.
        for cwd, flag in ((sub_a, "--all"), (worktree_b, "-a"), (outside, "--all")):
            all_out = _cli(["status", flag], cwd=cwd).stdout
            for entry in (entry_a, entry_b):
                assert entry["run_id"] in all_out
                assert f"PID:       {entry['pid']}" in all_out
                assert f"Domain:    {entry['domain_id']}" in all_out
                assert f"MCP:       {entry['mcp_url']}" in all_out

        # `dimos mcp call info` in each worktree reaches THAT worktree's StressTestModule worker.
        bus_info_a = _worker_pid_via_bus(sub_a)
        bus_info_b = _worker_pid_via_bus(worktree_b)
        assert bus_info_a != bus_info_b
        assert bus_info_a in _cli(["mcp", "call", "info"], cwd=sub_a).stdout
        assert bus_info_b in _cli(["mcp", "call", "info"], cwd=worktree_b).stdout

        # From outside (no run in its domain), `dimos mcp call` must NOT fall back to A's port 9990.
        mcp_out = _cli(["mcp", "call", "info"], cwd=outside, check=False)
        assert mcp_out.returncode != 0
        assert bus_info_a not in mcp_out.stdout
        assert domain_a in mcp_out.stderr and domain_b in mcp_out.stderr

        # In the second worktree (fallback MCP port), agent harness discovery and `load()` match B.
        harness_check = subprocess.run(
            [
                sys.executable,
                "-c",
                "import json\n"
                "from dimos.agents.harness.runtime.load import _reaches, mcp_server_url\n"
                "from dimos.agents.mcp.spec import McpServerSpec\n"
                "from dimos.porcelain.dimos import Dimos\n"
                "app = Dimos.connect(timeout=10.0)\n"
                "try:\n"
                "    served = app.find_module_by_spec(McpServerSpec).mcp_url()\n"
                "    dialed = mcp_server_url()\n"
                "    result = {'served': served, 'dialed': dialed, 'reaches': _reaches(dialed, served)}\n"
                "    print('PROBE_JSON:' + json.dumps(result))\n"
                "finally:\n"
                "    app.stop()\n",
            ],
            cwd=worktree_b,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        harness_info = _parse_probe_json(harness_check.stdout)
        assert harness_info["dialed"] == entry_b["mcp_url"]
        assert harness_info["served"] == entry_b["mcp_url"]
        assert harness_info["reaches"] is True

        # `dimos stop` from outside without --domain-id refuses to stop A or B.
        stop_out = _cli(["stop"], cwd=outside, check=False)
        assert stop_out.returncode != 0
        assert domain_a in stop_out.stderr and domain_b in stop_out.stderr

        # `dimos --domain-id <domain_a> restart` from outside preserves domain_a (not outside's).
        restart_log = tmp_path / "restart_a.log"
        with restart_log.open("w") as log:
            restarted = subprocess.run(
                [sys.executable, "-m", "dimos.cli.dimos", "--domain-id", domain_a, "restart"],
                cwd=outside,
                env=base_env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        restart_out = restart_log.read_text()
        assert restarted.returncode == 0, restart_out
        assert f"Domain:    {domain_a}" in restart_out

        # Attach and MCP from dimos-a succeed against the restarted stack, while B stayed alive.
        bus_info_a_restarted = _worker_pid_via_bus(repo_a)
        assert bus_info_a_restarted != bus_info_a
        assert bus_info_a_restarted in _cli(["mcp", "call", "info"], cwd=repo_a).stdout
        assert bus_info_b in _cli(["mcp", "call", "info"], cwd=worktree_b).stdout

        # `dimos stop` in dimos-a stops ONLY A; B remains alive and reachable.
        stop_a = _cli(["stop"], cwd=repo_a)
        assert f"Domain:    {domain_b}" in _cli(["status"], cwd=worktree_b).stdout
        assert bus_info_b in _cli(["mcp", "call", "info"], cwd=worktree_b).stdout
        assert entry_b["run_id"] not in stop_a.stdout
        all_after_stop_a = _cli(["status", "--all"], cwd=repo_a).stdout
        assert entry_b["run_id"] in all_after_stop_a
        assert f"Domain:    {domain_a}" not in all_after_stop_a

        # `dimos stop` in dimos-b stops B.
        _cli(["stop"], cwd=worktree_b)
        assert "No running DimOS instance" in _cli(["status"], cwd=worktree_b).stdout
        assert "No running DimOS instance" in _cli(["status", "--all"], cwd=worktree_b).stdout
    finally:
        _sweep_leftover_daemons(state_dir)


def test_root_dotenv_domain_id_applies_from_subdirectory(tmp_path: Path) -> None:
    """A workspace root `.env` pinning DIMOS_DOMAIN_ID is read from subdirectories by CLI and Python."""
    # Use a non-checkout symlinked install so the developer's repo `.env` is never consulted.
    install = tmp_path / "install"
    install.mkdir()
    (install / "dimos").symlink_to(_REPO_ROOT / "dimos")

    envcase = tmp_path / "envcase"
    envcase.mkdir()
    subprocess.run(["git", "init", "-q"], cwd=envcase, check=True)
    (envcase / ".env").write_text("DIMOS_DOMAIN_ID=pinned-in-env-file\n")
    sub = envcase / "sub"
    sub.mkdir()

    # Unrelated parent `.env` outside any git repo must not leak into a non-git child.
    non_git_parent = tmp_path / "non_git"
    non_git_child = non_git_parent / "child"
    non_git_child.mkdir(parents=True)
    (non_git_parent / ".env").write_text("DIMOS_DOMAIN_ID=should-not-leak\n")

    sub_env = _clean_env(
        {
            "PYTHONPATH": str(install),
            "XDG_STATE_HOME": str(tmp_path / "state"),
            "XDG_CONFIG_HOME": str(tmp_path / "config"),
        },
        strip={"PYTEST_VERSION"},
    )

    py_check = (
        "import json\n"
        "from dimos.core.global_config import GlobalConfig\n"
        "from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser\n"
        "from dimos.core.module import Module\n"
        "class M(Module): pass\n"
        "print(json.dumps({\n"
        "    'global_config': GlobalConfig().domain_id,\n"
        "    'parser': BlueprintConfigParser(M.blueprint()).parse([]).global_config['domain_id'],\n"
        "}))\n"
    )

    for cwd in (envcase, sub):
        cli_res = subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", "show-config"],
            cwd=cwd,
            env=sub_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        assert "domain_id: pinned-in-env-file" in cli_res.stdout

        py_res = subprocess.run(
            [sys.executable, "-c", py_check],
            cwd=cwd,
            env=sub_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        assert json.loads(py_res.stdout) == {
            "global_config": "pinned-in-env-file",
            "parser": "pinned-in-env-file",
        }

    # Subdirectory `.env` takes precedence over root `.env`.
    (sub / ".env").write_text("DIMOS_DOMAIN_ID=pinned-in-sub\n")
    cli_sub = subprocess.run(
        [sys.executable, "-m", "dimos.cli.dimos", "show-config"],
        cwd=sub,
        env=sub_env,
        capture_output=True,
        text=True,
        timeout=30,
        check=True,
    )
    assert "domain_id: pinned-in-sub" in cli_sub.stdout

    # Non-git child ignores unrelated parent `.env`.
    non_git_res = subprocess.run(
        [sys.executable, "-c", py_check],
        cwd=non_git_child,
        env=sub_env,
        capture_output=True,
        text=True,
        timeout=30,
        check=True,
    )
    non_git_vals = json.loads(non_git_res.stdout)
    expected_child = default_domain_id(non_git_child)
    assert non_git_vals == {"global_config": expected_child, "parser": expected_child}


def test_rerun_bridge_default_subscription_isolates_domains_on_live_zenoh() -> None:
    """Default RerunBridgeModule receives only its own domain; `all_domains=True` receives all."""
    token = uuid.uuid4().hex[:8]
    domain_a = f"bridge-a-{token}"
    domain_b = f"bridge-b-{token}"

    scoped_msgs: list[str] = []
    all_msgs: list[str] = []
    scoped_got = threading.Event()
    all_got_both = threading.Event()

    def _capture_scoped(msg: String) -> None:
        scoped_msgs.append(msg.data)
        scoped_got.set()

    def _capture_all(msg: String) -> None:
        all_msgs.append(msg.data)
        if {"from-a", "from-b"} <= set(all_msgs):
            all_got_both.set()

    with ExitStack() as cleanup:
        scoped_pubsub = Zenoh()
        scoped_pubsub.start()
        cleanup.callback(scoped_pubsub.stop)

        all_pubsub = Zenoh()
        all_pubsub.start()
        cleanup.callback(all_pubsub.stop)

        scoped_bridge = RerunBridgeModule(
            pubsubs=[],
            g=GlobalConfig(transport="zenoh", domain_id=domain_a),
            visual_override={"world/chatter": _capture_scoped},
        )
        cleanup.callback(scoped_bridge.stop)
        cleanup.callback(scoped_bridge._subscribe(scoped_pubsub))

        all_bridge = RerunBridgeModule(
            pubsubs=[],
            g=GlobalConfig(transport="zenoh", domain_id=domain_a),
            all_domains=True,
            visual_override={"world/chatter": _capture_all},
        )
        cleanup.callback(all_bridge.stop)
        cleanup.callback(all_bridge._subscribe(all_pubsub))

        pub_a = make_transport(
            "/chatter", String, g=GlobalConfig(transport="zenoh", domain_id=domain_a)
        )
        pub_b = make_transport(
            "/chatter", String, g=GlobalConfig(transport="zenoh", domain_id=domain_b)
        )
        cleanup.callback(pub_a.stop)
        cleanup.callback(pub_b.stop)
        pub_a.start()
        pub_b.start()

        # Publish repeatedly until both bridges have observed delivery.
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not (scoped_got.is_set() and all_got_both.is_set()):
            pub_b.broadcast(None, String("from-b"))
            pub_a.broadcast(None, String("from-a"))
            time.sleep(0.05)

        assert scoped_got.is_set()
        assert all_got_both.is_set()
        assert set(scoped_msgs) == {"from-a"}
        assert {"from-a", "from-b"} <= set(all_msgs)


def _gateway_modules() -> tuple[str, list[str]]:
    app = gateway_live.connect_dimos()
    try:
        return global_config.domain_id, [module.class_name for module in app.list_modules()]
    finally:
        app.stop()


def test_desktop_gateway_connects_to_live_run_from_another_directory(tmp_path: Path) -> None:
    """`experimental.gateway.live.connect_dimos()` attaches using the active run's domain_id."""
    repo_a, _sub_a, _worktree_b, outside = _make_git_worktrees(tmp_path)
    domain_a = default_domain_id(repo_a)
    state_dir = tmp_path / "state"
    config_dir = tmp_path / "config"
    base_env = _clean_env(
        {
            "DIMOS_TRANSPORT": "zenoh",
            "XDG_STATE_HOME": str(state_dir),
            "XDG_CONFIG_HOME": str(config_dir),
        },
        strip={"MCPSERVER__PORT"},
    )

    run_log = tmp_path / "gateway_daemon.log"
    try:
        with run_log.open("w") as log:
            res = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.dimos",
                    "run",
                    "demo-mcp-stress-test",
                    "--daemon",
                    "--viewer",
                    "none",
                    "--n-workers",
                    "1",
                ],
                cwd=repo_a,
                env=base_env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        assert res.returncode == 0, run_log.read_text()

        domain, names = run_domain_probe(
            _gateway_modules, cwd=outside, env=base_env | {"DIMOS_TRANSPORT": "lcm"}
        )
        assert domain == domain_a
        assert "StressTestModule" in names
    finally:
        _sweep_leftover_daemons(state_dir)


def test_blueprint_pinning_empty_domain_auto_binds_same_checkout_tools(tmp_path: Path) -> None:
    """Tools in the same checkout auto-bind to a daemon whose blueprint pins ``domain_id=""``."""
    repo_a, sub_a, _worktree_b, outside = _make_git_worktrees(tmp_path)
    state_dir = tmp_path / "state"
    config_dir = tmp_path / "config"

    # Expose `_pinned_empty_domain_bp` via a temporary `dimos.blueprints` entry point.
    ep_root = tmp_path / "ep_site"
    dist_info = ep_root / "test_pinned_pkg-0.1.0.dist-info"
    dist_info.mkdir(parents=True)
    (dist_info / "METADATA").write_text(
        "Metadata-Version: 2.1\nName: test-pinned-pkg\nVersion: 0.1.0\n"
    )
    (dist_info / "entry_points.txt").write_text(
        "[dimos.blueprints]\npinned-empty = dimos.core.test_domain_id:_pinned_empty_domain_bp\n"
    )

    py_path = os.pathsep.join(
        p for p in (str(ep_root), str(_REPO_ROOT), os.environ.get("PYTHONPATH", "")) if p
    )
    base_env = _clean_env(
        {
            "DIMOS_TRANSPORT": "zenoh",
            "XDG_STATE_HOME": str(state_dir),
            "XDG_CONFIG_HOME": str(config_dir),
            "PYTHONPATH": py_path,
        },
        strip={"MCPSERVER__PORT"},
    )

    def _cli(args: list[str], *, cwd: Path, check: bool = True) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", *args],
            cwd=cwd,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=check,
        )

    run_log = tmp_path / "pinned_daemon.log"
    try:
        with run_log.open("w") as log:
            res = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.dimos",
                    "run",
                    "test-pinned-pkg.pinned-empty",
                    "--daemon",
                ],
                cwd=repo_a,
                env=base_env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        assert res.returncode == 0, run_log.read_text()

        # In the same checkout (and its subdir), status, Dimos.connect, topic, and stop work with no flags.
        status_sub = _cli(["status"], cwd=sub_a)
        assert "test-pinned-pkg.pinned-empty" in status_sub.stdout
        assert "Domain:    (default)" in status_sub.stdout

        attach = _parse_probe_json(
            subprocess.run(
                [sys.executable, "-c", _ATTACH_PROBE, "8.0"],
                cwd=sub_a,
                env=base_env,
                capture_output=True,
                text=True,
                timeout=30,
                check=True,
            ).stdout
        )
        assert attach["domain_id"] == ""
        assert "from-pinned" in attach["messages"]

        # Direct CoordinatorRPC.connect() in the same checkout also binds with no flags.
        direct_rpc = subprocess.run(
            [
                sys.executable,
                "-c",
                "from dimos.core.coordination.coordinator_rpc import CoordinatorRPC\n"
                "client = CoordinatorRPC.connect(timeout=8.0)\n"
                "try:\n"
                "    print(client.call('ping'))\n"
                "finally:\n"
                "    client.stop()\n",
            ],
            cwd=sub_a,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        assert "pong" in direct_rpc.stdout

        send = _cli(["topic", "send", "/chatter", 'String("from-same-dir")'], cwd=sub_a)
        assert "Sent to /chatter" in send.stdout
        probe = _parse_probe_json(
            subprocess.run(
                [sys.executable, "-c", _ATTACH_PROBE, "8.0", "from-same-dir"],
                cwd=sub_a,
                env=base_env,
                capture_output=True,
                text=True,
                timeout=30,
                check=True,
            ).stdout
        )
        assert probe["messages"].count("from-same-dir") == 1

        # Outside the checkout, unflagged tools do NOT bind to repo_a's pinned run.
        outside_status = _cli(["status"], cwd=outside)
        assert "Running in other domains" in outside_status.stdout
        outside_stop = _cli(["stop"], cwd=outside, check=False)
        assert outside_stop.returncode != 0
        outside_connect = subprocess.run(
            [sys.executable, "-c", _ATTACH_PROBE, "0.6"],
            cwd=outside,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert outside_connect.returncode != 0

        # Restarting with bare DOMAIN_ID="" alias preserves domain_pinned_by_blueprint=True.
        restart_log = tmp_path / "pinned_restart.log"
        with restart_log.open("w") as log:
            restarted = subprocess.run(
                [sys.executable, "-m", "dimos.cli.dimos", "restart"],
                cwd=repo_a,
                env=base_env | {"DOMAIN_ID": ""},
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        assert restarted.returncode == 0, restart_log.read_text()
        (restarted_entry_file,) = list(state_dir.glob("dimos/runs/*.json"))
        restarted_entry = json.loads(restarted_entry_file.read_text())
        assert restarted_entry["domain_pinned_by_blueprint"] is True
        assert restarted_entry["run_id"] in _cli(["status"], cwd=sub_a).stdout

        # `dimos stop` in repo_a stops the pinned run cleanly with no flags.
        stop_a = _cli(["stop"], cwd=repo_a)
        assert "Stopping" in stop_a.stdout
        assert "No running DimOS instance" in _cli(["status"], cwd=repo_a).stdout
    finally:
        _sweep_leftover_daemons(state_dir)


def test_pinned_blueprint_with_grouped_env_override_is_not_recorded_as_blueprint_pin(
    tmp_path: Path,
) -> None:
    """Passing G__DOMAIN_ID="" explicitly prevents recording a blueprint pin."""
    repo_a, _sub_a, _worktree_b, _outside = _make_git_worktrees(tmp_path)
    state_dir = tmp_path / "state"
    config_dir = tmp_path / "config"

    ep_root = tmp_path / "ep_site"
    dist_info = ep_root / "test_pinned_pkg-0.1.0.dist-info"
    dist_info.mkdir(parents=True)
    (dist_info / "METADATA").write_text(
        "Metadata-Version: 2.1\nName: test-pinned-pkg\nVersion: 0.1.0\n"
    )
    (dist_info / "entry_points.txt").write_text(
        "[dimos.blueprints]\npinned-empty = dimos.core.test_domain_id:_pinned_empty_domain_bp\n"
    )

    py_path = os.pathsep.join(
        p for p in (str(ep_root), str(_REPO_ROOT), os.environ.get("PYTHONPATH", "")) if p
    )
    base_env = _clean_env(
        {
            "DIMOS_TRANSPORT": "zenoh",
            "XDG_STATE_HOME": str(state_dir),
            "XDG_CONFIG_HOME": str(config_dir),
            "PYTHONPATH": py_path,
        },
        strip={"MCPSERVER__PORT", "G__DOMAIN_ID", "G__DIMOS_DOMAIN_ID", "G__ZENOH_DOMAIN"},
    )

    run_log = tmp_path / "grouped_override.log"
    try:
        with run_log.open("w") as log:
            res = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.dimos",
                    "run",
                    "test-pinned-pkg.pinned-empty",
                    "--daemon",
                ],
                cwd=repo_a,
                env=base_env | {"G__DOMAIN_ID": ""},
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        assert res.returncode == 0, run_log.read_text()

        (entry_file,) = list(state_dir.glob("dimos/runs/*.json"))
        entry_data = json.loads(entry_file.read_text())
        assert entry_data["domain_id"] == ""
        assert entry_data["domain_pinned_by_blueprint"] is False

        unflagged = subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", "status"],
            cwd=repo_a,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        assert "Running in other domains" in unflagged.stdout
    finally:
        _sweep_leftover_daemons(state_dir)


@pytest.mark.parametrize("mode", ["env", "flag"])
def test_explicit_empty_domain_env_and_flag_behave_identically_for_ordinary_blueprint(
    tmp_path: Path, mode: str
) -> None:
    """Launching an ordinary blueprint with DIMOS_DOMAIN_ID="" or --domain-id "" behaves the same."""
    repo_a, _sub_a, _worktree_b, _outside = _make_git_worktrees(tmp_path)
    state_dir = tmp_path / "state"
    config_dir = tmp_path / "config"
    base_env = _clean_env(
        {
            "DIMOS_TRANSPORT": "zenoh",
            "XDG_STATE_HOME": str(state_dir),
            "XDG_CONFIG_HOME": str(config_dir),
        },
        strip={"MCPSERVER__PORT"},
    )
    launch_env = base_env | ({"DIMOS_DOMAIN_ID": ""} if mode == "env" else {})
    prefix_flags = ["--domain-id", ""] if mode == "flag" else []

    run_log = tmp_path / f"empty_{mode}.log"
    try:
        with run_log.open("w") as log:
            res = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.dimos",
                    *prefix_flags,
                    "run",
                    "demo-mcp-stress-test",
                    "--daemon",
                    "--viewer",
                    "none",
                    "--n-workers",
                    "1",
                ],
                cwd=repo_a,
                env=launch_env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        assert res.returncode == 0, run_log.read_text()

        (entry_file,) = list(state_dir.glob("dimos/runs/*.json"))
        entry_data = json.loads(entry_file.read_text())
        assert entry_data["domain_id"] == ""
        assert entry_data["domain_pinned_by_blueprint"] is False

        # Neither env nor flag auto-binds to a flag-free `dimos status` in the same checkout.
        unflagged = subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", "status"],
            cwd=repo_a,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        assert "Running in other domains" in unflagged.stdout

        # Explicit `--domain-id ""` targets and stops the run in both modes.
        explicit_status = subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", "--domain-id", "", "status"],
            cwd=repo_a,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        assert entry_data["run_id"] in explicit_status.stdout

        subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", "--domain-id", "", "stop"],
            cwd=repo_a,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
    finally:
        _sweep_leftover_daemons(state_dir)
