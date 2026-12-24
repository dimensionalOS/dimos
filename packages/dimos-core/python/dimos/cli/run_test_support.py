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


"""Stand-ins for the tests that drive `dimos run`, in core and in the packages above it.

The root conftest.py loads this file as a pytest plugin, so its fixtures are there for
every test.
"""

from collections.abc import Callable, Iterator
from pathlib import Path
import subprocess
import sys
from typing import Any

import pytest

import dimos.cli.commands.lifecycle as lifecycle
import dimos.core.coordination.module_coordinator as module_coordinator
import dimos.core.coordination.process_lifecycle as process_lifecycle
import dimos.core.daemon as core_daemon
from dimos.core.global_config import global_config
from dimos.core.module import Module, ModuleConfig
import dimos.core.run_registry as run_registry
import dimos.robot.get_all_blueprints as get_all_blueprints
import dimos.utils.cache as cache_utils
import dimos.utils.logging_config as logging_config

# Importing the CLI must load none of these.
CLI_MUST_NOT_IMPORT = (
    "torch",
    "open3d",
    "cv2",
    "jax",
    "numba",
    "socketio",
    "mujoco",
    "onnxruntime",
    "rerun",
    "rclpy",
    "cyclonedds",
)


def leaked_modules(
    import_statement: str, names: tuple[str, ...], env: dict[str, str] | None = None
) -> list[str]:
    """Run the import in a fresh interpreter and return which of the names it loaded."""
    code = (
        f"import sys\n{import_statement}\n"
        f"print(' '.join(module_name for module_name in {names!r} if module_name in sys.modules))"
    )
    result = subprocess.run(
        [sys.executable, "-c", code], capture_output=True, text=True, timeout=120, env=env
    )
    assert result.returncode == 0, result.stderr
    return result.stdout.split()


class RunConfigA(ModuleConfig):
    map_file: str | None = None
    entity_prefix: str = "world"
    daemon: str = "module-default"


class RunModuleA(Module):
    config: RunConfigA


class RunConfigB(ModuleConfig):
    map_file: str | None = None
    lookahead: float = 1.0


class RunModuleB(Module):
    config: RunConfigB


@pytest.fixture
def isolated_cache_locks(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(cache_utils, "_CACHE_LOCK_DIR", tmp_path / "cache-users")
    monkeypatch.setattr(cache_utils, "_CACHE_GATE_PATH", tmp_path / "cache-clean.lock")


@pytest.fixture
def stubbed_run(
    isolated_cache_locks: None,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> Iterator[dict[str, Any]]:
    """Drive `dimos run` through parsing without starting processes."""
    recorded: dict[str, Any] = {}
    original_global_config = global_config.model_dump()

    class FakeCoordinator:
        n_modules = 1
        shutdown_requested = False
        transports: dict[tuple[str, type], Any] = {}

        @classmethod
        def build(
            cls,
            blueprint: Any,
            parsed_config: Any = None,
            *,
            reserve_rpc_name: str | None = None,
            check_startup: Callable[[], None] | None = None,
            module_rpc_namespace: str | None = None,
            remote_module_refs: Any = None,
        ) -> "FakeCoordinator":
            recorded["blueprint"] = blueprint
            recorded["parsed_config"] = parsed_config
            return cls()

        def health_check(self) -> bool:
            return True

        def start_rpc_service(self, *, name: str | None = None) -> None:
            return None

        def stop(self) -> None:
            return None

        def suppress_console(self) -> None:
            return None

        def loop(self) -> None:
            return None

    class FakeEntry:
        def __init__(self, **fields: Any) -> None:
            recorded["entry"] = fields
            self.run_id = fields["run_id"]
            self.log_dir = fields["log_dir"]
            self.pid = fields["pid"]

        def save(self) -> None:
            return None

        def remove(self) -> None:
            return None

    blueprints = {
        "alpha": RunModuleA.blueprint(),
        "beta": RunModuleB.blueprint(),
    }
    modules = {
        "runmodulea": RunModuleA.blueprint(),
        "runmoduleb": RunModuleB.blueprint(),
    }

    global_config.update(local_relay=False, relay_url=None)
    monkeypatch.setattr(module_coordinator, "ModuleCoordinator", FakeCoordinator)
    monkeypatch.setattr(run_registry, "RunEntry", FakeEntry)
    monkeypatch.setattr(run_registry, "cleanup_stale", lambda: 0)
    monkeypatch.setattr(run_registry, "generate_run_id", lambda name: f"test-{name}")
    monkeypatch.setattr(process_lifecycle, "spawn_watchdog", lambda *args, **kwargs: None)
    monkeypatch.setattr(core_daemon, "install_signal_handlers", lambda *args, **kwargs: set())
    monkeypatch.setattr(lifecycle, "LOG_DIR", tmp_path / "logs")
    monkeypatch.setattr(logging_config, "set_run_log_dir", lambda path: None)
    monkeypatch.setattr(get_all_blueprints, "get_by_name_or_exit", blueprints.__getitem__)
    monkeypatch.setattr(
        get_all_blueprints,
        "get_module_by_name_or_exit",
        lambda name: modules[name.lower()],
    )
    monkeypatch.setenv("DIMOS_RUN_ID", "")

    try:
        yield recorded
    finally:
        global_config.update(**original_global_config)
