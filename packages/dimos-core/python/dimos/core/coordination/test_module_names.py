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

"""Every path that names a running module, over every kind of name, against the one rule in module_names."""

from collections.abc import Callable
from typing import Any
from unittest import mock

import pytest

from dimos.core.coordination.module_coordinator import ModuleDescriptor
from dimos.core.coordination.module_names import ModuleNames, select, selecting_names
from dimos.hosted.protocol import run_coordinator_rpc_name
from dimos.hosted.run_coordinator import HostedRunCoordinator
from dimos.porcelain.dimos import Dimos
from dimos.porcelain.remote_module_source import RemoteModuleSource

AOS = run_coordinator_rpc_name("r", "aos")
NS = "runs/r/hosts/aos/modules"

# A Lidar named "Camera" (its key), and an unnamed Camera on each of two boards (both listed as "Camera").
LIDAR = ModuleDescriptor("Lidar", "m.Lidar", ["scan"], f"{NS}/Camera", "Camera")
CAMERA = ModuleDescriptor("Camera", "m.Camera", ["snap"], f"{NS}/camera", "Camera")
# The second Camera's RPC marks it apart only so list_rpcs' answer can be traced to one module.
CAMERA_B = ModuleDescriptor(
    "Camera", "m.Camera", ["snap_b"], "runs/r/hosts/gos/modules/camera", "Camera"
)
PLANNER = ModuleDescriptor("Planner", "m.Planner", ["plan"], f"{NS}/planner", "Planner")
TWO_CAMERAS = [(CAMERA, "camera"), (CAMERA_B, "camera"), (PLANNER, "planner")]
# After another client unloaded one: "Camera" is the other's alone again.
ONE_CAMERA = [(CAMERA, "camera"), (PLANNER, "planner")]
WITH_LIDAR = [(LIDAR, "Camera"), (CAMERA, "camera"), (PLANNER, "planner")]

# (what is running, the name asked for, the address it must reach, or None when it must be refused)
CASES = {
    "key": (WITH_LIDAR, "camera", CAMERA.rpc_name),
    "key that is another's listed name": (WITH_LIDAR, "Camera", LIDAR.rpc_name),
    "address": (TWO_CAMERAS, CAMERA_B.rpc_name, CAMERA_B.rpc_name),
    "unique listed name": (TWO_CAMERAS, "Planner", PLANNER.rpc_name),
    "shared listed name": (TWO_CAMERAS, "Camera", None),
    "removed duplicate": (ONE_CAMERA, "Camera", CAMERA.rpc_name),
}


class _Coordinator:
    """A running coordinator over RPC whose modules the test sets, and changes between calls."""

    def __init__(self, running: list[tuple[ModuleDescriptor, str]]) -> None:
        self.running = running
        self.rpc = None

    def call(self, method: str, *args: Any, rpc_timeout: float | None = None, **kwargs: Any) -> Any:
        assert method == "list_modules"
        return list(self.running) if kwargs.get("with_keys") else [d for d, _ in self.running]


@pytest.fixture(autouse=True)
def _no_bus(mocker: Any) -> None:
    # Each source is built by its real constructor; it connects to the test's coordinator, set per source.
    mocker.patch("dimos.porcelain.remote_module_source.adopt_workspace_pinned_domain")


def _remote(running: list[tuple[ModuleDescriptor, str]]) -> RemoteModuleSource:
    with mock.patch(
        "dimos.porcelain.remote_module_source.CoordinatorRPC.connect",
        return_value=_Coordinator(running),
    ):
        return RemoteModuleSource()


def _dimos(running: list[tuple[ModuleDescriptor, str]]) -> Dimos:
    app = Dimos()
    app._source = _remote(running)
    return app


def _by_rule(running: list[tuple[ModuleDescriptor, str]], name: str) -> str:
    names = [ModuleNames(key, d.rpc_name, d.display_name, d.class_name) for d, key in running]
    return running[select(name, names)][0].rpc_name


def _get_module(running: list[tuple[ModuleDescriptor, str]], name: str) -> str:
    return _remote(running).get_module(name).remote_name


def _describe(running: list[tuple[ModuleDescriptor, str]], name: str) -> str:
    info = _dimos(running).describe(name)
    return info.address  # type: ignore[union-attr]


def _list_rpcs(running: list[tuple[ModuleDescriptor, str]], name: str) -> str:
    rpcs = {rpc.name for rpc in _dimos(running).list_rpcs(name)}
    return next(d.rpc_name for d, _ in running if set(d.rpc_names) == rpcs)


def _hosted(running: list[tuple[ModuleDescriptor, str]], name: str) -> str:
    # Restart and unload: keys and addresses only, so a listed name is refused, never resolved.
    class Boards:
        def call_sync(self, topic: str, args: Any, rpc_timeout: float | None = None) -> Any:
            board = topic.removesuffix("/coordinator/list_modules")
            return [(d, key) for d, key in running if d.rpc_name.startswith(f"{board}/")], None

    hosts = sorted({d.rpc_name.split("/")[3] for d, _ in running})
    coordinator = HostedRunCoordinator(Boards(), "r", hosts)  # type: ignore[arg-type]
    fragment, key = coordinator._fragment_of_name(name)
    board = fragment.name.removesuffix("/coordinator")
    return next(d.rpc_name for d, k in running if k == key and d.rpc_name.startswith(f"{board}/"))


PATHS: dict[str, Callable[[list[tuple[ModuleDescriptor, str]], str], str]] = {
    "rule": _by_rule,
    "get_module": _get_module,
    "describe": _describe,
    "list_rpcs": _list_rpcs,
}


@pytest.mark.parametrize("case", CASES)
@pytest.mark.parametrize("path", PATHS)
def test_every_lookup_names_the_same_module(path: str, case: str) -> None:
    running, name, address = CASES[case]
    if address is None:
        with pytest.raises(ValueError, match="Multiple instances of"):
            PATHS[path](running, name)
    else:
        assert PATHS[path](running, name) == address


@pytest.mark.parametrize("case", CASES)
def test_restart_and_unload_take_only_a_key_or_an_address(case: str) -> None:
    running, name, address = CASES[case]
    if case in ("key", "key that is another's listed name", "address"):
        assert _hosted(running, name) == address
    else:
        with pytest.raises(ValueError, match="not deployed"):
            _hosted(running, name)


def test_a_lookup_sees_a_duplicate_removed_since_the_last_one() -> None:
    source = _remote(TWO_CAMERAS)
    with pytest.raises(ValueError, match="Multiple instances of"):
        source.get_module("Camera")
    source._coord.running = ONE_CAMERA  # type: ignore[attr-defined]
    assert source.get_module("Camera").remote_name == CAMERA.rpc_name


def test_discovery_names_each_module_so_streams_and_skills_reach_both_that_share_a_name() -> None:
    # Two modules listed as "Camera": discovery gives each its key, which names only it.
    source = _remote(WITH_LIDAR)
    names = source.list_module_names()
    assert names == ["Camera", "camera", "Planner"]
    assert [source.get_module(name).remote_name for name in names] == [
        LIDAR.rpc_name,
        CAMERA.rpc_name,
        PLANNER.rpc_name,
    ]


def test_selecting_names_keep_a_unique_listed_name() -> None:
    names = [ModuleNames("planner", f"{NS}/planner", "Planner", "Planner")]
    assert selecting_names(names) == ["Planner"]
