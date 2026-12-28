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

import threading
from typing import Any

import pytest

from dimos.core.coordination.module_coordinator import ModuleDescriptor
from dimos.hosted.protocol import run_coordinator_rpc_name, run_module_rpc_namespace
from dimos.hosted.run_coordinator import HostedRunCoordinator

AOS, GOS, NOS = (run_coordinator_rpc_name("r", host) for host in ("aos", "gos", "nos"))


def address(host: str, key: str) -> str:
    return f"{run_module_rpc_namespace('r', host)}/{key}"


def running(host: str, **classes_by_key: str) -> list[ModuleDescriptor]:
    """What ``host``'s fragment reports for unnamed modules: the class as instance name, the key only in the address."""
    namespace = run_module_rpc_namespace("r", host)
    return [
        ModuleDescriptor(class_name, f"m.{class_name}", [], f"{namespace}/{key}", class_name)
        for key, class_name in classes_by_key.items()
    ]


class FakeRPC:
    """Answers `<fragment>/<method>` from a table; a missing entry times out like a silent fragment."""

    def __init__(self, answers: dict[str, Any]) -> None:
        self.answers = answers
        self.calls: list[tuple[str, Any]] = []

    def call_sync(self, topic: str, args: Any, rpc_timeout: float | None = None) -> tuple[Any, Any]:
        self.calls.append((topic, args))
        if topic.endswith("/list_modules") and args[1].get("with_keys"):
            keys = topic.removesuffix("/list_modules") + "/keys"
            if keys in self.answers:
                # Keys set by the test, for modules whose key isn't the end of their address.
                return [
                    (ModuleDescriptor("M", "m.M", [], address), key)
                    for key, address in self.answers[keys].items()
                ], None
            if topic in self.answers:
                # A launched module's key is the last part of its address.
                return [
                    (module, module.rpc_name.rsplit("/", 1)[-1]) for module in self.answers[topic]
                ], None
        if topic not in self.answers:
            raise TimeoutError(topic)
        return self.answers[topic], None


def test_lists_every_fragments_modules_and_streams_and_skips_a_silent_one() -> None:
    rpc = FakeRPC(
        {
            "runs/r/hosts/aos/coordinator/list_modules": ["controller", "imu"],
            "runs/r/hosts/gos/coordinator/list_modules": ["planner"],
            "runs/r/hosts/gos/coordinator/list_streams": ["odom"],
        }
    )
    coordinator = HostedRunCoordinator(rpc, "r", ["aos", "gos", "nos"])  # type: ignore[arg-type]

    assert coordinator.ping() == "pong"
    assert coordinator.list_modules() == ["controller", "imu", "planner"]
    assert coordinator.list_streams() == ["odom"]


def test_the_listing_with_keys_is_every_answering_boards() -> None:
    rpc = FakeRPC(
        {
            f"{AOS}/list_modules": running("aos", FrontCam="Camera"),
            f"{GOS}/list_modules": running("gos", planner="Planner"),
        }
    )
    coordinator = HostedRunCoordinator(rpc, "r", ["aos", "gos", "nos"])  # type: ignore[arg-type]

    assert [(module.rpc_name, key) for module, key in coordinator.list_modules(with_keys=True)] == [
        (address("aos", "FrontCam"), "FrontCam"),
        (address("gos", "planner"), "planner"),
    ]


def test_a_plain_listing_asks_each_board_plainly() -> None:
    # A board that predates with_keys still answers, so an older client's listing still works.
    rpc = FakeRPC({f"{AOS}/list_modules": running("aos", adder="Adder")})
    coordinator = HostedRunCoordinator(rpc, "r", ["aos"])  # type: ignore[arg-type]

    coordinator.list_modules()
    assert rpc.calls == [(f"{AOS}/list_modules", ([], {}))]


def test_restart_and_unload_go_to_the_fragment_that_runs_the_module() -> None:
    rpc = FakeRPC(
        {
            f"{AOS}/restart_module_by_name": None,
            f"{AOS}/unload_module_by_name": None,
            f"{AOS}/restart_module_by_class_name": None,
            f"{AOS}/list_modules": running("aos", controller="Controller"),
            f"{GOS}/list_modules": running("gos", planner="Planner"),
        }
    )
    coordinator = HostedRunCoordinator(rpc, "r", ["aos", "gos"])  # type: ignore[arg-type]

    new_config = {"rate": 1}
    coordinator.restart_module_by_name("controller", config=new_config)
    coordinator.restart_module_by_class_name("Controller", reload_source=False)
    coordinator.unload_module_by_name("controller")

    assert [call for call in rpc.calls if not call[0].endswith("/list_modules")] == [
        (
            f"{AOS}/restart_module_by_name",
            (["controller"], {"reload_source": True, "config": new_config, "exact": True}),
        ),
        (f"{AOS}/restart_module_by_class_name", (["Controller"], {"reload_source": False})),
        (f"{AOS}/unload_module_by_name", (["controller"], {"exact": True})),
    ]
    with pytest.raises(ValueError, match="not deployed"):
        coordinator.restart_module_by_name("slam")


def test_a_class_command_is_refused_when_the_class_runs_twice_or_not_at_all() -> None:
    rpc = FakeRPC(
        {
            f"{AOS}/list_modules": running("aos", camera_a="Camera"),
            f"{GOS}/list_modules": running("gos", camera_b="Camera"),
        }
    )
    coordinator = HostedRunCoordinator(rpc, "r", ["aos", "gos"])  # type: ignore[arg-type]

    with pytest.raises(ValueError, match="Multiple"):
        coordinator.restart_module_by_class_name("Camera")
    with pytest.raises(ValueError, match="No deployed"):
        coordinator.unload_module_by_class_name("Lidar")
    assert all(topic.endswith("/list_modules") for topic, _ in rpc.calls)


class BarrierRPC(FakeRPC):
    """Holds every call until all fragments are being asked; asking them one at a time never gets past it."""

    def __init__(self, answers: dict[str, Any], fragments: int) -> None:
        super().__init__(answers)
        self.together = threading.Barrier(fragments)

    def call_sync(self, topic: str, args: Any, rpc_timeout: float | None = None) -> tuple[Any, Any]:
        self.together.wait()
        return super().call_sync(topic, args, rpc_timeout)


def test_fragments_are_asked_together_not_one_after_another() -> None:
    rpc = BarrierRPC({f"{GOS}/list_modules": ["planner"]}, fragments=3)
    coordinator = HostedRunCoordinator(rpc, "r", ["aos", "gos", "nos"])  # type: ignore[arg-type]

    assert coordinator.list_modules() == ["planner"]


def test_commands_follow_what_each_board_runs_now_not_the_launch_placement() -> None:
    # AOS no longer runs camera_a (unloaded, a failed restart or a lost reply) but loaded a lidar after launch.
    rpc = FakeRPC(
        {
            f"{AOS}/list_modules": running("aos", lidar="Lidar"),
            f"{AOS}/restart_module_by_name": None,
            f"{GOS}/list_modules": running("gos", camera_b="Camera"),
            f"{GOS}/restart_module_by_class_name": None,
        }
    )
    coordinator = HostedRunCoordinator(rpc, "r", ["aos", "gos"])  # type: ignore[arg-type]

    assert [module.class_name for module in coordinator.list_modules()] == ["Lidar", "Camera"]
    coordinator.restart_module_by_class_name("Camera")
    assert rpc.calls[-1][0] == f"{GOS}/restart_module_by_class_name"
    coordinator.restart_module_by_name("lidar")
    assert rpc.calls[-1][0] == f"{AOS}/restart_module_by_name"
    with pytest.raises(ValueError, match="not deployed"):
        coordinator.unload_module_by_name("camera_a")
    assert not rpc.calls[-1][0].endswith("/unload_module_by_name")


def test_a_module_is_found_by_its_key_or_address_not_its_listed_name() -> None:
    rpc = FakeRPC(
        {
            f"{AOS}/list_modules": running("aos", adder="Adder"),
            f"{AOS}/restart_module_by_name": None,
        }
    )
    coordinator = HostedRunCoordinator(rpc, "r", ["aos"])  # type: ignore[arg-type]

    for name in ("adder", address("aos", "adder")):
        coordinator.restart_module_by_name(name)
        assert rpc.calls[-1] == (
            f"{AOS}/restart_module_by_name",
            (["adder"], {"reload_source": True, "config": None, "exact": True}),
        )
    # The gateway sends the key; a listed name ("Adder", its class) is not looked up again.
    with pytest.raises(ValueError, match="not deployed"):
        coordinator.restart_module_by_name("Adder")


def test_a_key_wins_over_another_modules_address() -> None:
    camera_address = address("gos", "camera")
    rpc = FakeRPC(
        {
            f"{GOS}/keys": {
                "camera": camera_address,
                camera_address: address("gos", "other"),
            },
            f"{GOS}/unload_module_by_name": None,
        }
    )
    coordinator = HostedRunCoordinator(rpc, "r", ["gos"])  # type: ignore[arg-type]

    coordinator.unload_module_by_name(camera_address)
    assert rpc.calls[-1] == (f"{GOS}/unload_module_by_name", ([camera_address], {"exact": True}))


def test_a_retried_unload_of_a_gone_module_is_refused_and_touches_nothing() -> None:
    # A Lidar keyed "Camera" and an unnamed Camera (key "camera", listed as "Camera") on one board.
    keys = {"Camera": address("aos", "Camera"), "camera": address("aos", "camera")}
    rpc = FakeRPC({f"{AOS}/keys": keys, f"{AOS}/unload_module_by_name": None})
    coordinator = HostedRunCoordinator(rpc, "r", ["aos"])  # type: ignore[arg-type]

    coordinator.unload_module_by_name("Camera")
    assert rpc.calls[-1] == (f"{AOS}/unload_module_by_name", (["Camera"], {"exact": True}))
    del keys["Camera"]  # the unload took it; its reply was lost, so the client retries
    with pytest.raises(ValueError, match="not deployed"):
        coordinator.unload_module_by_name("Camera")
    assert rpc.calls[-1][0].endswith("/list_modules")


def test_any_name_is_refused_while_a_board_is_silent() -> None:
    # GOS may run a module of the same name, so the one on AOS is not taken as the only one.
    rpc = FakeRPC({f"{AOS}/list_modules": running("aos", adder="Adder")})
    coordinator = HostedRunCoordinator(rpc, "r", ["aos", "gos"])  # type: ignore[arg-type]

    for name in ("adder", address("aos", "adder")):
        with pytest.raises(TimeoutError, match="gos"):
            coordinator.restart_module_by_name(name)
    assert not any(topic.endswith("/restart_module_by_name") for topic, _ in rpc.calls)


def test_a_class_command_is_refused_while_a_board_is_silent() -> None:
    # GOS never answers: it may run a Camera too, so AOS's is not taken as the only one.
    rpc = FakeRPC({f"{AOS}/list_modules": running("aos", camera_a="Camera")})
    coordinator = HostedRunCoordinator(rpc, "r", ["aos", "gos"])  # type: ignore[arg-type]

    with pytest.raises(TimeoutError, match="gos"):
        coordinator.restart_module_by_class_name("Camera")
    assert all(topic.endswith("/list_modules") for topic, _ in rpc.calls)
