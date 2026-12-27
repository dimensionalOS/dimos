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
from dimos.hosted.run_coordinator import HostedRunCoordinator

AOS, GOS, NOS = (f"runs/r/hosts/{host}/coordinator" for host in ("aos", "gos", "nos"))


CAMERAS = {"camera_a": "Camera", "camera_b": "Camera"}


def running(*class_names: str) -> list[ModuleDescriptor]:
    return [ModuleDescriptor(name, f"m.{name}", []) for name in class_names]


class FakeRPC:
    """Answers `<fragment>/<method>` from a table; a missing entry times out like a silent fragment."""

    def __init__(self, answers: dict[str, Any]) -> None:
        self.answers = answers
        self.calls: list[tuple[str, Any]] = []

    def call_sync(self, topic: str, args: Any, rpc_timeout: float | None = None) -> tuple[Any, Any]:
        self.calls.append((topic, args))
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
    coordinator = HostedRunCoordinator(rpc, {"controller": AOS, "planner": GOS, "slam": NOS}, {})  # type: ignore[arg-type]

    assert coordinator.ping() == "pong"
    assert coordinator.list_modules() == ["controller", "imu", "planner"]
    assert coordinator.list_streams() == ["odom"]


def test_restart_and_unload_go_to_the_fragment_that_runs_the_module() -> None:
    rpc = FakeRPC(
        {
            f"{AOS}/restart_module_by_name": None,
            f"{AOS}/unload_module_by_name": None,
            f"{AOS}/restart_module_by_class_name": None,
            f"{AOS}/list_modules": running("Controller"),
            f"{GOS}/list_modules": running("Planner"),
        }
    )
    coordinator = HostedRunCoordinator(rpc, {"controller": AOS, "planner": GOS}, {})  # type: ignore[arg-type]

    new_config = {"rate": 1}
    coordinator.restart_module_by_name("controller", config=new_config)
    coordinator.restart_module_by_class_name("Controller", reload_source=False)
    coordinator.unload_module_by_name("controller")

    assert [call for call in rpc.calls if not call[0].endswith("/list_modules")] == [
        (
            f"{AOS}/restart_module_by_name",
            (["controller"], {"reload_source": True, "config": new_config}),
        ),
        (f"{AOS}/restart_module_by_class_name", (["Controller"], {"reload_source": False})),
        (f"{AOS}/unload_module_by_name", (["controller"], {})),
    ]
    with pytest.raises(ValueError, match="not deployed"):
        coordinator.restart_module_by_name("slam")


def test_a_class_command_is_refused_when_the_class_runs_twice_or_not_at_all() -> None:
    rpc = FakeRPC(
        {f"{AOS}/list_modules": running("Camera"), f"{GOS}/list_modules": running("Camera")}
    )
    coordinator = HostedRunCoordinator(rpc, {"camera_a": AOS, "camera_b": GOS}, CAMERAS)  # type: ignore[arg-type]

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
    coordinator = HostedRunCoordinator(rpc, {"controller": AOS, "planner": GOS, "slam": NOS}, {})  # type: ignore[arg-type]

    assert coordinator.list_modules() == ["planner"]


def test_a_class_command_finds_the_one_still_running_when_its_twin_is_gone() -> None:
    # camera_a's board no longer runs it (a failed restart, or an unload whose reply was lost).
    rpc = FakeRPC(
        {
            f"{AOS}/unload_module_by_name": None,
            f"{AOS}/list_modules": running(),
            f"{GOS}/list_modules": running("Camera"),
            f"{GOS}/restart_module_by_class_name": None,
        }
    )
    coordinator = HostedRunCoordinator(rpc, {"camera_a": AOS, "camera_b": GOS}, CAMERAS)  # type: ignore[arg-type]

    coordinator.restart_module_by_class_name("Camera")
    assert rpc.calls[-1][0] == f"{GOS}/restart_module_by_class_name"

    coordinator.unload_module_by_name("camera_a")
    with pytest.raises(ValueError, match="not deployed"):
        coordinator.restart_module_by_name("camera_a")


def test_a_class_unload_refuses_the_unloaded_name_without_asking_its_board() -> None:
    rpc = FakeRPC(
        {
            f"{AOS}/list_modules": running("Camera"),
            f"{GOS}/list_modules": running(),
            f"{AOS}/unload_module_by_class_name": None,
        }
    )
    coordinator = HostedRunCoordinator(rpc, {"camera_a": AOS, "camera_b": GOS}, CAMERAS)  # type: ignore[arg-type]

    coordinator.unload_module_by_class_name("Camera")
    asked = len(rpc.calls)

    with pytest.raises(ValueError, match="not deployed"):
        coordinator.restart_module_by_name("camera_a")
    assert len(rpc.calls) == asked


def test_a_class_command_is_refused_while_a_board_is_silent() -> None:
    # GOS never answers: it may run a Camera too, so AOS's is not taken as the only one.
    rpc = FakeRPC({f"{AOS}/list_modules": running("Camera")})
    coordinator = HostedRunCoordinator(rpc, {"camera_a": AOS, "camera_b": GOS}, CAMERAS)  # type: ignore[arg-type]

    with pytest.raises(TimeoutError, match="gos"):
        coordinator.restart_module_by_class_name("Camera")
    assert not any(topic.endswith("/restart_module_by_class_name") for topic, _ in rpc.calls)
