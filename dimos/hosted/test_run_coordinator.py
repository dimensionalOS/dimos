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

from types import SimpleNamespace
from typing import Any

import pytest

from dimos.hosted.run_coordinator import HostedRunCoordinator

AOS, GOS, NOS = (f"runs/r/hosts/{host}/coordinator" for host in ("aos", "gos", "nos"))


class FakeRPC:
    """Answers `<fragment>/<method>` from a table; a missing entry times out like a silent fragment."""

    def __init__(self, answers: dict[str, Any]) -> None:
        self.answers = answers
        self.calls: list[tuple[str, Any]] = []

    def call_sync(self, topic: str, args: Any, rpc_timeout: float | None = None) -> tuple[Any, Any]:
        self.calls.append((topic, args))
        if topic not in self.answers:
            raise TimeoutError(topic)
        return self.answers[topic], lambda: None


def test_lists_every_fragments_modules_and_streams_and_skips_a_silent_one() -> None:
    rpc = FakeRPC(
        {
            f"{AOS}/list_modules": ["controller", "imu"],
            f"{GOS}/list_modules": ["planner"],
            f"{GOS}/list_streams": ["odom"],
        }
    )
    coordinator = HostedRunCoordinator(rpc, {"controller": AOS, "planner": GOS, "slam": NOS})  # type: ignore[arg-type]

    assert coordinator.ping() == "pong"
    assert coordinator.list_modules() == ["controller", "imu", "planner"]
    assert coordinator.list_streams() == ["odom"]


def test_restart_and_unload_go_to_the_fragment_that_runs_the_module() -> None:
    rpc = FakeRPC(
        {
            f"{AOS}/restart_module_by_name": None,
            f"{AOS}/unload_module_by_name": None,
            f"{AOS}/list_modules": [SimpleNamespace(class_name="Controller")],
            f"{GOS}/list_modules": [SimpleNamespace(class_name="Planner")],
            f"{AOS}/restart_module_by_class_name": None,
        }
    )
    coordinator = HostedRunCoordinator(rpc, {"controller": AOS, "planner": GOS})  # type: ignore[arg-type]

    new_config = {"rate": 1}
    coordinator.restart_module_by_name("controller", config=new_config)
    coordinator.unload_module_by_name("controller")
    coordinator.restart_module_by_class_name("Controller", reload_source=False)

    forwarded = [call for call in rpc.calls if not call[0].endswith("/list_modules")]
    assert forwarded == [
        (
            f"{AOS}/restart_module_by_name",
            (["controller"], {"reload_source": True, "config": new_config}),
        ),
        (f"{AOS}/unload_module_by_name", (["controller"], {})),
        (f"{AOS}/restart_module_by_class_name", (["Controller"], {"reload_source": False})),
    ]
    with pytest.raises(ValueError, match="not deployed"):
        coordinator.restart_module_by_name("slam")
