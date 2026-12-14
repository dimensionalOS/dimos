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

"""The robot-use ``robot`` against a fake RobotUseModule: no simulator, no model, no harness."""

from collections.abc import Callable, Iterator
import json
import threading
import time
from typing import Any, cast

import cv2
import numpy as np
import pytest

from dimos.agents.cells.cells_module import CellsModule
from dimos.agents.cells.sandbox import Session, run_cell
from dimos.agents.harness.runtime.constants import CONVERSATION_META
from dimos.agents.harness.runtime.harness_runtime import HarnessRuntime
from dimos.agents.harness.runtime.load import mcp_server_blueprint
from dimos.agents.robot_use import geometry, types as api
from dimos.agents.robot_use.client import (
    RobotProxy,
    RobotUseClient,
    RobotUseSpec,
    cell_setup,
    opening,
    robot_error,
    task_card,
)
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module
from dimos.core.rpc_client import RpcCall
from dimos.msgs.agent_msgs.RobotTask import RobotTask
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.perception.camera_view import CameraView
from dimos.porcelain.module_handle import ModuleHandle
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.protocol.rpc.spec import RPCSpec

SETUP = "dimos.agents.robot_use.client:cell_setup"


class FakeRobot:
    """RobotUseModule's robot API: ``wait`` sleeps, ``look`` queues a picture per camera."""

    def __init__(self, description: str = "") -> None:
        self.step = 0
        self.about = description
        self.calls: list[str] = []
        self.queued: list[tuple[str, np.ndarray]] = []
        self.lock = threading.Lock()

    def _called(self, name: str) -> None:
        with self.lock:
            self.calls.append(name)

    def look(self, cams: Any = "all", **_: Any) -> int:
        self._called("look")
        names = ["head", "left_wrist", "right_wrist"] if cams == "all" else [cams]
        for cam in names:
            image = np.zeros((48, 64, 3), dtype=np.uint8)
            image[..., 0] = 200
            with self.lock:
                self.queued.append((f"snapshot {len(self.queued)} {cam}", image))
        return len(names)

    def wait(self, seconds: float) -> int:
        self._called("wait")
        time.sleep(float(seconds))
        self.step += int(float(seconds) * 25)
        return self.step

    def state(self) -> api.Grip:
        self._called("state")
        return api.Grip(arm="left", width=0.4, holding=True, steps=3)

    def check(self, *args: Any, **kwargs: Any) -> dict[str, Any]:
        self._called("check")
        return {"args": list(args), "kwargs": kwargs}

    def goto(self, *args: Any, **kwargs: Any) -> api.Move:
        self._called("goto")
        raise api.NotExecuted("unreachable", {"nearest": [0.1, 0.2, 0.3]})

    def gripper(self, *args: Any, **kwargs: Any) -> api.Grip:
        self._called("gripper")
        raise api.Blocked("the jaw hit something")

    def pictures(self) -> list[tuple[str, Any]]:
        with self.lock:
            taken, self.queued = self.queued, []
        return taken

    def status(self) -> dict[str, Any]:
        return {"step": self.step, "steps_left": 1000 - self.step, "over": False}

    def description(self) -> str:
        return self.about


class RobotUseModule(Module):
    """A stand-in for the real RobotUseModule (``cell_setup`` finds it by its RPCs)."""

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._robot = FakeRobot()

    @rpc
    def look(self, cams: Any = "all", **kwargs: Any) -> int:
        return self._robot.look(cams, **kwargs)

    @rpc
    def wait(self, seconds: float) -> int:
        return self._robot.wait(seconds)

    @rpc
    def state(self) -> api.Grip:
        return self._robot.state()

    @rpc
    def check(self, *args: Any, **kwargs: Any) -> dict[str, Any]:
        return self._robot.check(*args, **kwargs)

    @rpc
    def goto(self, *args: Any, **kwargs: Any) -> api.Move:
        return self._robot.goto(*args, **kwargs)

    @rpc
    def gripper(self, *args: Any, **kwargs: Any) -> api.Grip:
        return self._robot.gripper(*args, **kwargs)

    @rpc
    def pictures(self) -> list[tuple[str, Any]]:
        return self._robot.pictures()

    @rpc
    def status(self) -> dict[str, Any]:
        return self._robot.status()

    @rpc
    def description(self) -> str:
        return self._robot.description()


def serve_robot_use() -> None:
    """The harness test's DimOS system (``dimos/agents/harness/robot_use/robot_use.test.ts``):
    the fake RobotUseModule, McpServer (MCPSERVER__* settings), HarnessRuntime and CellsModule
    with the robot-use setup, until SIGINT."""
    ModuleCoordinator.build(
        autoconnect(
            RobotUseModule.blueprint(),
            mcp_server_blueprint(),
            HarnessRuntime.blueprint(),
            CellsModule.blueprint(setup=SETUP, poll_s=2.0),
        ).solidify()
    ).loop()


class _Rpc:
    """An RPC client that runs calls on ``robot`` and records each call's timeout."""

    def __init__(self, robot: Any) -> None:
        self.robot = robot
        self.timeouts: dict[str, float | None] = {}

    def call_sync(
        self, name: str, arguments: tuple[Any, Any], rpc_timeout: float | None = None
    ) -> tuple[Any, Callable[[], None]]:
        self.timeouts[name] = rpc_timeout
        args, kwargs = arguments
        method = name.split("/", 1)[1]
        return getattr(self.robot, method)(*args, **kwargs), lambda: None


class _Handle:
    """A module proxy as the client sees one: each method an ``RpcCall`` over ``_Rpc``."""

    def __init__(self, robot: Any) -> None:
        self.remote_name = "RobotUseModule"
        self.rpc = _Rpc(robot)

    def __getattr__(self, name: str) -> RpcCall:
        return RpcCall(None, cast("RPCSpec", self.rpc), name, self.remote_name, [])


def test_client_returns_values_and_raises_robot_errors() -> None:
    handle = _Handle(FakeRobot())
    client = RobotUseClient(lambda: cast("ModuleHandle", handle), call_timeout_s=33.0)
    grip = client.call("state")
    assert isinstance(grip, api.Grip) and grip.holding
    with pytest.raises(api.NotExecuted, match="unreachable") as refused:
        client.call("goto", "left", [0, 0, 1])
    assert refused.value.details == {"nearest": [0.1, 0.2, 0.3]}
    with pytest.raises(api.Blocked):
        client.call("gripper", "left", 0.5)
    assert client.status()["steps_left"] == 1000
    # Robot calls wait as long as a move may take; the others the RPC client's default.
    assert handle.rpc.timeouts["RobotUseModule/goto"] == 33.0
    assert handle.rpc.timeouts["RobotUseModule/state"] == 33.0
    assert handle.rpc.timeouts["RobotUseModule/status"] is None


def test_remote_robot_errors_are_rebuilt_with_their_details() -> None:
    error = RemoteError(
        "NotExecuted", api.__name__, ("unreachable", {"nearest": [1, 2, 3]}), "traceback"
    )
    rebuilt = robot_error("goto", error)
    assert type(rebuilt) is api.NotExecuted
    assert str(rebuilt) == "unreachable" and rebuilt.details == {"nearest": [1, 2, 3]}
    other = robot_error("goto", RemoteError("KeyError", "elsewhere", ("x",), "traceback"))
    assert type(other) is api.RobotError and str(other) == "robot.goto failed: x"
    assert str(robot_error("goto", TypeError("bad xyz"))) == "robot.goto: bad xyz"


def test_a_failed_rpc_is_a_robot_error_and_the_module_is_found_again() -> None:
    found: list[int] = []

    class Broken:
        def wait(self, *args: Any) -> Any:
            raise TimeoutError("RPC call timed out")

    def resolve() -> Any:
        found.append(1)
        return _Handle(Broken())

    client = RobotUseClient(resolve)
    for _ in range(2):
        with pytest.raises(api.RobotError, match="robot.wait failed"):
            client.call("wait", 1.0)
    assert len(found) == 2


def _session(robot: FakeRobot) -> Session:
    session = Session(conversation=5)

    class App:
        def find_module_by_spec(self, spec: Any) -> _Handle:
            assert spec is RobotUseSpec
            return _Handle(robot)

        def stop(self) -> None:
            pass

    session._app = App()  # type: ignore[assignment]
    cell_setup(session)
    return session


def test_cell_setup_gives_the_robot_and_shows_its_pictures() -> None:
    robot = FakeRobot()
    session = _session(robot)
    namespace = session.namespace
    run_cell(
        "try:\n    robot.goto('left', [0, 0, 1])\nexcept NotExecuted as e:\n    refused = e.details\n"
        "robot.look('head')\nanswer = robot.check(1, k=np.float64(2.0))",
        namespace,
    )
    assert namespace["refused"] == {"nearest": [0.1, 0.2, 0.3]}
    assert namespace["answer"] == {"args": [1], "kwargs": {"k": 2.0}}
    assert {"np", "math", "cv2", "Blocked", "RobotError"} <= set(namespace)
    pictures, status = session.end_cell()
    assert [label for label, _ in pictures] == ["snapshot 0 head"]
    assert status == {"step": 0, "steps_left": 1000}
    with pytest.raises(AttributeError, match="robot has no 'fly'"):
        run_cell("robot.fly()", namespace)


def test_after_cell_reports_an_unreachable_robot() -> None:
    session = Session(conversation=None)

    class App:
        def find_module_by_spec(self, spec: Any) -> Any:
            raise LookupError("no RobotUseModule")

    session._app = App()  # type: ignore[assignment]
    cell_setup(session)
    assert session.end_cell() == ([], {"robot": "LookupError: no RobotUseModule"})


def test_opening_is_the_task_card_and_all_cameras() -> None:
    robot = FakeRobot()
    robot.step = 12
    task = RobotTask(
        instruction=" Pick up the block. ", detailed_instruction="Gently.", step_limit=900
    )
    card, pictures = opening(RobotUseClient(lambda: cast("ModuleHandle", _Handle(robot))), task)
    assert card == task_card(task, 12)
    assert card.startswith("# Task\nPick up the block.\n\nGently.\n\nStep limit: 900 steps")
    assert "used so far: 12." in card
    assert [label for label, _ in pictures] == [
        "snapshot 0 head",
        "snapshot 1 left_wrist",
        "snapshot 2 right_wrist",
    ]
    decoded = cv2.imdecode(np.frombuffer(pictures[0][1], np.uint8), cv2.IMREAD_COLOR)
    assert decoded is not None
    assert decoded.shape == (48, 64, 3) and decoded[0, 0, 2] > 150


def test_the_opening_starts_with_the_robots_description() -> None:
    robot = FakeRobot(description="Two arms, `left` and `right`.\n")
    task = RobotTask(instruction="Wave.", step_limit=100)

    card, _ = opening(RobotUseClient(lambda: cast("ModuleHandle", _Handle(robot))), task)

    assert card == "# This robot\nTwo arms, `left` and `right`.\n\n" + task_card(task, 0)


_HEAD = CameraView(
    CameraInfo.from_intrinsics(288.1325, 288.1325, 320, 240, 640, 480, "head_camera_optical"),
    np.array(
        [[1.0, 0.0, 0.0, 0.0], [0.0, -0.866, -0.5, -0.41], [0.0, 0.5, -0.866, 1.308], [0, 0, 0, 1]]
    ),
    "cam_head",
)


class _GeometryClient:
    """Serves camera models and records which robot calls reach the module."""

    def __init__(self) -> None:
        self.calls: list[str] = []

    def call(self, name: str, *args: Any, **kwargs: Any) -> Any:
        self.calls.append(name)
        if name == "camera_models":
            data = geometry.camera_data(_HEAD)
            return {
                "table_z": 0.765,
                "snapshot": {"cam_head": data},
                "latest": {"cam_head": data},
                "aliases": {"head": "cam_head", "cam_head": "cam_head"},
                "overview": "cam_head",
            }
        return "moved"


def test_pixel_geometry_runs_in_the_cell_on_fetched_camera_models() -> None:
    client = _GeometryClient()
    namespace: dict[str, Any] = {
        "robot": RobotProxy(client, ["to_world", "to_pixel", "goto"]),  # type: ignore[arg-type]
        "np": np,
    }
    spot = geometry.to_world(_HEAD, [300, 260], 0.765)
    run_cell(
        "spot = robot.to_world('head', [300, 260])\n"
        "uvs = [robot.to_pixel([0.05 * i, 0.1, 0.8]) for i in range(20)]\n"
        "robot.goto('left', [0, 0, 1])\n"
        "robot.to_pixel([0.0, 0.1, 0.8])",
        namespace,
    )
    assert namespace["spot"].xyz == spot.xyz  # type: ignore[union-attr]
    assert namespace["uvs"][3] == geometry.to_pixel(_HEAD, [0.15, 0.1, 0.8])
    # One fetch serves every point; a robot call (which may move the robot) refetches.
    assert client.calls == ["camera_models", "goto", "camera_models"]
    with pytest.raises(api.RobotError, match="unknown camera 'nose'"):
        run_cell("robot.to_pixel([0, 0, 1], cam='nose')", namespace)


@pytest.fixture
def stack() -> Iterator[None]:
    coordinator = ModuleCoordinator(g=GlobalConfig(n_workers=0, viewer="none"))
    coordinator.start()
    try:
        coordinator.deploy(RobotUseModule)
        coordinator.start_rpc_service()
        yield
    finally:
        coordinator.stop()


@pytest.mark.usefixtures("stack")
def test_a_cell_drives_the_module_over_rpc() -> None:
    cells = CellsModule(setup=SETUP, poll_s=30.0)
    try:
        context: dict[str, Any] = {"_mcp_context": {"meta": {CONVERSATION_META: 4}}}
        code = (
            "n = robot.wait(0.2)\nrobot.look('head')\nprint('waited', n)\n"
            "print(robot.state().holding)\n"
            "try:\n    robot.goto('left', [0, 0, 1])\n"
            "except NotExecuted as e:\n    print(type(e).__name__, e, e.details)"
        )
        reply = cells.python(code=code, **context)
    finally:
        cells.stop()
    response = json.loads(reply.message)
    assert response.get("error") is None, response
    # A result dataclass and a robot error with its details both cross the real RPC.
    assert response["output"] == (
        "waited 5\nTrue\nNotExecuted unreachable {'nearest': [0.1, 0.2, 0.3]}\n"
    )
    assert response["pictures"] == ["snapshot 0 head"]
    assert response["status"]["step"] == 5 and response["status"]["steps_left"] == 995
    assert [item["type"] for item in reply.agent_encode()] == ["text", "image_url"]
