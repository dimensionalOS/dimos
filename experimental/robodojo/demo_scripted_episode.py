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

"""One scripted pick episode through the harness stack, end to end, on the fake RoboDojo env.

Builds ``arx-x5-robodojo-harness``'s stack (the RoboDojo robot stack, McpServer, HarnessRuntime
and CellsModule with the robot-use setup) with ``FakeSam3Segmentation`` in place of SAM 3,
drives the fake env over RoboDojo's real websocket protocol as ``deploy.py`` does, and does what
the launcher (``run_harness_episode.py``) and the gateway do around a model: takes the task and
the opening pictures, sends fixed cells to CellsModule's ``python`` skill over MCP
(``python_wait`` while a cell is still running), then ends the episode with TaskDone. No model,
no GPU, no Isaac Sim.

Prints the cells' results, the steps used, the final joints and the episode's status: the
baseline that changes to the stack are compared against. It needs RoboDojo's ``XPolicyLab``
folder (its websocket server and client), from a RoboDojo checkout:

    python experimental/robodojo/demo_scripted_episode.py --robodojo <RoboDojo checkout>
"""

import argparse
import json
from pathlib import Path
import socket
import sys
import tempfile
import threading
import time
from typing import Any

import numpy as np
import requests
from run_harness_episode import Tasks  # type: ignore[import-not-found]  # a script beside this one

from dimos.agents.cells.cells_module import CellsModule
from dimos.agents.harness.runtime.harness_runtime import HarnessRuntime
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.robot_use.client import RobotUseClient, find_robot_use, opening
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.models.segmentation.fake_sam3 import FakeSam3Segmentation
from dimos.porcelain.dimos import Dimos
from dimos.robot.manipulators.arx_x5.blueprints.agentic import robodojo_stack
from dimos.robot.manipulators.arx_x5.blueprints.harness import ROBOT_USE_SETUP
from dimos.simulation.robodojo.observation import WAIT_SENTINEL
from dimos.simulation.robodojo.testing import Box, FakeTaskEnv, RoboDojoKinematics

#: A RoboDojo checkout beside this script, if there is one.
DEFAULT_ROBODOJO = Path(__file__).parent / "reference"

TABLE_Z = 0.765
BLOCK = Box(center=(0.2, 0.1, TABLE_Z + 0.025), size=(0.06, 0.04, 0.05), yaw_deg=20.0)
STEP_LIMIT = 1200

#: Locate the block, then pick it with the right arm, look, and go home.
CELLS = [
    "things = robot.locate('magenta block')\nblock = things[0]\nprint(len(things), block)",
    (
        "robot.gripper('right', 1.0)\n"
        "above = [block.center[0], block.center[1], block.top_z + 0.08]\n"
        "m1 = robot.goto('right', above, jaw=block.yaw_deg + 90)\n"
        "m2 = robot.goto('right', by=[0, 0, -0.05], path='line', jaw=None)\n"
        "g = robot.gripper('right', 0.0)\n"
        "m3 = robot.goto('right', by=[0, 0, 0.08], path='line', jaw=None)\n"
        "print(m1.ok, m2.ok, m3.ok, m2.tip)\n"
        "robot.look('head', marks={'block': block})\n"
        "robot.home()\n"
        "robot.state().steps_left"
    ),
]


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _fake_env(kinematics: RoboDojoKinematics) -> FakeTaskEnv:
    return FakeTaskEnv(
        kinematics, step_lim=STEP_LIMIT, boxes=[BLOCK], instruction="Pick up the block."
    )


def _drive(kinematics: RoboDojoKinematics, port: int) -> tuple[FakeTaskEnv, int]:
    """Run one episode of the fake env against the policy server on ``port``, as deploy.py does."""
    # XPolicyLab is not installed: it is on sys.path only once harness_run has added it.
    from client_server.ws.model_client import WsModelClient

    client = WsModelClient(url=f"ws://127.0.0.1:{port}", evaluation_id="scripted", trial_id="t0")
    env = _fake_env(kinematics)
    client.call(func_name="reset")
    waits = 0
    while not env.is_episode_end():
        client.call(func_name="update_obs", obs=env.get_obs())
        actions = client.call(func_name="get_action")
        while actions == WAIT_SENTINEL:
            waits += 1
            actions = client.call(func_name="get_action")
        if not actions:
            env.ended = True
            break
        for action in actions:
            env.take_action(action)
    client.call(func_name="trial_end", obs={"success": False})
    client.close()
    return env, waits


def _mcp(port: int, tool: str, arguments: dict[str, Any]) -> dict[str, Any]:
    """Call one McpServer tool; its result."""
    reply = requests.post(
        f"http://127.0.0.1:{port}/mcp",
        json={
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": {"name": tool, "arguments": arguments},
        },
        timeout=150,
    ).json()
    if "error" in reply:
        raise RuntimeError(f"{tool}: {reply['error']}")
    result: dict[str, Any] = reply["result"]
    return result


def _cell(port: int, code: str) -> dict[str, Any]:
    """One cell as the gateway's ``python`` tool runs it: ``python``, then ``python_wait`` while
    CellsModule says it is still running; the reply's JSON text."""
    result = _mcp(port, "python", {"code": code})
    while (state := result.get("structuredContent", {}).get("metadata", {}))["state"] == "running":
        result = _mcp(port, "python_wait", {"cell": state["cell"]})
    response: dict[str, Any] = json.loads(result["content"][0]["text"])
    return response


def _wait_for(check: Any, what: str, timeout_s: float = 120.0) -> Any:
    deadline = time.monotonic() + timeout_s
    while (value := check()) is None:
        if time.monotonic() > deadline:
            raise TimeoutError(f"timed out waiting for {what}")
        time.sleep(0.2)
    return value


def _result(env: FakeTaskEnv, waits: int, cells: list[dict[str, Any]], out: Path) -> dict[str, Any]:
    log_dir = next(out.glob("*_fake"))
    events = [json.loads(line) for line in (log_dir / "events.jsonl").read_text().splitlines()]
    status = next((e["status"] for e in events if e["event"] == "agent_finished"), None)
    return {
        "status": status,
        "steps": env.take_action_cnt[0],
        "q": env.q.copy(),
        "grippers": dict(env.grippers),
        "cells": cells,
        "waits": waits,
        "log_dir": log_dir,
    }


def harness_run(kinematics: RoboDojoKinematics, out: Path, robodojo: Path) -> dict[str, Any]:
    """The harness stack, with the scripted cells sent as the gateway sends a model's calls."""
    sys.path[:0] = [str(robodojo / "XPolicyLab"), str(robodojo)]
    port, mcp_port = _free_port(), _free_port()
    # Finds the magenta block the fake env draws.
    segmentation = FakeSam3Segmentation.blueprint(colors={"magenta": (255, 0, 255)}, tolerance=49)
    blueprint = autoconnect(
        robodojo_stack(segmentation),
        McpServer.blueprint(),
        HarnessRuntime.blueprint(),
        CellsModule.blueprint(setup=ROBOT_USE_SETUP),
    ).solidify()
    # By module name, as ``dimos run`` takes them (``--robodojoconnection.port``).
    overrides = {
        "g": {"viewer": "none"},
        "robodojoconnection": {
            "port": port,
            "host": "127.0.0.1",
            "xpolicylab_root": str(robodojo / "XPolicyLab"),
            "log_root": str(out),
            "poll_s": 2.0,
        },
        "mcpserver": {"port": mcp_port},
        "cellsmodule": {"log_dir": str(out / "cells")},
    }
    parsed = BlueprintConfigParser(blueprint).parse(environ={}, overrides=overrides)
    started = time.monotonic()
    coordinator = ModuleCoordinator.build(blueprint, parsed)
    # The cells' sandboxes reach RobotUseModule through the coordinator, as under `dimos run`.
    coordinator.start_rpc_service()
    print(f"built the harness stack in {time.monotonic() - started:.1f} s")
    app = Dimos.connect()
    tasks = Tasks(app)
    try:
        driven: dict[str, Any] = {}
        driver = threading.Thread(
            target=lambda: driven.update(
                zip(("env", "waits"), _drive(kinematics, port), strict=True)
            ),
            daemon=True,
        )
        driver.start()
        task = _wait_for(tasks.latest, "the task")
        card, pictures = opening(RobotUseClient(lambda: find_robot_use(app)), task)
        cells = [_cell(mcp_port, code) for code in CELLS]
        # The launcher's end of an episode: the events, then TaskDone.
        status = "done: picked it"
        robot_use: Any = find_robot_use(app)
        robot_use.event("planner_result", {"status": "done", "summary": "picked it"})
        robot_use.event("agent_finished", {"status": status})
        tasks.done(task.episode, status)
        driver.join(timeout=300)
        result = _result(driven["env"], driven["waits"], cells, out)
        result["opening"] = (card, [label for label, _ in pictures])
        return result
    finally:
        tasks.close()
        app.stop()
        coordinator.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "--robodojo",
        type=Path,
        default=DEFAULT_ROBODOJO,
        help="a RoboDojo checkout (its XPolicyLab folder)",
    )
    args = parser.parse_args()
    if not (args.robodojo / "XPolicyLab").is_dir():
        parser.error(f"no XPolicyLab folder in {args.robodojo}")
    out = Path(tempfile.mkdtemp(prefix="robodojo_scripted_"))
    run = harness_run(RoboDojoKinematics(), out, args.robodojo)
    cells = run["cells"]
    ok = sum("error" not in cell for cell in cells)
    print(f"cells ok: {ok}/{len(CELLS)} (responses: {len(cells)})")
    for index, cell in enumerate(cells, 1):
        cell.get("status", {}).pop("seconds", None)  # wall time differs between runs
        print(f"cell {index}: {json.dumps(cell, sort_keys=True)}")
    card, labels = run["opening"]
    print(f"opening: {card.splitlines()[1]!r} with {labels}")
    print(f"steps used: {run['steps']} of {STEP_LIMIT} (wait answers: {run['waits']})")
    print(f"final joints: {np.round(run['q'], 6).tolist()}")
    print(f"final grippers: {run['grippers']}")
    print(f"episode status: {run['status']}")
    print(f"logs: {run['log_dir']}")


if __name__ == "__main__":
    main()
