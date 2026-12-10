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

"""RoboDojo's simulation benchmark, its two ARX X5 arms driven by dimos.

    dimos evals run dimos.evals.suites.robodojo --agent dimos.evals.agents.dimos_agent --tags stack_bowls

One case per runnable RoboDojo task, ``robodojo_<task>``: the 42 tasks of the five
capability dimensions (generalization, memory, precision, long-horizon, open) and the 12
``_random`` layouts of the generalization tasks. Each case is tagged with its dimension and
its own id.

Every case has the same prompt. The task itself is RoboDojo's own text for the episode
(its instruction, and the official description with its public scoring), which the
environment hands the agent as the ``task`` file; nothing here is written for one task.
RoboDojo runs the task in Isaac Sim and scores it by its own rules (see
dimos.evals.environments.robodojo): the score is RoboDojo's, 1.0 for success and its stage
points below that, and a case passes on success.

``robodojo_tasks.json`` lists the tasks, from RoboDojo's ``scripts/internal/task_inventory.py``,
``task/RoboDojo/tasks/*.py`` and ``task/RoboDojo/config/_task.yml``: name, dimension,
step limit, and the episode count of RoboDojo's own protocol. A case here runs one episode,
the first layout of ``seed`` 0.

RoboDojo's limit is in control steps, 25 for each second the arms move, and its clock
stands still while dimos is idle. The wall-clock limit per case covers the agent (20 min),
those steps run slower than real time, and starting Isaac.
"""

from __future__ import annotations

import json
from pathlib import Path

from dimos.evals.environments.robodojo import RoboDojoEnvironment
from dimos.evals.types import EvalCase, Outcome, Suite
from dimos.simulation.robodojo.protocol import CONTROL_STEP_S

TASKS = Path(__file__).with_name("robodojo_tasks.json")
BLUEPRINT = ["dual-x5-robodojo-sim"]
PROMPT = (
    "Do the task in the `task` file. You control two ARX X5 arms, left and right, each with "
    "a parallel gripper, and a fixed RGB-D camera above the table. Find objects with the "
    "localize module, get grasps for an object's point cloud from the grasp module, and move "
    "the arms and grippers through the manipulation module. The benchmark ends the episode "
    "after a fixed number of control steps, 25 for each second the arms move; the time you "
    "spend thinking does not count. Use only the camera and these modules. Do not read "
    "RoboDojo's files or results, the recordings (memory.db), or any files under data/."
)
AGENT_S = 1200.0
STARTUP_S = 600.0
# Isaac's speed against the wall clock on one L4, with the camera rendered: 4.07 measured
# on stack_bowls (6.1 control steps a second).
SIM_SLOWDOWN = 4.0


def robodojo_score(outcome: Outcome) -> float:
    """RoboDojo's score for the episode: 1.0 for success, its stage points below that."""
    results = outcome.artifacts["robodojo_results"]
    if not results.is_file():
        # Not a 0: RoboDojo never scored the episode, so the case is an error.
        raise FileNotFoundError(f"RoboDojo wrote no results for this episode ({results})")
    details = json.loads(results.read_text()).get("details") or {}
    records = list(details.values()) if isinstance(details, dict) else list(details)
    if not records:
        return 0.0
    record = records[-1]
    return 1.0 if record.get("success") else min(1.0, max(0.0, float(record.get("score") or 0.0)))


def case_id(task: str) -> str:
    """``play_Xylophone`` -> ``robodojo_play_xylophone``."""
    return f"robodojo_{task.lower()}"


def _case(task: dict[str, object]) -> EvalCase:
    name = str(task["task"])
    steps = int(task["step_limit"])  # type: ignore[call-overload]
    tags = {"robodojo", "dual_x5", "manipulation", case_id(name), str(task["dimension"])}
    if task["random_layout"]:
        tags.add("random_layout")
    return EvalCase(
        id=case_id(name),
        inputs=PROMPT,
        environment=RoboDojoEnvironment(blueprint=BLUEPRINT, task=name),
        grade=robodojo_score,
        timeout_s=AGENT_S + SIM_SLOWDOWN * steps * CONTROL_STEP_S + STARTUP_S,
        # Its own id too, so --tags can pick out one case.
        tags=frozenset(tags),
    )


SUITE: Suite = [_case(task) for task in json.loads(TASKS.read_text())]
