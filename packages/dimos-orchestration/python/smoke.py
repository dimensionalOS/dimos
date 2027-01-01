# Copyright 2026-2027 Dimensional Inc.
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

"""Smoke test of an installed dimos-orchestration.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from pathlib import Path

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.orchestration.loader import LoadError, load_and_check
from dimos.orchestration.orchestrator import Orchestrator
from dimos.utils.testing.waiting import wait_until

# Working asks the module for a word, and the word leads to Finished. Every node needs a way
# out, so Finished has one that comes long after this test.
WORKFLOW = """\
root = "Job"

[[activity]]
name = "work"
start = "Worker.work"

[[activity]]
name = "finish"
start = "Worker.finish"

[[node]]
name = "Job"
children = ["Working", "Finished"]
initial = "Working"

[[node]]
name = "Working"
activity = "work"
result = "job.word"

[[node.transition]]
if = "job.word == 'done'"
goto = "Finished"

[[node]]
name = "Finished"
activity = "finish"

[[node.transition]]
after = 3600
goto = "Working"
"""


class Worker(Module):
    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._calls: list[str] = []

    @rpc
    def work(self) -> str:
        self._calls.append("work")
        return "done"

    @rpc
    def finish(self) -> None:
        self._calls.append("finish")

    @rpc
    def calls(self) -> list[str]:
        return list(self._calls)


def problems_of(path: Path) -> tuple[str, ...]:
    try:
        load_and_check(path)
    except LoadError as error:
        return error.problems
    return ()


if __name__ == "__main__":
    broken = Path("broken.toml")
    broken.write_text(
        WORKFLOW.replace('initial = "Working"', 'initial = "Resting"').replace(
            'goto = "Finished"', 'goto = "Nowhere"'
        )
    )
    problems = problems_of(broken)
    print("\n".join(problems))
    for name in ("Job", "Working"):
        assert any(f"`{name}`" in problem for problem in problems), f"no problem of {name}"

    workflow = Path("workflow.toml")
    workflow.write_text(WORKFLOW)
    assert problems_of(workflow) == ()
    coordinator = ModuleCoordinator.build(
        autoconnect(Worker.blueprint(), Orchestrator.blueprint(file=workflow.absolute()))
    )
    try:
        worker = coordinator.get_instance(Worker)
        wait_until(
            lambda: worker.calls() == ["work", "finish"],
            timeout=30,
            message="the workflow did not reach its last node",
        )
    finally:
        coordinator.stop()
