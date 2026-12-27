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

"""Emergency-stop a real `dimos run`, kill the coordinator's worker and restart the coordinator."""

import os
from pathlib import Path
import signal

from dimos.control.coordinator import ESTOP_FILE_PREFIX, ESTOP_KEPT
from dimos.core.coordination.worker_watcher import WORKER_DIED
from dimos.core.run_state import RunState, WorkerState
from dimos.utils.testing.daemon_run import daemon_run
from dimos.utils.testing.waiting import wait_until

# The clients of the run are subprocesses, because zenoh must not be opened in the pytest process.
# Each takes the file that has the time of the last command the base accepted before the stop.
_STOP = """
from pathlib import Path
import sys

from dimos.porcelain.dimos import Dimos
from dimos.utils.testing.waiting import wait_until

app = Dimos.connect(timeout=30)
try:
    base = app.base
    wait_until(lambda: base.status().last_command_time is not None, timeout=30)
    assert app.ControlCoordinator.set_estop(True)
    wait_until(lambda: base.status().deadman_fired, timeout=30)
    Path(sys.argv[1]).write_text(repr(base.status().last_command_time))
finally:
    app.stop()
"""

_CHECK_STOPPED_THEN_CLEAR = """
from pathlib import Path
import sys

from dimos.porcelain.dimos import Dimos
from dimos.utils.testing.waiting import wait_until

app = Dimos.connect(timeout=30)
try:
    coordinator, base = app.ControlCoordinator, app.base
    # The coordinator sends its joint states once the base has reported to it. From then
    # on a coordinator that is not stopped commands the base on each tick.
    assert app.peek_stream("coordinator_joint_state", timeout=30) is not None
    half_a_second_on = coordinator.get_tick_count() + 50
    wait_until(lambda: coordinator.get_tick_count() >= half_a_second_on, timeout=30)
    # Not the deadman: after one command it fires again in a tenth of a second.
    assert base.status().last_command_time == float(Path(sys.argv[1]).read_text())
    assert coordinator.set_estop(False)
    wait_until(lambda: not base.status().deadman_fired, timeout=30)
finally:
    app.stop()
"""


def _worker_of(log_dir: Path, module: str) -> WorkerState:
    def workers() -> list[WorkerState]:
        states = RunState.load_all(log_dir)
        return [worker for state in states for worker in state.workers if module in worker.modules]

    wait_until(lambda: len(workers()) == 1, timeout=10)
    return workers()[0]


def test_an_estop_is_still_in_force_after_the_coordinators_worker_died_and_it_was_restarted(
    tmp_path: Path,
) -> None:
    last_command_time = tmp_path / "last-command-time"
    with daemon_run(tmp_path, "coordinator-mock-twist-base") as run:
        run.run_python(_STOP, str(last_command_time))
        worker = _worker_of(run.log_dir, "ControlCoordinator")
        # The mock base is in another worker, and stays up.
        assert worker.modules == ["ControlCoordinator"]
        os.kill(worker.pid, signal.SIGKILL)
        run.wait_for_record(WORKER_DIED, pid=worker.pid)

        run.call_coordinator("restart_module_by_name", name="ControlCoordinator")

        run.run_python(_CHECK_STOPPED_THEN_CLEAR, str(last_command_time))
        assert len(run.records(ESTOP_KEPT)) == 1
        assert list(run.log_dir.glob(f"{ESTOP_FILE_PREFIX}*")) == []
