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


"""E2e regression test for issue #3395: `dimos run --daemon` with zenoh.

Assumption: the zenoh `Coordinator/*` RPC keys are host-global over loopback
multicast (not namespaced per run). Since zenoh became the default, several
other tests serve a Coordinator too; what keeps them from answering this one's
probe is the per-worker scouting group conftest pins (`ZENOH_SCOUT_ADDR`),
with `--dist=loadfile` keeping this file on a single xdist worker.
"""

from pathlib import Path

from dimos.core.testing import run_daemon_over_zenoh


def test_daemon_serves_coordinator_ping_over_zenoh(tmp_path: Path) -> None:
    # A registered module of core that runs without settings.
    run_daemon_over_zenoh(tmp_path, "memory-module", dotenv=True)
