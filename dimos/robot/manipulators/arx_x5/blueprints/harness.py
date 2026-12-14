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

"""RoboDojo's two ARX X5 arms driven by the TypeScript agent harness (``dimos agent``).

``arx-x5-robodojo-harness`` is RoboDojo's rig with McpServer, HarnessRuntime and CellsModule,
whose sandboxes get the robot-use ``robot`` (``dimos.agents.robot_use.client:cell_setup``). A
gateway conversation with the ``robot-use`` profile drives it through the ``python`` tool;
``experimental/robodojo/run_harness_episode.py`` starts this, the gateway and the conversation,
and ends the episode when the conversation's run ends.

Each episode runs its own McpServer port and zenoh domain, so several run on one host::

    dimos --viewer none --zenoh-domain robodojo-8001 run arx-x5-robodojo-harness \\
        --mcpserver.port 9991 --robodojoconnection.port 8001 ...
"""

from __future__ import annotations

from dimos.agents.cells.cells_module import CellsModule
from dimos.agents.harness.runtime.harness_runtime import HarnessRuntime
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.manipulators.arx_x5.blueprints.agentic import robodojo_stack

ROBOT_USE_SETUP = "dimos.agents.robot_use.client:cell_setup"

arx_x5_robodojo_harness = autoconnect(
    robodojo_stack(),
    McpServer.blueprint(),
    HarnessRuntime.blueprint(),
    CellsModule.blueprint(setup=ROBOT_USE_SETUP),
)
