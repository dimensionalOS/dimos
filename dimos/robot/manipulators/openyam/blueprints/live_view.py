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


"""The OpenYAM live view on its own, for a harness that is already running: it reads the
harness's streams over the transport, its episode logs and the agent's gateway, and serves
``http://127.0.0.1:7790/``. ``openyam-harness`` includes it; run this one beside a harness
started with ``live_view=False``, or one started before the live view existed::

    python -m dimos.robot.manipulators.openyam.blueprints.live_view

(``dimos run openyam-live-view`` works too, but registers as the latest run, which
``dimos stop`` and ``dimos restart`` then act on.)
"""

from __future__ import annotations

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.robot.manipulators.openyam.blueprints.harness import openyam_live_view_blueprint

# It shares the bus with the harness, which owns the coordinator's name; one worker is enough.
openyam_live_view = autoconnect(openyam_live_view_blueprint()).global_config(
    serve_coordinator_rpc=False, n_workers=1
)

if __name__ == "__main__":
    ModuleCoordinator.build(openyam_live_view).loop()
