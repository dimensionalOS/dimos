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

"""Run a blueprint in a process that has no viewer. test_without_viewer.py runs this script.

The workers import the script again, so they hide the same modules.
"""

import importlib.util
import sys
import time

HIDDEN = (
    "dimos.visualization.rerun.bridge",
    "dimos.visualization.rerun.websocket_server",
    "dimos.web.websocket_vis.websocket_vis_module",
    "rerun",
)
# Only as the script and as the copy of it that a worker imports. A plain import hides nothing.
if __name__ in ("__main__", "__mp_main__"):
    for name in HIDDEN:
        # Now import raises and find_spec returns None, as for a missing package.
        sys.modules[name] = None  # type: ignore[assignment]

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.visualization.rerun.constants import missing_viewer
from dimos.visualization.vis_module import vis_module


class Talker(Module):
    point: Out[PointStamped]

    @rpc
    def say(self, position_x: float) -> None:
        self.point.publish(PointStamped(position_x, 0.0, 0.0))


class Listener(Module):
    point: In[PointStamped]
    _heard = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        self.point.subscribe(self._on_point)

    def _on_point(self, point: PointStamped) -> None:
        self._heard = point.x

    @rpc
    def heard(self) -> float:
        return self._heard

    @rpc
    def found(self) -> list[str]:
        return [name for name in HIDDEN if importlib.util.find_spec(name)]


def main() -> None:
    assert GlobalConfig.model_fields["viewer"].default == "none"
    for needs_viewer in (lambda: vis_module("rerun"), PointStamped(1.0, 0.0, 0.0).to_rerun):
        try:
            needs_viewer()
        except ImportError as error:
            assert f"needs {missing_viewer()}" in str(error), error
        else:
            raise AssertionError("expected the error of require_rerun()")

    blueprint = autoconnect(vis_module("none"), Talker.blueprint(), Listener.blueprint())
    coordinator = ModuleCoordinator.build(blueprint.global_config(viewer="none"))
    try:
        listener = coordinator.get_instance(Listener)
        assert listener.found() == []
        deadline = time.monotonic() + 30
        while listener.heard() != 7.0 and time.monotonic() < deadline:
            coordinator.get_instance(Talker).say(7.0)
            time.sleep(0.05)
        assert listener.heard() == 7.0
    finally:
        coordinator.stop()


if __name__ == "__main__":
    main()
