#!/usr/bin/env python3
# Copyright 2025-2026 Dimensional Inc.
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

"""Shared visualization module factory for all robot blueprints."""

from typing import Any, get_args

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.visualization.rerun.constants import ViewerBackend, require_rerun


def vis_module(
    viewer_backend: ViewerBackend,
    rerun_config: dict[str, Any] | None = None,
    websocket_vis: bool = False,
) -> MetaBlueprint:
    """Create a visualization blueprint based on the selected viewer backend.

    Bundles the Rerun viewer module together with the ``RerunWebSocketServer``
    so that remote viewer clicks and teleop work out of the box. ``websocket_vis``
    adds the socket.io server and Rerun dashboard page on port 7779.

    Example usage::

        from dimos.core.global_config import global_config
        viz = vis_module(
            global_config.viewer,
            rerun_config={
                "visual_override": {
                    "world/camera_info": lambda ci: ci.to_rerun(...),
                },
                "static": {
                    "world/robot_body": lambda rr: [rr.Boxes3D(...)],
                },
            },
        )
    """
    if rerun_config is None:
        rerun_config = {}

    match viewer_backend:
        case "rerun":
            require_rerun("viewer=rerun")
            from dimos.protocol.pubsub.impl.lcmpubsub import LCM

            # The viewer is an optional package: core imports it only on this branch.
            from dimos.visualization.rerun.bridge import RerunBridgeModule
            from dimos.visualization.rerun.websocket_server import RerunWebSocketServer

            rerun_config = {**rerun_config}  # copy (avoid mutation)
            if "pubsubs" not in rerun_config:
                rerun_config["pubsubs"] = [LCM()]
            bundle = autoconnect(
                RerunBridgeModule.blueprint(
                    **rerun_config,
                ),
                RerunWebSocketServer.blueprint(),
            )
        case "none":
            bundle = autoconnect()
        case _:
            valid = ", ".join(get_args(ViewerBackend))
            raise ValueError(f"Unknown viewer_backend {viewer_backend!r}. Expected one of: {valid}")
    if websocket_vis:
        # dimos.web is an optional package: core imports it only when asked for.
        from dimos.web.websocket_vis.websocket_vis_module import WebsocketVisModule

        bundle = autoconnect(bundle, WebsocketVisModule.blueprint())
    return bundle
