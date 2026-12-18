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

"""Rerun visualization defaults, type aliases and the check for the optional viewer.

This module is intentionally free of heavy imports so it can be
loaded from lightweight entry-points like ``global_config`` and
``dimos --help`` without pulling in the Rerun SDK or the module
framework.
"""

import importlib.util
from typing import Literal, TypeAlias

from dimos import IS_CHECKOUT

ViewerBackend: TypeAlias = Literal["rerun", "none"]
RerunOpenOption: TypeAlias = Literal["none", "web", "native", "both"]

RERUN_OPEN_DEFAULT: RerunOpenOption = "native"
RERUN_ENABLE_WEB = False
RERUN_GRPC_PORT = 9877
RERUN_WEB_VIEWER_PORT = 9878

RERUN_WEBSOCKET_PORT = 3030
RERUN_WEBSOCKET_URL = f"ws://localhost:{RERUN_WEBSOCKET_PORT}/ws"

MESH_ENTITY = "world/mesh"

_BRIDGE_MODULE = "dimos.visualization.rerun.bridge"
# What a setting of the bridge starts with, as in --rerunbridgemodule.host: the name of
# RerunBridgeModule. Here for a process that sets one without the viewer installed.
RERUN_BRIDGE_NAME = "rerunbridgemodule"


def mesh_chunk_path(key: tuple[int, int, int]) -> str:
    return f"{MESH_ENTITY}/{key[0]}_{key[1]}_{key[2]}"


def is_rerun_bridge(module: type) -> bool:
    """Identify the built-in bridge without importing the optional viewer."""
    return module.__module__ == _BRIDGE_MODULE and module.__qualname__ == "RerunBridgeModule"


def missing_viewer() -> str | None:
    """What to install for the viewer, or None when it can be imported. Core runs without it.

    The bridge and the Rerun SDK come with dimos-visualization. A plain sync of a checkout
    installs it. A sync of one package that does not require it leaves it out.
    """
    if all(importlib.util.find_spec(name) for name in (_BRIDGE_MODULE, "rerun")):
        return None
    if IS_CHECKOUT:
        return "dimos-visualization: uv sync --package dimos-visualization --inexact"
    return "dimos-visualization: pip install dimos-visualization"


def viewer_installed() -> bool:
    return missing_viewer() is None


def require_rerun(what: str) -> None:
    """Fail with what to install when the viewer is missing. `what` starts the message."""
    if missing := missing_viewer():
        raise ImportError(f"{what} needs {missing}")
