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

ViewerBackend: TypeAlias = Literal["rerun", "none"]
RerunOpenOption: TypeAlias = Literal["none", "web", "native", "both"]

RERUN_OPEN_DEFAULT: RerunOpenOption = "native"
RERUN_ENABLE_WEB = False
RERUN_GRPC_PORT = 9877
RERUN_WEB_VIEWER_PORT = 9878

RERUN_WEBSOCKET_PORT = 3030
RERUN_WEBSOCKET_URL = f"ws://localhost:{RERUN_WEBSOCKET_PORT}/ws"

# The Rerun SDK and the bridge are optional. Core runs without either.
VIEWER_MODULES = ("rerun", "dimos.visualization.rerun.bridge")
VIEWER_MISSING = (
    "viewer=rerun needs the visualization extra: "
    "pip install 'dimos[visualization]', or pass --viewer none"
)
# Core cannot import the bridge's class, so it finds the bridge by the class name.
RERUN_BRIDGE_MODULE = "RerunBridgeModule"


def viewer_installed() -> bool:
    return all(importlib.util.find_spec(name) for name in VIEWER_MODULES)


def require_rerun() -> None:
    """Fail with what to install when the Rerun SDK or the bridge is missing."""
    if not viewer_installed():
        raise ImportError(VIEWER_MISSING)
