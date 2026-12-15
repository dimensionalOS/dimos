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

"""RoboDojo's entry point for the dimos policy: its eval client calls ``eval_one_episode``.

The joint targets come from dimos over the bridge (see bridge.py), not from the policy
server: that server only satisfies RoboDojo's harness (see model.py).

Environment:
    ROBODOJO_ENDPOINT        zenoh endpoint to listen on for dimos (tcp/127.0.0.1:7449)
    ROBODOJO_PREFIX          zenoh key prefix (robodojo)
    ROBODOJO_DIMOS_CAMERAS   cameras to send, comma separated (cam_head)
"""

from __future__ import annotations

import os
from typing import Any

# The package RoboDojo imports this policy as, once install.py has put it in its checkout.
from XPolicyLab.policy.dimos_agent.bridge import (  # type: ignore[import-not-found]
    DimosBridge,
    open_session,
)

_bridge: DimosBridge | None = None


def _get_bridge() -> DimosBridge:
    """One zenoh session for the process: RoboDojo calls eval_one_episode once per episode."""
    global _bridge
    if _bridge is None:
        session = open_session(os.environ.get("ROBODOJO_ENDPOINT", "tcp/127.0.0.1:7449"))
        cameras = tuple(
            name.strip()
            for name in os.environ.get("ROBODOJO_DIMOS_CAMERAS", "cam_head").split(",")
            if name.strip()
        )
        _bridge = DimosBridge(
            session,
            prefix=os.environ.get("ROBODOJO_PREFIX", "robodojo"),
            cameras=cameras,
        )
    return _bridge


def eval_one_episode(TASK_ENV: Any, model_client: Any) -> None:
    model_client.call(func_name="reset")
    _get_bridge().run_episode(TASK_ENV)


def eval_one_episode_batch(TASK_ENV: Any, model_client: Any) -> None:
    num_envs = int(getattr(TASK_ENV, "num_envs", 1) or 1)
    if num_envs > 1:
        raise RuntimeError(
            f"RoboDojo started {num_envs} environments; dimos drives one robot. "
            "Keep eval_batch: false in deploy.yml."
        )
    eval_one_episode(TASK_ENV, model_client)
