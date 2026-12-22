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

"""``dimos --replay-db <memory.db> run replay`` republishes recorded streams with an optional viewer.

The CLI discovers ports after configuration validation. Python callers accessing
``replay`` discover ports only when the configured recording is an existing file.
"""

import os
from typing import TYPE_CHECKING, Any

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.memory import replay as replay_worker
from dimos.memory.replay_module import (
    dataset_path,
    recorded_rerun_config,
    rerun_layout,
    stream_types_of,
)
from dimos.visualization.vis_module import vis_module

if TYPE_CHECKING:
    replay: MetaBlueprint


def _layout() -> Any:
    # Fallback when the recording did not come from a registered blueprint.
    # Runs in the bridge worker at start(), where the global config is already applied.
    return rerun_layout(stream_types_of(global_config.replay_db))


def build_replay(
    *,
    discover: bool = True,
    explicit: bool = True,
    dataset: str = "",
    topics: str = "*",
    export_env: bool = False,
) -> MetaBlueprint:
    """Compose replay without opening a recording until discovery is requested."""
    resolved = dataset_path(dataset, explicit=explicit) if discover else ""
    replay_worker.configure_replay(resolved, topics, export_env=export_env)
    rerun_config = None
    if global_config.viewer == "rerun":
        rerun_config = {"blueprint": _layout, **recorded_rerun_config(resolved)}
    return autoconnect(
        vis_module(global_config.viewer, rerun_config=rerun_config),
        replay_worker.Replay.blueprint(dataset=resolved),
    )


def __getattr__(name: str) -> Any:
    if name == "replay":
        source = (
            global_config.replay_db
            if "replay_db" in global_config.model_fields_set
            else os.environ.get("REPLAY_DB") or global_config.replay_db
        )
        return build_replay(discover=True, explicit=False, dataset=source)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__() -> list[str]:
    return sorted([*globals(), "replay"])
