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

"""``dimos --replay-db <memory.db> run replay``: every recorded stream back on the bus, with the viewer.

``--replay-db`` is a recording path or a bare dataset name (data/, LFS), like ``--replay``.
``dimos run replay`` populates the class-level ports after configuration is validated.
Python callers accessing ``replay`` resolve ports when ``replay_db`` names an existing file;
with the default bare dataset name (registry, workers, tests), no recording is opened.
"""

import os
from typing import TYPE_CHECKING, Any

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.memory.replay_module import (
    dataset_path,
    recorded_rerun_config,
    replay_module,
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
    """Compose the dynamic replay blueprint, opening the dataset only when *discover* is True."""
    global Replay
    resolved = ""
    if discover:
        resolved = dataset_path(dataset, explicit=explicit)
        if resolved and export_env:
            # Workers import this module with the default global config (CLI overrides are
            # applied after the fork), so they would build the ports from `go2_short`; the
            # environment is what crosses the fork.
            os.environ["REPLAY_DB"] = resolved
    Replay = replay_module(resolved, topics=topics)
    return autoconnect(
        vis_module(
            global_config.viewer,
            rerun_config={"blueprint": _layout, **recorded_rerun_config(resolved)},
        ),
        Replay.blueprint(dataset=resolved),
    )


Replay = replay_module("")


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
