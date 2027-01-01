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

"""``dimos --replay-db <memory.db> run replay`` republishes recorded streams with an optional viewer."""

from typing import Any

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.memory.replay import REPLAY_DB, Replay
from dimos.memory.replay_module import (
    recorded_rerun_config,
    rerun_layout,
    stream_types_of,
)
from dimos.visualization.vis_module import vis_module


def _layout() -> Any:
    # Fallback when the recording did not come from a registered blueprint.
    # Runs in the bridge worker at start(), where the global config is already applied.
    return rerun_layout(stream_types_of(global_config.replay_db))


_rerun_config = None
if global_config.viewer == "rerun":
    _rerun_config = {"blueprint": _layout, **recorded_rerun_config(REPLAY_DB)}

replay = autoconnect(
    vis_module(global_config.viewer, rerun_config=_rerun_config),
    Replay.blueprint(dataset=REPLAY_DB),
)
