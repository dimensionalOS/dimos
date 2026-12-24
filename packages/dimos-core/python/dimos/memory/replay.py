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

"""The Replay class workers import without composing the viewer blueprint."""

from functools import partial
import os
from typing import Any

from dimos.core.coordination.blueprints import Blueprint
from dimos.memory.replay_module import ReplayModule, replay_module
from dimos.utils.timeseries.base import validate_replay_speed

REPLAY_DB: str
Replay: type[ReplayModule]


def _blueprint(*, dataset: str, topics: str, **kwargs: Any) -> Blueprint:
    # A restart supplies the deployed kwargs, including any configuration changes.
    if "speed" in kwargs:
        validate_replay_speed(kwargs["speed"])
    if dataset != REPLAY_DB or topics != Replay.topics:
        configure_replay(dataset, topics, export_env=False)
    return Blueprint.create(Replay, dataset=dataset, topics=topics, **kwargs)


def configure_replay(dataset: str, topics: str, *, export_env: bool) -> None:
    """Bind the discovered class at the same import path that workers use."""
    global REPLAY_DB, Replay
    blueprint = partial(_blueprint, dataset=dataset, topics=topics)
    Replay = replay_module(dataset, topics=topics, blueprint=blueprint)
    REPLAY_DB = dataset
    if dataset and export_env:
        os.environ["REPLAY_DB"] = dataset


# importlib.reload retains the last binding. A fresh worker discovers ports from its config.
if "Replay" not in globals():
    configure_replay("", "*", export_env=False)
