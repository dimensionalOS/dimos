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

import os

from dimos.memory.replay_module import replay_module

# Workers add ports from the validated dataset and topics in the blueprint kwargs.
REPLAY_DB = ""
Replay = replay_module(REPLAY_DB)


def configure_replay(dataset: str, topics: str, *, export_env: bool) -> None:
    """Bind the discovered class at the same import path that workers use."""
    global REPLAY_DB, Replay
    REPLAY_DB = dataset
    if dataset and export_env:
        os.environ["REPLAY_DB"] = dataset
    Replay = replay_module(dataset, topics=topics)
