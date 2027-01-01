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

"""The Replay class workers import without composing the viewer blueprint."""

import os
import sys

from dimos.core.global_config import global_config
from dimos.memory.replay_module import dataset_path, replay_module

# Resolve bare dataset names only for an explicit CLI replay. Workers inherit the
# resolved path so they can build the same ports before receiving the global config.
REPLAY_DB = dataset_path(global_config.replay_db, explicit="replay" in sys.argv[1:])
if REPLAY_DB:
    os.environ["REPLAY_DB"] = REPLAY_DB

Replay = replay_module(REPLAY_DB)
