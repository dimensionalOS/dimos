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

"""Run the G1 packing recipe with Archon Anchor on a stepped Sim2 plant."""

from functools import partial
import os
from pathlib import Path

from dimos.evals.autoresearch import Practice
from dimos.evals.suites.g1_packing import SUITE as SUITE, load_cases as load_cases, propose

_runtime = (
    Path(os.environ.get("DIMOS_ANCHOR_RUNTIME", "~/.cache/dimos/anchor1")).expanduser().resolve()
)
PRACTICE = Practice(
    agent="dimos.evals.agents.g1_packing",
    propose=partial(propose, anchor_runtime=_runtime),
    overrides=(f"anchor_runtime={_runtime}",),
)
