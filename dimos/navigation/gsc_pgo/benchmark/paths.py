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

"""Shared paths for the benchmark scripts."""

import os
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
# results, prepared dbs and maps all land here
OUT = Path(os.environ.get("EVAL_LOOP_OUT", "eval_loop_results")).resolve()
OUT.mkdir(parents=True, exist_ok=True)
PGO_EVAL = Path(
    os.environ.get(
        "PGO_EVAL",
        REPO / "dimos/navigation/gsc_pgo/rust/target/release/pgo-eval",
    )
)
