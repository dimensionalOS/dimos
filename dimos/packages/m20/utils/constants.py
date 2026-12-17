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

# /// script
# dependencies = [
#     "pyyaml>=6.0",
# ]
# ///
"""The M20's constants: m20/constants.yaml read into one object, its keys as attributes (the values and why each is what it is are there)."""

from pathlib import Path
from types import SimpleNamespace

import yaml

constants = SimpleNamespace(
    **yaml.safe_load((Path(__file__).parents[1] / "constants.yaml").read_text())
)
