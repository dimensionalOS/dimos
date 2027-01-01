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

"""Data roots for persisted graph memory."""

from __future__ import annotations

import os
from pathlib import Path

from dimos.utils.data import get_generated_data_dir


def dimos_data() -> Path:
    """Data dir for recordings and graph memory JSON."""
    env = os.environ.get("DIMOS_DATA") or os.environ.get("DIMOS_DATA_DIR")
    if env:
        return Path(env).expanduser()
    return Path.home() / "dimos-data"


def dimos_write_data() -> Path:
    """Writable root for graph memory.

    ``DIMOS_DATA`` stays writable on this layout. ``DIMOS_DATA_DIR`` is read-only,
    so generated outputs go to the DimOS state directory instead.
    """
    if os.environ.get("DIMOS_DATA"):
        return Path(os.environ["DIMOS_DATA"]).expanduser()
    if os.environ.get("DIMOS_DATA_DIR"):
        return get_generated_data_dir()
    return dimos_data()
