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

"""Data roots for optional ScanNet replay and persisted graph memory."""

from __future__ import annotations

import os
from pathlib import Path

from dimos.utils.data import get_generated_data_dir


def dimos_data() -> Path:
    """Data dir for recordings, memory JSON, and optional ScanNet tars."""
    env = os.environ.get("DIMOS_DATA") or os.environ.get("DIMOS_DATA_DIR")
    if env:
        return Path(env).expanduser()
    return Path.home() / "dimos-data"


def dimos_write_data() -> Path:
    """Writable root for graph memory and replay reports.

    ``DIMOS_DATA`` stays writable on this layout. ``DIMOS_DATA_DIR`` is read-only,
    so generated outputs go to the DimOS state directory instead.
    """
    if os.environ.get("DIMOS_DATA"):
        return Path(os.environ["DIMOS_DATA"]).expanduser()
    if os.environ.get("DIMOS_DATA_DIR"):
        return get_generated_data_dir()
    return dimos_data()


def openeqa_tars() -> Path:
    """Optional ScanNet episode tars used only by the replay adapter."""
    return dimos_data() / "downloads" / "openeqa" / "hf-mirror" / "scannet-v0"


def openeqa_optimized_out() -> Path:
    """Optional prebuilt artifact dirs for replay fallback centers."""
    return dimos_data() / "runs" / "metric-map" / "openeqa-moshi-optimized"
