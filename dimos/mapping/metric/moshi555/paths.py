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

"""Data roots for Moshi 555 EQA — code in DimOS, artifacts under DIMOS_DATA."""

from __future__ import annotations

import os
from pathlib import Path

DEFAULT_MODEL = "gpt-5.6-luna"


def dimos_data() -> Path:
    """Data dir for recordings, memory JSON, and EQA outputs (not the git checkout)."""
    env = os.environ.get("DIMOS_DATA") or os.environ.get("DIMOS_DATA_DIR")
    if env:
        return Path(env).expanduser()
    return Path.home() / "dimos-data"


def runs() -> Path:
    return dimos_data() / "runs"


def objects_dir() -> Path:
    return runs() / "moshi-objects"


def places_scene() -> Path:
    return runs() / "moshi-places" / "scene-both.json"


def eqa_out() -> Path:
    return runs() / "moshi-eqa-run"


def eqa_questions() -> Path:
    return runs() / "moshi-eqa-review" / "moshi555_eqa_reference.json"


def recording_frames_csv() -> Path:
    return dimos_data() / "recordings" / "moshi_555_realsense_only_sync" / "frames.csv"


def recording_prefix(row: dict) -> Path:
    root = dimos_data() / "recordings" / "moshi_555_realsense_only_sync"
    return root / f"part_{int(row['segment']):02d}" / f"{int(row['index']):06d}"


def temporal_dir() -> Path:
    return dimos_data() / "viewers" / "moshi-livox-full-2cm" / "temporal"


def scans_npz() -> Path:
    return dimos_data() / "viewers" / "moshi-livox-full-2cm" / "scans.npz"


def inspection_json() -> Path:
    return runs() / "metric-map" / "moshi-processed-inspection.json"


def metric_map_runs() -> Path:
    return runs() / "metric-map"


def openeqa_tars() -> Path:
    return dimos_data() / "downloads" / "openeqa" / "hf-mirror" / "scannet-v0"


def openeqa_aligned_out() -> Path:
    return metric_map_runs() / "openeqa-moshi-aligned"


def openeqa_optimized_out() -> Path:
    return metric_map_runs() / "openeqa-moshi-optimized"


def retrieval_index_moshi555() -> Path:
    return eqa_out() / "retrieval_index.json"


def openai_api_key() -> str | None:
    key = os.environ.get("OPENAI_API_KEY")
    if key:
        return key
    for base in (Path.cwd(), Path(__file__).resolve().parents[4]):
        env_path = base / ".env"
        if not env_path.exists():
            continue
        for line in env_path.read_text(encoding="utf-8").splitlines():
            if line.startswith("OPENAI_API_KEY="):
                return line.split("=", 1)[1].strip().strip("'\"")
    return None
