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

"""Scan Context place recognition (Rust): GSC's keyframe clouds in, closure candidates out.

Each keyframe cloud joins the index and is queried against the older ones (Kim & Kim 2018: polar max-z descriptor,
ring-key retrieval, column-shift cosine distance). Every match goes out as a ClosureCandidate: the closest of the
ring key's top k under the threshold is proposed, the others count as look-alike places. Run it beside GscPGO (its
keyframe_cloud, pressure and premap streams in, closure_candidate back); num_rings, num_sectors, top_k and
recent_keyframes_skipped default to what GscPGO's defaults need, so set GscPGO's scan_context_* fields to match any
change here. A premap GscPGO loaded arrives as its place-recognition clouds (asked for once at
startup), and each keyframe's best match there goes out as a cross-map candidate.
"""

from __future__ import annotations

import math

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.gsc_msgs.ClosureCandidate import ClosureCandidate
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.navigation.gsc_pgo.modules.gsc_pgo import PGOConfig

_GSC = PGOConfig.model_fields


class ScanContextConfig(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-navigation/crates/dimos-scan-context"
    executable: str = "result/bin/scan-context"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-scan-context"
    stdin_config: bool = True

    # descriptor grid (Kim & Kim 2018's 20 rings x 60 sectors); a sector is the yaw error a match's seed carries
    num_rings: int = _GSC["scan_context_num_rings"].default
    num_sectors: int = _GSC["scan_context_num_sectors"].default
    # ring range (m); 0 = set once from the first cloud's extent (scan_reach_share of its points); a premap sets its own
    max_range_m: float = 0.0
    # ring-key neighbours a proposal is scored from
    top_k: int = _GSC["scan_context_top_k"].default
    # cosine distance (0..2) under which descriptors match (Kim & Kim's 0.4)
    match_threshold: float = 0.4
    # added to body-frame z so ground cells are positive
    lidar_height_m: float = 2.0
    scan_reach_share: float = 0.95
    # the newest keyframes before a query never match it: GscPGO's target_half_range(1) + 1 at its defaults
    recent_keyframes_skipped: int = (
        math.ceil(1 + _GSC["closure_target_extra_fraction"].default)
        + _GSC["closure_target_extra_keyframes"].default
        + 1
    )


class ScanContext(NativeModule):
    """Scan Context place recognition over GSC's keyframes (Rust)."""

    config: ScanContextConfig

    # one per keyframe, in order: its body-frame cloud stamped with the keyframe's time (GscPGO.keyframe_cloud)
    keyframe_cloud: In[PointCloud2]
    # GscPGO's loop-overlap pressure: each query walks top_k / (1 - pressure) look-alikes deep
    pressure: In[Float32]
    # GscPGO's premap: how many premap_keyframe_cloud messages follow (0 = none), then each one (body frame, stamped)
    premap_keyframe_count: In[Int32]
    premap_keyframe_cloud: In[PointCloud2]
    # sent once at startup, so GscPGO sends its premap again if it started first
    premap_request: Out[Bool]
    # per keyframe: every match (the proposal flagged), or one record with no match
    closure_candidate: Out[ClosureCandidate]
