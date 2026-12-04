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
ring key's top k under the threshold is proposed, the others count as look-alike places. Wire GscPGO's keyframe_cloud
here and closure_candidate back with GscPGO's closure_candidates = "external"; the grid fields must equal GscPGO's
scan_context_* fields (the in-process path builds the same index from those).
"""

from __future__ import annotations

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.gsc_msgs.ClosureCandidate import ClosureCandidate
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Float32 import Float32


class ScanContextConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/navigation/scan_context/rust"
    executable: str = "result/bin/scan-context"
    build_command: str | None = "nix build .#default --no-write-lock-file"
    stdin_config: bool = True

    # descriptor grid (Kim & Kim 2018's 20 rings x 60 sectors); a sector is the yaw error a match's seed carries
    num_rings: int = 20
    num_sectors: int = 60
    # ring range (m); 0 = set once from the first cloud's extent (scan_reach_share of its points)
    max_range_m: float = 0.0
    # ring-key neighbours a proposal is scored from
    top_k: int = 10
    # cosine distance (0..2) under which descriptors match (Kim & Kim's 0.4)
    match_threshold: float = 0.4
    # added to body-frame z so ground cells are positive
    lidar_height_m: float = 2.0
    scan_reach_share: float = 0.95
    # the newest keyframes before a query never match it: GscPGO's target_half_range(1) + 1 at its defaults
    # (a target's submap must leave out the query's own scan)
    recent_keyframes_skipped: int = 6
    # a prior map's keyframes (body frame; `pgo-eval --premap` writes them as `<keyframe-clouds>.premap`), "" = none.
    # Its best match for each keyframe goes out as a cross-map candidate (match_map = premap_name); max_range_m must
    # then be the premap's stored ring range, so both maps' descriptors compare.
    premap_keyframes: str = ""
    premap_name: str = ""


class ScanContext(NativeModule):
    """Scan Context place recognition over GSC's keyframes (Rust)."""

    config: ScanContextConfig

    # one per keyframe, in order: its body-frame cloud stamped with the keyframe's time (GscPGO.keyframe_cloud)
    keyframe_cloud: In[PointCloud2]
    # GscPGO's loop-overlap pressure: each query's look-alike walk goes top_k / (1 - pressure) ranks deep, as deep as
    # GscPGO's look-alike count reads at that pressure (it flags a search whose later pressure asked for more)
    pressure: In[Float32]
    # per keyframe: every match (the proposal flagged), or one record with no match
    closure_candidate: Out[ClosureCandidate]
