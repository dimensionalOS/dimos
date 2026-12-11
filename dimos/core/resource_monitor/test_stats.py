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

import os

import psutil

from dimos.core.resource_monitor.stats import (
    collect_children_stats,
    collect_process_stats,
    descendant_count,
)


def test_collect_process_stats_reports_rss() -> None:
    stats = collect_process_stats(os.getpid())

    assert stats.alive
    assert stats.rss > 0


def test_shared_process_tree_avoids_per_worker_scans(monkeypatch) -> None:
    def forbidden(*args, **kwargs):
        raise AssertionError("must reuse the monitor's process tree")

    monkeypatch.setattr(psutil.Process, "children", forbidden)
    assert collect_process_stats(os.getpid(), child_count=7).num_children == 7
    assert collect_children_stats(os.getpid(), []) == []
    assert descendant_count({1: [2, 3], 2: [4], 4: [1]}, 1) == 3
