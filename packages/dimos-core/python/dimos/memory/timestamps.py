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

"""Measurement times shared by the module and transport recorders."""

from __future__ import annotations

import math
from typing import Any

from dimos.core.clock import NS, Clock
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader


def observation_time(msg: Any, clock: Clock) -> float:
    """Preserve acquisition time. Zero is a valid simulation stamp and unset on the host."""
    # A TF batch has no header of its own. Match the MCAP reader's first transform.
    transforms = getattr(msg, "transforms", None)
    if transforms:
        msg = transforms[0]
    ts = getattr(msg, "ts", None)
    if ts is not None:
        seconds = float(ts)
        if not math.isfinite(seconds):
            raise ValueError("Non-finite measurement timestamp")
        return seconds if clock.simulated or seconds != 0 else clock.time()
    header = getattr(msg, "header", msg)
    if isinstance(header, SampleHeader):
        if clock.simulated:
            return float(header.time_ns) / NS
        wall_ns = getattr(msg, "acquired_at_wall_ns", 0)
        return wall_ns / NS if wall_ns else clock.time()
    stamp = getattr(header, "stamp", None)
    if stamp is not None and hasattr(stamp, "sec") and hasattr(stamp, "nsec"):
        if clock.simulated or stamp.sec or stamp.nsec:
            return float(stamp.sec) + float(stamp.nsec) / NS
    return clock.time()
