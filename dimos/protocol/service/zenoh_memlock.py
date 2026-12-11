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

"""Locked-memory budget for local Zenoh peers (eclipse-zenoh/zenoh#2788)."""

import sys

if sys.platform != "win32":
    import resource

# Receivers lock every publisher's data pool, metadata and watchdog segments.
# Zenoh defaults to 16 MiB. dimos-module's Rust publishers use 56 MiB.
# Round the metadata and watchdog segments (about 1.25 MiB) up to 2 MiB.
_MIB = 1024 * 1024
REQUIRED_MEMLOCK_BYTES = 256 * _MIB


def required_memlock_bytes(n_workers: int, n_native: int = 0) -> int:
    python_sessions = max(2, n_workers + 1)  # workers and coordinator
    pool_bytes = (python_sessions * (16 + 2) + n_native * (56 + 2)) * _MIB
    return max(REQUIRED_MEMLOCK_BYTES, pool_bytes)


def memlock_shortfall(required: int = REQUIRED_MEMLOCK_BYTES) -> int | None:
    """Return the Linux soft limit in bytes when the receiver cannot fit its budget."""
    if sys.platform == "linux":
        soft, _ = resource.getrlimit(resource.RLIMIT_MEMLOCK)
        if soft != resource.RLIM_INFINITY and soft < required:
            return soft
    return None
