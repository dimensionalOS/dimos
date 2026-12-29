# Copyright 2025-2026 Dimensional Inc.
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

from __future__ import annotations

from datetime import datetime
import time

from plum import dispatch

from dimos.msgs.raw.std_msgs.Header import Header as LCMHeader
from dimos.msgs.raw.std_msgs.Time import Time as LCMTime


class Header(LCMHeader):  # type: ignore[misc]
    msg_name = "std_msgs.Header"
    ts: float

    @dispatch
    def __init__(self) -> None:
        """Initialize a Header with current time and empty frame_id."""
        self.ts = time.time()
        sec = int(self.ts)
        nsec = int((self.ts - sec) * 1_000_000_000)
        super().__init__(seq=0, stamp=LCMTime(sec=sec, nsec=nsec), frame_id="")

    @dispatch  # type: ignore[no-redef]
    def __init__(self, frame_id: str) -> None:
        """Initialize a Header with current time and specified frame_id."""
        self.ts = time.time()
        sec = int(self.ts)
        nsec = int((self.ts - sec) * 1_000_000_000)
        super().__init__(seq=1, stamp=LCMTime(sec=sec, nsec=nsec), frame_id=frame_id)

    @dispatch  # type: ignore[no-redef]
    def __init__(self, timestamp: float, frame_id: str = "", seq: int = 1) -> None:
        """Initialize a Header with Unix timestamp, frame_id, and optional seq."""
        sec = int(timestamp)
        nsec = int((timestamp - sec) * 1_000_000_000)
        super().__init__(seq=seq, stamp=LCMTime(sec=sec, nsec=nsec), frame_id=frame_id)

    @dispatch  # type: ignore[no-redef]
    def __init__(self, timestamp: datetime, frame_id: str = "") -> None:
        """Initialize a Header with datetime object and frame_id."""
        self.ts = timestamp.timestamp()
        sec = int(self.ts)
        nsec = int((self.ts - sec) * 1_000_000_000)
        super().__init__(seq=1, stamp=LCMTime(sec=sec, nsec=nsec), frame_id=frame_id)

    @dispatch  # type: ignore[no-redef]
    def __init__(self, seq: int, stamp: LCMTime, frame_id: str) -> None:
        """Initialize with explicit seq, stamp, and frame_id (LCM compatibility)."""
        super().__init__(seq=seq, stamp=stamp, frame_id=frame_id)

    @dispatch  # type: ignore[no-redef]
    def __init__(self, header: LCMHeader) -> None:
        """Initialize from another Header (copy constructor)."""
        super().__init__(seq=header.seq, stamp=header.stamp, frame_id=header.frame_id)

    @dispatch  # type: ignore[no-redef]
    def __init__(self, header: object) -> None:
        """Initialize from a decoded LCM header object."""
        # Handle any decoded header object that has seq, stamp and frame_id
        if hasattr(header, "seq") and hasattr(header, "stamp") and hasattr(header, "frame_id"):
            super().__init__(seq=header.seq, stamp=header.stamp, frame_id=header.frame_id)
        else:
            raise ValueError(f"Cannot create Header from {type(header)}")

    @classmethod
    def lcm_decode(cls, data: bytes) -> Header:
        # The generated decoder resolves nested field types from the decoding class's
        # own annotations, which here hold only ``ts``: decode as the LCM type and wrap.
        return cls(LCMHeader.lcm_decode(data))

    @classmethod
    def now(cls, frame_id: str = "", seq: int = 1) -> Header:
        """Create a Header with current timestamp."""
        ts = time.time()
        return cls(ts, frame_id, seq)

    @property
    def timestamp(self) -> float:
        """Get timestamp as Unix time (float)."""
        return self.stamp.sec + (self.stamp.nsec / 1_000_000_000)  # type: ignore[no-any-return]

    @property
    def datetime(self) -> datetime:
        """Get timestamp as datetime object."""
        return datetime.fromtimestamp(self.timestamp)

    def __str__(self) -> str:
        return f"Header(seq={self.seq}, time={self.timestamp:.6f}, frame_id='{self.frame_id}')"

    def __repr__(self) -> str:
        return f"Header(seq={self.seq}, stamp=Time(sec={self.stamp.sec}, nsec={self.stamp.nsec}), frame_id='{self.frame_id}')"


# Plum registers both the constructor and return conversion on first use. Multiple hardware
# publishers can serialize their first TF concurrently, so resolve under the import lock.
Header(0.0, "")
