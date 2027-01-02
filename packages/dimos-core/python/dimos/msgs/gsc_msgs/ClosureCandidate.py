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

"""ClosureCandidate: one place a place-recognition source matched to a new keyframe.

A source (the scan_context module today; NetVLAD or the like later) answers each keyframe GSC publishes with the
older keyframes it looks like. GSC proposes a loop closure from the match the source proposes, verifies it with ICP
and its gates, and weighs the other matches as look-alike places.

Keyframes are named by their data time, so a source needn't know GSC's numbering: GSC maps a time to its keyframe
(the exact one, else the nearest).

Field meanings:
- ``source``: who sent it (e.g. ``"scan_context"``).
- ``query_time``: data time of the new keyframe.
- ``match_time``: data time of the older keyframe it matched; NaN when the source searched the query and found
  nothing (one such record, so GSC knows the query was answered).
- ``guess``: the match keyframe's pose in the query keyframe's frame (it places match points in the query's frame);
  identity = no guess. Scan context supplies only a yaw.
- ``guess_covariance``: 6x6 row-major, tangent order ``[rot(3), trans(3)]``; 0 = unknown.
- ``score``: 0..1, higher is a better match (scan context: 1 - cosine distance / 2).
- ``look_alikes``: how many other candidates the source sends for this query (every match is its own message, so
  GSC knows when it has them all).
- ``distinctiveness``: 0..1, how much the query can tell places apart (scan context: occupied descriptor cells over
  all cells); NaN = unknown. GSC skips a query below its occupancy bar.
- ``rank``: this match's position in the source's look-alike walk for the query (GSC counts look-alike places down
  it, as far as its pressure asks); -1 = not walked.
- ``proposed``: the source proposes this match as a loop closure; otherwise it only counts as a look-alike place.
- ``guess_yaw``: the guess's yaw (rad) exactly, since a quaternion can't carry a yaw bit for bit; NaN = none.
- ``walked``: how deep the source's look-alike walk went for this query (matches ranked past it were not looked
  for, so GSC reads no deeper); -1 = every ranked keyframe.
- ``inlier_probability``: optional trailing field, as planned on LocationConstraint; missing or NaN = unset.
- ``match_map``: optional trailing field after it: the map the match keyframe is in; empty (or missing) = the live run,
  else a prior map's name (a cross-map candidate). When it is set, ``inlier_probability`` is sent too (NaN if unset).
"""

from __future__ import annotations

import math
import struct
import time
from typing import BinaryIO

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.types.timestamped import Timestamped

# pose degrees of freedom: rotation(3) + translation(3)
_POSE_DOF = 6
# 6x6 covariance, row-major
_COVARIANCE_LENGTH = _POSE_DOF * _POSE_DOF


class ClosureCandidate(Timestamped):
    msg_name = "gsc_msgs.ClosureCandidate"

    ts: float
    source: str
    query_time: float
    match_time: float
    guess: Pose
    guess_covariance: list[float]
    score: float
    look_alikes: int
    distinctiveness: float
    rank: int
    proposed: bool
    guess_yaw: float
    walked: int
    inlier_probability: float
    match_map: str

    def __init__(
        self,
        source: str = "",
        query_time: float = math.nan,
        match_time: float = math.nan,
        guess: Pose | None = None,
        guess_covariance: list[float] | None = None,
        score: float = 0.0,
        look_alikes: int = 0,
        distinctiveness: float = math.nan,
        rank: int = -1,
        proposed: bool = False,
        guess_yaw: float = math.nan,
        walked: int = -1,
        inlier_probability: float = math.nan,
        match_map: str = "",
        ts: float = 0.0,
    ) -> None:
        self.ts = ts if ts != 0 else time.time()
        self.source = source
        self.query_time = query_time
        self.match_time = match_time
        self.guess = guess if guess is not None else Pose()
        if guess_covariance is None:
            self.guess_covariance = [0.0] * _COVARIANCE_LENGTH
        else:
            if len(guess_covariance) != _COVARIANCE_LENGTH:
                raise ValueError(
                    f"guess_covariance must be {_COVARIANCE_LENGTH} values (6x6 row-major), "
                    f"got {len(guess_covariance)}"
                )
            self.guess_covariance = list(guess_covariance)
        self.score = score
        self.look_alikes = look_alikes
        self.distinctiveness = distinctiveness
        self.rank = rank
        self.proposed = proposed
        self.guess_yaw = guess_yaw
        self.walked = walked
        self.inlier_probability = inlier_probability
        self.match_map = match_map

    def lcm_encode(self) -> bytes:
        source = self.source.encode("utf-8")
        guess = self.guess
        parts: list[bytes] = [
            struct.pack(">d", self.ts),
            struct.pack(">I", len(source)),
            source,
            struct.pack(
                ">9d",
                self.query_time,
                self.match_time,
                guess.position.x,
                guess.position.y,
                guess.position.z,
                guess.orientation.x,
                guess.orientation.y,
                guess.orientation.z,
                guess.orientation.w,
            ),
            struct.pack(f">{_COVARIANCE_LENGTH}d", *self.guess_covariance),
            struct.pack(
                ">didiBdi",
                self.score,
                self.look_alikes,
                self.distinctiveness,
                self.rank,
                int(self.proposed),
                self.guess_yaw,
                self.walked,
            ),
        ]
        # the optional tail rides only when set, so a decoder that stops before it still reads the message
        if not math.isnan(self.inlier_probability) or self.match_map:
            parts.append(struct.pack(">d", self.inlier_probability))
        if self.match_map:
            match_map = self.match_map.encode("utf-8")
            parts += [struct.pack(">I", len(match_map)), match_map]
        return b"".join(parts)

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> ClosureCandidate:
        buf = data if isinstance(data, (bytes, bytearray)) else data.read()
        offset = 0
        (ts,) = struct.unpack_from(">d", buf, offset)
        offset += 8
        (length,) = struct.unpack_from(">I", buf, offset)
        offset += 4
        source = buf[offset : offset + length].decode("utf-8")
        offset += length
        query_time, match_time, px, py, pz, qx, qy, qz, qw = struct.unpack_from(">9d", buf, offset)
        offset += 9 * 8
        guess_covariance = list(struct.unpack_from(f">{_COVARIANCE_LENGTH}d", buf, offset))
        offset += _COVARIANCE_LENGTH * 8
        layout = ">didiBdi"
        score, look_alikes, distinctiveness, rank, proposed, guess_yaw, walked = struct.unpack_from(
            layout, buf, offset
        )
        offset += struct.calcsize(layout)
        inlier_probability, match_map = math.nan, ""
        if offset + 8 <= len(buf):
            (inlier_probability,) = struct.unpack_from(">d", buf, offset)
            offset += 8
        if offset + 4 <= len(buf):
            (length,) = struct.unpack_from(">I", buf, offset)
            offset += 4
            match_map = buf[offset : offset + length].decode("utf-8")
        guess = Pose()
        guess.position = Vector3(px, py, pz)
        guess.orientation = Quaternion(qx, qy, qz, qw)
        return cls(
            source=source,
            query_time=query_time,
            match_time=match_time,
            guess=guess,
            guess_covariance=guess_covariance,
            score=score,
            look_alikes=look_alikes,
            distinctiveness=distinctiveness,
            rank=rank,
            proposed=bool(proposed),
            guess_yaw=guess_yaw,
            walked=walked,
            inlier_probability=inlier_probability,
            match_map=match_map,
            ts=ts,
        )
