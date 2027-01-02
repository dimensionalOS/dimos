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

"""Roundtrip + field tests for the GSC ClosureCandidate message."""

from __future__ import annotations

import math
import struct

import pytest

from dimos.memory.codecs.base import codec_for
from dimos.memory.codecs.lcm import LcmCodec
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.gsc_msgs.ClosureCandidate import ClosureCandidate


def _candidate(**overrides: object) -> ClosureCandidate:
    guess = Pose()
    guess.position.x, guess.position.y, guess.position.z = 0.5, -1.0, 0.0
    guess.orientation.z, guess.orientation.w = math.sin(0.25), math.cos(0.25)
    fields: dict[str, object] = {
        "source": "scan_context",
        "query_time": 1781565207.25,
        "match_time": 1781565101.125,
        "guess": guess,
        "guess_covariance": [float(i) for i in range(36)],
        "score": 0.875,
        "look_alikes": 3,
        "distinctiveness": 0.4,
        "rank": 2,
        "proposed": True,
        "guess_yaw": 0.5,
        "walked": 40,
        "ts": 1781565208.0,
    }
    fields.update(overrides)
    return ClosureCandidate(**fields)  # type: ignore[arg-type]


def test_roundtrip_preserves_all_fields() -> None:
    candidate = _candidate()
    decoded = ClosureCandidate.lcm_decode(candidate.lcm_encode())
    assert decoded.source == "scan_context"
    assert (decoded.query_time, decoded.match_time, decoded.ts) == (
        candidate.query_time,
        candidate.match_time,
        candidate.ts,
    )
    assert decoded.guess.position.x == 0.5 and decoded.guess.position.y == -1.0
    assert decoded.guess.orientation.z == math.sin(0.25)
    assert decoded.guess_covariance == candidate.guess_covariance
    assert (decoded.score, decoded.look_alikes, decoded.distinctiveness) == (0.875, 3, 0.4)
    assert (decoded.rank, decoded.proposed, decoded.guess_yaw, decoded.walked) == (2, True, 0.5, 40)
    assert math.isnan(decoded.inlier_probability)


def test_inlier_probability_and_match_map_roundtrip_and_stay_unset_when_unset() -> None:
    plain = ClosureCandidate.lcm_decode(_candidate().lcm_encode())
    assert math.isnan(plain.inlier_probability) and plain.match_map == ""
    both = ClosureCandidate.lcm_decode(
        _candidate(inlier_probability=0.5, match_map="m").lcm_encode()
    )
    assert (both.inlier_probability, both.match_map) == (0.5, "m")


def test_a_query_with_no_match_keeps_nan_and_sign_bits() -> None:
    nothing = _candidate(match_time=math.nan, rank=-1, proposed=False, guess_yaw=-0.0)
    decoded = ClosureCandidate.lcm_decode(nothing.lcm_encode())
    assert math.isnan(decoded.match_time)
    assert (decoded.rank, decoded.proposed) == (-1, False)
    assert math.copysign(1.0, decoded.guess_yaw) == -1.0


def test_a_payload_of_another_type_is_refused() -> None:
    with pytest.raises(ValueError):
        ClosureCandidate.lcm_decode(struct.pack(">dI", 1781565208.0, 2) + b"sc" + bytes(400))


def test_defaults() -> None:
    candidate = ClosureCandidate()
    assert candidate.ts > 0  # auto-stamped
    assert math.isnan(candidate.match_time) and math.isnan(candidate.guess_yaw)
    assert (candidate.rank, candidate.proposed, candidate.look_alikes, candidate.walked) == (
        -1,
        False,
        0,
        -1,
    )
    assert candidate.guess_covariance == [0.0] * 36


def test_wrong_covariance_length_rejected() -> None:
    with pytest.raises(ValueError):
        ClosureCandidate(guess_covariance=[0.0] * 35)


def test_uses_lcm_codec_in_memory() -> None:
    codec = codec_for(ClosureCandidate)
    assert isinstance(codec, LcmCodec)
    decoded = codec.decode(codec.encode(_candidate()))
    assert decoded.rank == 2 and decoded.proposed
