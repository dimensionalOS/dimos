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

import math
from pathlib import Path

import pytest

from dimos.evals.environments.lib.odometry import OdometryError, compare_odometry
from dimos.imitation.dataprep.schema import Episode
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry


def sample(t: float, x: float = 0, yaw: float = 0) -> Odometry:
    return Odometry(
        ts=t,
        frame_id="map",
        child_frame_id="base",
        pose=Pose(position=[x, 0, 0], orientation=[0, 0, math.sin(yaw / 2), math.cos(yaw / 2)]),
        # All samples move at +1 m/s in the parent frame.
        twist=Twist(linear=[math.cos(yaw), -math.sin(yaw), 0]),
    )


def compare(db: SqliteStore, limit: float = 0.1) -> tuple[OdometryError, ...]:
    return compare_odometry(
        db,
        Episode(id="sim", start_ts=1, end_ts=2),
        estimate="tracking",
        reference="truth",
        max_reference_gap_s=limit,
    )


def test_same_capture_clock_without_fitting_or_extrapolating(tmp_path: Path) -> None:
    with SqliteStore(path=tmp_path / "run.db") as db:
        truth = db.stream("truth", Odometry, codec="pickle")
        tracking = db.stream("tracking", Odometry, codec="pickle")
        for t, x, yaw in [(1.1, 0, 170), (1.1, 0, 170), (1.18, 2, -170), (1.7, 3, 0)]:
            truth.append(sample(t, x, math.radians(yaw)), ts=t)
        tracking.append(sample(1.05), ts=1.05)
        tracking.append(sample(1.14, 1.1, math.pi), ts=1.14, tags={"reception_ts": 1.17})
        tracking.append(sample(1.4), ts=1.4)
        tracking.append(sample(1.7, 3, math.pi / 2), ts=1.7, tags={"reception_ts": 1.69})
        tracking.append(sample(1.8), ts=1.8)
        rows = compare(db)
    assert [row.time_s for row in rows] == pytest.approx([0.05, 0.14, 0.4, 0.7, 0.8])
    for row in (rows[0], rows[2], rows[-1]):
        assert row.position_m is row.orientation_rad is row.velocity_m_s is None
        assert row.reception_age_s is None
    assert rows[1].position_m == pytest.approx(0.1)
    assert rows[1].orientation_rad == pytest.approx(0)
    assert rows[1].velocity_m_s == pytest.approx(0)
    assert rows[1].reception_age_s == pytest.approx(0.03)
    assert rows[3].orientation_rad == pytest.approx(math.pi / 2)
    assert rows[3].reception_age_s == pytest.approx(-0.01)


@pytest.mark.parametrize(
    ("fault", "match"),
    [
        ("missing", "Missing odometry"),
        ("timestamp", "capture timestamp"),
        ("duplicate", "increasing capture"),
        ("conflict", "increasing capture"),
        ("child", "same identified frame"),
        ("parent", "same identified frame"),
        ("quaternion", "Invalid pose"),
        ("nan", "Invalid pose"),
        ("no_samples", "No odometry"),
        ("zero", "positive reference gap"),
        ("age", "Invalid reception time"),
    ],
)
def test_bad_identity_or_observation_is_rejected(tmp_path: Path, fault: str, match: str) -> None:
    with SqliteStore(path=tmp_path / "run.db") as db:
        truth = db.stream("truth", Odometry, codec="pickle")
        truth.append(sample(1.2), ts=1.2)
        if fault == "conflict":
            truth.append(sample(1.2, 1.0), ts=1.2)
        if fault != "missing":
            stream = db.stream("tracking", Odometry, codec="pickle")
            reading = sample(1.2)
            if fault == "child":
                reading.child_frame_id = "sensor"
            if fault == "parent":
                reading.frame_id = "local"
            if fault == "quaternion":
                reading.orientation.w = 0
            if fault == "nan":
                reading.linear_velocity.y = math.nan
            if fault == "timestamp":
                reading.ts = 1.21
            if fault == "duplicate":
                stream.append(sample(1.2), ts=1.2)
            stream.append(
                reading,
                ts=0.9 if fault == "no_samples" else 1.2,
                tags={"reception_ts": math.nan if fault == "age" else 1.21},
            )
        with pytest.raises(ValueError, match=match):
            compare(db, 0.0 if fault == "zero" else 0.1)
