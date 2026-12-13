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

"""Open a real Go2 DDS mcap as a memory store (LFS-backed).

One test per message type — each prints a sample and checks the decode.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
import pytest

from dimos.memory.cli.dataset import open_store
from dimos.memory.store.test_mcap import ros2_cloud, write_ros2_mcap
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.unitree.go2.dds.msgs.ControlEvent import ControlEvent
from dimos.robot.unitree.go2.dds.msgs.LowState import LowState
from dimos.robot.unitree.go2.dds.msgs.SportModeState import SportModeState
from dimos.robot.unitree.go2.dds.msgs.Telemetry import Telemetry
from dimos.robot.unitree.go2.dds.store import Go2McapStore

pytestmark = [
    pytest.mark.self_hosted,
    pytest.mark.skipif(importlib.util.find_spec("mcap") is None, reason="mcap not installed"),
]


@pytest.fixture(scope="module")
def store() -> Go2McapStore:
    return Go2McapStore(path="569b8401f15745ef68663dc3ac5fba0d/go2_china_office_indoor.mcap")


def test_lists_streams(store: Go2McapStore) -> None:
    """Every decodable channel present in the file is listed (CDR + JSON)."""
    print("\n" + store.summary())
    assert set(store.list_streams()) == {
        "lidar",
        "imu",
        "odom",
        "color_image",
        "lowstate",
        "sportmodestate",
        "control_log",
        "telemetry",
    }
    assert store.streams.lowstate.count() > 0


def test_lidar(store: Go2McapStore) -> None:
    pc = store.streams.lidar.first().data
    xyz = pc.points_f32()
    print(
        f"\nPointCloud2: {xyz.shape[0]} pts  frame={pc.frame_id!r}  "
        f"range=[{np.linalg.norm(xyz[:, :3], axis=1).min():.2f}, "
        f"{np.linalg.norm(xyz[:, :3], axis=1).max():.2f}] m"
    )
    assert isinstance(pc, PointCloud2)
    assert xyz.shape[1] == 3 and len(xyz) > 0
    # The L1's per-point `time` (s after the stamp) and `ring` survive the CDR decode.
    offsets = pc.offset_times_u32()
    assert offsets is not None and 0 <= offsets.max() < 100_000_000
    assert pc.lines_u8() is not None


def test_imu(store: Go2McapStore) -> None:
    imu = store.streams.imu.first().data
    q = imu.orientation
    print(
        f"\nImu: |q|={np.linalg.norm([q.x, q.y, q.z, q.w]):.4f}  "
        f"acc=({imu.linear_acceleration.x:.2f}, {imu.linear_acceleration.y:.2f}, "
        f"{imu.linear_acceleration.z:.2f})  frame={imu.frame_id!r}"
    )
    assert isinstance(imu, Imu)
    assert abs(imu.linear_acceleration.z) == pytest.approx(9.8, abs=0.5)  # gravity


def test_odom(store: Go2McapStore) -> None:
    odom = store.streams.odom.first().data
    p = odom.pose.pose.position
    print(
        f"\nOdometry: pos=({p.x:.2f}, {p.y:.2f}, {p.z:.2f})  "
        f"{odom.frame_id!r} -> {odom.child_frame_id!r}"
    )
    assert isinstance(odom, Odometry)
    assert odom.child_frame_id == "base_link"


def test_color_image(store: Go2McapStore) -> None:
    img = store.streams.color_image.first().data
    arr = img.as_numpy()
    print(f"\nImage: {arr.shape}  frame={img.frame_id!r}")
    assert isinstance(img, Image)
    assert arr.ndim == 3


def test_lowstate(store: Go2McapStore) -> None:
    ls = store.streams.lowstate.first().data
    print(f"\n{ls}")
    assert isinstance(ls, LowState)
    assert len(ls.motor_state) == 20
    assert np.isclose(np.linalg.norm(ls.imu_state.quaternion), 1.0, atol=1e-2)
    # MotorState is u8-first; padding it like a struct shifts every record 3 bytes,
    # which shows up as junk modes and a battery voltage near 1 V.
    assert all(m.mode in (0, 1) for m in ls.motor_state[:12])
    assert 20 < ls.power_v < 35


def test_sportmodestate(store: Go2McapStore) -> None:
    sm = store.streams.sportmodestate.first().data
    print(f"\n{sm}")
    assert isinstance(sm, SportModeState)
    assert sm.body_height > 0


def test_control_log(store: Go2McapStore) -> None:
    ev = store.streams.control_log.first().data
    print(f"\n{ev}")
    assert isinstance(ev, ControlEvent)
    assert isinstance(ev.type, str)


def test_telemetry(store: Go2McapStore) -> None:
    t = store.streams.telemetry.first().data
    print(f"\n{t}")
    assert isinstance(t, Telemetry)
    assert 0.0 <= t.battery <= 1.0


def test_read_contract(store: Go2McapStore) -> None:
    """count / first / last / limit / offset / order_by / time filter."""
    s = store.streams.odom
    first, last = s.first(), s.last()
    assert first.ts < last.ts
    assert len(s.limit(3).to_list()) == 3
    assert [o.id for o in s.offset(2).limit(2).to_list()] == [2, 3]
    # mcap is ts-ascending, so desc just reverses — top item is the last obs
    assert s.order_by("ts", desc=True).first().ts == last.ts
    assert s.after(first.ts + 10).first().ts > first.ts + 10


def test_lidar_skips_row_padding(tmp_path: Path) -> None:
    path = tmp_path / "padded.mcap"
    xyz = [(1, 2, 3), (4, 5, 6), (7, 8, 9), (10, 11, 12)]
    rows = np.array(xyz, dtype="<f4").reshape(2, 2, 3)
    msg = ros2_cloud(1.0, "lidar", *xyz)
    msg.update(
        height=2,
        width=2,
        row_step=27,
        data=b"".join(row.tobytes() + b"\xde\xad\xbe" for row in rows),
    )
    write_ros2_mcap(path, [("rt/utlidar/cloud", "sensor_msgs/PointCloud2", 1.0, msg)])

    with open_store(path) as store:
        np.testing.assert_array_equal(store.streams.lidar.first().data.points_f32(), xyz)


@pytest.mark.parametrize(
    "overrides",
    [
        {"row_step": 4},
        {"data": bytes(4)},
        {"data": bytes(36)},
        {"point_step": 0, "row_step": 0, "data": b""},
    ],
)
def test_lidar_rejects_malformed_pointcloud2(tmp_path: Path, overrides: dict[str, object]) -> None:
    path = tmp_path / "bad.mcap"
    msg = ros2_cloud(1.0, "lidar", (1, 2, 3), (4, 5, 6))
    msg.update(overrides)
    write_ros2_mcap(path, [("rt/utlidar/cloud", "sensor_msgs/PointCloud2", 1.0, msg)])

    with open_store(path) as store, pytest.raises(ValueError):
        _ = store.streams.lidar.first().data
