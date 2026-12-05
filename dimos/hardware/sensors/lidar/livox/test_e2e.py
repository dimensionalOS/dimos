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

"""End-to-end tests for the Mid-360 rust driver.

self_hosted replays a real recording. native_e2e runs the live path
against virtual_mid360 over loopback.
"""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import time

import lcm as lcm_module
import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.hardware.hardware_module import hardware_frame_ids
from dimos.hardware.sensors.lidar.livox.module import Mid360, Mid360Config
from dimos.hardware.sensors.lidar.livox.ports import (
    SDK_HOST_POINT_DATA_PORT,
    SDK_IMU_DATA_PORT,
    SDK_MULTICAST_GROUP,
    SDK_POINT_DATA_PORT,
)
from dimos.hardware.sensors.lidar.virtual_mid360.module import VirtualMid360Config
from dimos.msgs.files.File import File
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.utils.data import get_data

_LIDAR = DIMOS_PROJECT_ROOT / "dimos" / "hardware" / "sensors" / "lidar"
_MODULE_OF = {
    "mid360_native": (_LIDAR / "livox" / "rust", "dimos-livox"),
    "virtual_mid360": (_LIDAR / "virtual_mid360", "dimos-virtual-mid360"),
}

GRAVITY_MS2 = 9.80665

# Livox data-plane wire sizes, matching rust/src/wire.rs.
POINT_SIZE = 14
IMU_SAMPLE_SIZE = 24
DATA_HEADER_SIZE = 36
UDP_PROTOCOL = 17
PCAP_GLOBAL_HEADER_SIZE = 24


def _data_packet(data_type: int, time_interval: int, ts_ns: int, payload: bytes) -> bytes:
    count = len(payload) // (POINT_SIZE if data_type == 1 else IMU_SAMPLE_SIZE)
    header = struct.pack(
        "<BHHHHBBB12xIQ",
        0,  # version
        DATA_HEADER_SIZE + len(payload),
        time_interval,  # 0.1 us units
        count,
        0,  # udp_cnt
        0,  # frame_cnt
        data_type,
        0,  # time_type
        0,  # crc32 (unverified on data packets)
        ts_ns,
    )
    return header + payload


def _udp_record(ts: float, src_port: int, payload: bytes) -> bytes:
    udp = struct.pack(">HHHH", src_port, SDK_HOST_POINT_DATA_PORT, 8 + len(payload), 0) + payload
    ip = struct.pack(">BBHHHBBH", 0x45, 0, 20 + len(udp), 0, 0, 64, UDP_PROTOCOL, 0) + bytes(8)
    frame = bytes(12) + b"\x08\x00" + ip + udp
    return struct.pack("<IIII", int(ts), int((ts % 1) * 1e6), len(frame), len(frame)) + frame


@pytest.fixture(scope="session")
def synth_pcap(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """One second of a ring of points at 10 Hz frames plus 200 Hz gravity IMU."""
    base_ts = 1_000_000.0
    base_ns = int(base_ts * 1e9)
    records = []
    # 200 point packets, one every 5 ms, 100 points each: ~2000 points/frame.
    for i in range(200):
        offset_ns = i * 5_000_000
        points = b"".join(
            struct.pack(
                "<iiiBB",
                int(5000 * math.cos((i * 100 + j) / 300.0)),
                int(5000 * math.sin((i * 100 + j) / 300.0)),
                1000 + j,
                128,
                0,
            )
            for j in range(100)
        )
        packet = _data_packet(1, 1000, base_ns + offset_ns, points)
        records.append(_udp_record(base_ts + offset_ns / 1e9, SDK_POINT_DATA_PORT, packet))
    # 200 IMU packets at 200 Hz: gravity on z, slow roll on x.
    for i in range(200):
        offset_ns = i * 5_000_000
        sample = struct.pack("<6f", 0.01, 0.0, 0.0, 0.0, 0.0, 1.0)
        packet = _data_packet(0, 0, base_ns + offset_ns, sample)
        records.append(_udp_record(base_ts + offset_ns / 1e9, SDK_IMU_DATA_PORT, packet))

    records.sort(key=lambda r: struct.unpack("<II", r[:8]))
    pcap_header = struct.pack("<IHHiIII", 0xA1B2_C3D4, 2, 4, 0, 0, 0, 1)
    path = tmp_path_factory.mktemp("livox_e2e") / "synth_mid360.pcap"
    path.write_bytes(pcap_header + b"".join(records))
    return path


def _require_binary(name: str) -> Path:
    module_dir, package = _MODULE_OF[name]
    binary = module_dir / "result" / "bin" / name
    if not binary.exists():
        pytest.fail(f"{binary} missing; run: (cd {module_dir} && nix build -L path:.#{package})")
    return binary


class Spawner:
    """Spawns native module binaries and collects what they publish.

    A binary that exits while the test collects fails it with that binary's stderr.
    """

    def __init__(self, stderr_dir: Path) -> None:
        self._stderr_dir = stderr_dir
        self._spawned: list[tuple[Path, subprocess.Popen[bytes], Path]] = []
        # One read end per binary; it reads EOF once that binary exits, which wakes collect.
        self._exit_pipes: list[int] = []

    def __call__(
        self, binary: Path, blob: Mapping[str, object], must_keep_running: bool = True
    ) -> subprocess.Popen[bytes]:
        stderr = self._stderr_dir / f"{len(self._spawned)}-{binary.name}.stderr"
        exit_read, exit_write = os.pipe()
        with stderr.open("wb") as handle:
            process = subprocess.Popen(
                [str(binary)],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=handle,
                env={**os.environ, "DIMOS_TRANSPORT": "lcm"},
                pass_fds=(exit_write,),
            )
        os.close(exit_write)
        # A finite source (the fake sensor) may finish before collection does; only the others fail it by exiting.
        self._exit_pipes.append(exit_read if must_keep_running else -1)
        self._spawned.append((binary, process, stderr))
        assert process.stdin is not None
        process.stdin.write(json.dumps(blob).encode() + b"\n")
        process.stdin.flush()
        return process

    @contextmanager
    def collect(
        self,
        topics: dict[str, type[PointCloud2 | Imu | TFMessage | File]],
        enough: dict[str, int],
    ) -> Iterator[dict[str, list[bytes]]]:
        """Subscribe before yielding, then collect until every topic has enough or a binary exits; pytest's own timeout bounds a hang."""
        raw: dict[str, list[bytes]] = {topic: [] for topic in topics}
        lc = lcm_module.LCM()
        subscriptions = []
        try:
            for topic in topics:
                # Buffer bytes only. Decoding inline drops packets.
                def on_msg(_ch: str, data: bytes, topic: str = topic) -> None:
                    raw[topic].append(data)

                msg_type = topics[topic]
                subscriptions.append(lc.subscribe(f"{topic}#{msg_type.msg_name}", on_msg))
            yield raw
            while not all(len(raw[topic]) >= count for topic, count in enough.items()):
                watched = [pipe for pipe in self._exit_pipes if pipe >= 0]
                readable, _, _ = select.select([lc.fileno(), *watched], [], [])
                if lc.fileno() in readable:
                    lc.handle()
                for index, pipe in enumerate(self._exit_pipes):
                    if pipe >= 0 and pipe in readable:
                        # Messages it sent before exiting may still be waiting; count them before judging.
                        while lc.handle_timeout(0) > 0:
                            pass
                        if not all(len(raw[topic]) >= count for topic, count in enough.items()):
                            self._fail_on_exit(index)
                        os.close(pipe)
                        self._exit_pipes[index] = -1
        finally:
            for subscription in subscriptions:
                lc.unsubscribe(subscription)

    def _fail_on_exit(self, index: int) -> None:
        """A binary that exited says why on stderr, e.g. a port a stray process still holds."""
        binary, process, stderr = self._spawned[index]
        code = process.wait()
        tail = stderr.read_text(errors="replace")[-2000:]
        pytest.fail(f"{binary.name} exited with code {code}:\n{tail}")

    def terminate(self) -> None:
        for pipe in self._exit_pipes:
            if pipe >= 0:
                os.close(pipe)
        for _, process, _ in self._spawned:
            if process.poll() is None:
                process.send_signal(signal.SIGTERM)
        # Both binaries exit on SIGTERM; one that hangs is bounded by pytest's own timeout.
        for _, process, _ in self._spawned:
            process.wait()


@pytest.fixture
def spawn(tmp_path: Path) -> Iterator[Spawner]:
    """Spawn a native module binary. Everything spawned is torn down."""
    spawner = Spawner(tmp_path)
    yield spawner
    spawner.terminate()


def _mid360_launch(config: Mid360Config, prefix: str) -> dict[str, object]:
    """The launch line Mid360's wrapper sends at the top level, every port on a topic under ``prefix``."""
    frames = hardware_frame_ids(config.usd, config.tf_frames_local, "", Mid360.mounts)
    return {
        "traits": ["tf", "hardware"],
        "topics": {
            "lidar": f"{prefix}_lidar#sensor_msgs.PointCloud2",
            "imu": f"{prefix}_imu#sensor_msgs.Imu",
            "tf": f"{prefix}_tf#tf2_msgs.TFMessage",
            "tf_static": f"{prefix}_tf_static#tf2_msgs.TFMessage",
            "hardware_file_request": f"{prefix}_file_request#std_msgs.String",
            "hardware_file_response": f"{prefix}_file_response#files.File",
        },
        "config": config.to_config_dict(),
        "session": {"id": "pointlio-e2e", "links": []},
        "tf": {
            "frames": frames,
            "edges": sorted(Mid360.hardware_edge_ids(config, frames, "")),
            "skip_tf_checks": False,
        },
        "hardware": {
            "usd": config.usd.usd,
            "asset_root": str(config.usd.asset_root.absolute()) if config.usd.asset_root else None,
            "usd_hashes": config.usd_hashes,
            "check_usd_skeleton": config.check_usd_skeleton,
            "static_tf_rate_hz": config.static_tf_rate_hz,
            "namespace": "",
            "attached_to": None,
            "tf_frames_local": list(config.tf_frames_local.items()),
            "mounts": list(Mid360.mounts.roles().items()),
        },
    }


def _magnitude(sample: Imu) -> float:
    acc = sample.linear_acceleration
    return math.sqrt(acc.x**2 + acc.y**2 + acc.z**2)


def _first_capture_ts(pcap: Path) -> float:
    """Capture time of the first record in a classic pcap."""
    with open(pcap, "rb") as handle:
        handle.seek(PCAP_GLOBAL_HEADER_SIZE)
        ts_sec, ts_usec = struct.unpack("<II", handle.read(8))
    return float(ts_sec + ts_usec / 1e6)


def _assert_cloud_shape(cloud: PointCloud2, min_points: int) -> None:
    assert cloud.frame_id == "lidar_link"
    points, _ = cloud.as_numpy()
    assert len(points) > min_points
    # Full point format carries per-point deskew offsets within one frame.
    offsets = cloud.offset_times_u32()
    assert offsets is not None
    assert offsets.max() < 150_000_000, "offsets exceed one frame interval"


@pytest.mark.self_hosted
def test_real_capture_replay_publishes_streams(spawn: Spawner) -> None:
    """Replay a real Mid-360 recording: the non-circular wire-format check."""
    binary = _require_binary("mid360_native")
    pcap = get_data("mid360_shake_stairs/mid360_shake_stairs.pcap")
    config = Mid360Config(
        pcap=str(pcap),
        # Paced like the sensor, so a slow subscriber is not flooded; the waits still end on messages, not time.
        replay_rate=1.0,
        multicast_ip=None,
        point_format="full",
    )
    blob = _mid360_launch(config, "/e2e_real")
    with spawn.collect(
        {
            "/e2e_real_lidar": PointCloud2,
            "/e2e_real_imu": Imu,
            "/e2e_real_tf_static": TFMessage,
            "/e2e_real_file_response": File,
        },
        enough={
            "/e2e_real_lidar": 20,
            "/e2e_real_imu": 800,
            "/e2e_real_tf_static": 1,
            "/e2e_real_file_response": 1,
        },
    ) as received:
        spawn(binary, blob)

    clouds = [PointCloud2.lcm_decode(data) for data in received["/e2e_real_lidar"]]
    imus = [Imu.lcm_decode(data) for data in received["/e2e_real_imu"]]
    # Thresholds leave headroom for receive-buffer drops on the big clouds.
    assert len(clouds) >= 20, f"expected >=20 clouds, got {len(clouds)}"
    assert len(imus) >= 800, f"expected >=800 imu samples, got {len(imus)}"
    _assert_cloud_shape(clouds[len(clouds) // 2], min_points=5000)

    # The rig shakes, so single samples spike. The median stays near 1 g.
    magnitudes = sorted(_magnitude(sample) for sample in imus)
    median = magnitudes[len(magnitudes) // 2]
    assert 5.0 < median < 15.0, f"median accel magnitude {median}"
    assert imus[0].orientation_covariance[0] == -1.0
    assert imus[0].frame_id == "imu_link"
    # As a HardwareModule: its USD's static edges on tf_static, and its root.usda announced.
    static = TFMessage.lcm_decode(received["/e2e_real_tf_static"][0])
    assert {(t.frame_id, t.child_frame_id) for t in static.transforms} >= {
        ("lidar_link", "imu_link")
    }
    announced = File.lcm_decode(received["/e2e_real_file_response"][0])
    assert announced.uri == "root.usda" and b"lidar_link" in announced.data

    # Replayed stamps sit on the recording's clock, not the sensor's power-on
    # clock: within the collected window of the first capture record. The offset
    # filter strips delivery latency, so a stamp can sit a few ms before its record.
    capture_start = _first_capture_ts(pcap)
    for msg in (clouds[0], clouds[-1], imus[0], imus[-1]):
        assert -0.1 <= msg.ts - capture_start < 30.0, f"stamp {msg.ts} vs capture {capture_start}"


@pytest.mark.native_e2e
def test_live_loopback_handshake_and_stream(spawn: Spawner, synth_pcap: Path) -> None:
    driver_binary = _require_binary("mid360_native")
    virtual_binary = _require_binary("virtual_mid360")

    virtual_config = VirtualMid360Config(
        pcap=str(synth_pcap),
        # Real time: the driver's stamps are host receive times, so a faster replay would not change what is checked.
        rate=1.0,
        # A positive delay also enables streaming without a handshake. Wait for
        # the driver's request instead, which comes after its receive sockets bind.
        delay=0.0,
        lidar_ip="127.0.0.1",
        host_ip="127.0.0.1",
        mcast_data=SDK_MULTICAST_GROUP,
    )
    virtual_blob = {
        "topics": {},
        "config": virtual_config.to_config_dict(),
        "session": {"id": "pointlio-e2e", "links": []},
    }
    config = Mid360Config(
        host_ip="127.0.0.1",
        lidar_ip="127.0.0.1",
        multicast_ip=None,
        point_format="full",
    )
    driver_blob = _mid360_launch(config, "/e2e_live")

    # Subscribe before either process can publish the finite capture.
    spawned_at = time.time()
    with spawn.collect(
        {"/e2e_live_lidar": PointCloud2, "/e2e_live_imu": Imu},
        enough={"/e2e_live_lidar": 3, "/e2e_live_imu": 120},
    ) as received:
        spawn(driver_binary, driver_blob)
        spawn(virtual_binary, virtual_blob, must_keep_running=False)
    collected_at = time.time()

    clouds = [PointCloud2.lcm_decode(data) for data in received["/e2e_live_lidar"]]
    imus = [Imu.lcm_decode(data) for data in received["/e2e_live_imu"]]
    # Large clouds drop under the default receive buffer, so the IMU packets
    # carry the rate assertion.
    assert len(clouds) >= 3, f"expected >=3 clouds, got {len(clouds)}"
    assert len(imus) >= 120, f"expected >=120 imu samples, got {len(imus)}"
    _assert_cloud_shape(clouds[len(clouds) // 2], min_points=1000)

    # The synthetic capture is a 5 m ring at z ~1 m, so a decode regression
    # in scaling or field layout shows up as broken geometry here.
    points, _ = clouds[len(clouds) // 2].as_numpy()
    radii = sorted(math.hypot(x, y) for x, y, _z in points)
    assert abs(radii[len(radii) // 2] - 5.0) < 0.1, f"median ring radius {radii[len(radii) // 2]}"
    z_values = sorted(z for _x, _y, z in points)
    assert 0.9 < z_values[len(z_values) // 2] < 1.2

    # The synthesized IMU reports exactly 1 g on z.
    sample = imus[len(imus) // 2]
    assert abs(_magnitude(sample) - GRAVITY_MS2) < 1e-3
    assert sample.orientation_covariance[0] == -1.0
    assert sample.frame_id == "imu_link"

    # Live stamps are anchored to the host clock: each lands between spawning and the end of collection.
    for msg in (clouds[-1], imus[-1]):
        assert spawned_at <= msg.ts <= collected_at, (
            f"stamp {msg.ts} outside {spawned_at}..{collected_at}"
        )
