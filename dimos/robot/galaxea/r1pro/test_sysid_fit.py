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

"""Offline acceptance tests using Rust-recorder-compatible MCAP channels."""

from __future__ import annotations

from collections import Counter
import json
import math
from pathlib import Path
import subprocess
import sys
from typing import Any

from mcap.writer import CompressionType, Writer
import numpy as np
import pytest
from scipy.signal import cont2discrete, dlsim

from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.robot.galaxea.r1pro import sysid_fit as fit
from dimos.robot.galaxea.r1pro.sysid import TRIALS, UPPER

WALL = 1_750_000_000_000_000_000
MONO = 987_654_321_000
TAU, DEADBAND, DECEL, WN, ZETA = 0.12, 0.04, 1.8, 15.0, 0.55
DT, GAIN, RX_AGE_NS = 0.005, 0.86, 9_000_000


class Capture:
    def __init__(self) -> None:
        self.events: list[dict[str, Any]] = []

    def add(self, t: float, direction: str, topic: str, values: dict[str, Any]) -> None:
        offset = round(t * 1e9)
        self.events.append(
            {
                "schema": 1,
                "direction": direction,
                "topic": topic,
                "monotonic_ns": MONO + offset,
                "unix_ns": WALL + offset,
                "header_ns": WALL + offset - (RX_AGE_NS if direction == "rx" else 0),
                "values": values,
            }
        )

    def ordered(self) -> list[dict[str, Any]]:
        return [
            {**event, "seq": i + (i >= 18)}
            for i, event in enumerate(sorted(self.events, key=lambda e: e["monotonic_ns"]))
        ]

    def chassis(
        self, *, start: float, axis: int = 0, delay: float = 0.025, ramp: bool = False
    ) -> None:
        duration = 2.0 if ramp else 1.5
        t = np.round(np.arange(-0.3, duration + 0.65, DT), 6)
        u = np.where(t < 0.0, 0, np.where(t < duration, 0.01 + 0.045 * t if ramp else 0.5, 0))
        if axis == 1:
            u = -u
        delayed_ticks = round(delay / DT)
        ud = np.roll(u, delayed_ticks)
        if delayed_ticks:
            ud[:delayed_ticks] = 0
        y = 0.0
        for i, (ti, cmd) in enumerate(zip(t, u, strict=True)):
            if i and 0 <= t[i - 1] - delay < duration - 1e-8:
                target = GAIN * np.sign(ud[i - 1]) * max(abs(ud[i - 1]) - DEADBAND, 0)
                y = target + (y - target) * math.exp(-DT / TAU)
            elif i and ti >= duration + delay:
                y = math.copysign(max(0, abs(y) - DECEL * DT), y)
            if i % 4 == 0:
                a = [0.0, 0.0, 0.0]
                a[axis] = float(cmd)
                self.add(start + ti, "tx", fit.BASE_TX, _twist(a))
            if i % 2 == 0:
                a = [0.0, 0.0, 0.0]
                a[axis] = y
                self.add(start + ti, "rx", fit.BASE_RX, _twist(a))

    def upper(self, case: str, *, start: float, delay: float = 0.025, speed: float = 10.0) -> None:
        trial = TRIALS[case]
        q0 = (0.0,) * 18
        grid = np.round(np.arange(-0.3, trial.duration + 0.16, DT), 6)
        tx = [trial.position(float(t), q0) for t in grid[::4]]
        u = np.repeat(np.array(tx), 4, axis=0)[: len(grid)]
        shift = round(delay / DT)
        delayed = np.roll(u, shift, axis=0)
        if shift:
            delayed[:shift] = 0
        if trial.kind == "pose":
            # Constant bias/effort in the steady pose. Motion models are not
            # fitted to the pose approach.
            positions = delayed - 0.013
        else:
            a = np.array([[0, 1], [-(WN**2), -2 * ZETA * WN]])
            plant = cont2discrete(
                (a, np.array([[0], [WN**2]]), np.array([[1, 0]]), np.zeros((1, 1))), DT
            )
            _, y, _ = dlsim(plant, delayed[:, trial.axis])
            positions = np.zeros_like(delayed)
            positions[:, trial.axis] = y[:, 0]
        for i, t in enumerate(grid):
            for part, (a, b) in fit.PARTS.items():
                if i % 4 == 0 and 0 <= t < trial.duration:
                    self.add(
                        start + t,
                        "tx",
                        f"/motion_target/target_joint_state_{part}",
                        {
                            "position": list(u[i, a:b]),
                            "velocity": [speed] * (b - a),
                            "effort": [0.0],
                        },
                    )
                if i % 2 == 0:
                    self.add(
                        start + t,
                        "rx",
                        f"/hdas/feedback_{part}",
                        {
                            "position": list(positions[i, a:b]),
                            "effort": [float(j + 1) for j in range(a, b)],
                        },
                    )


def _twist(v: list[float]) -> dict[str, list[float]]:
    return {"linear": [v[0], v[1], 0.0], "angular": [0.0, 0.0, v[2]]}


def _write_mcap(path: Path, records: list[tuple[str, int, Any]], *, corrupt: bool = False) -> None:
    # Mirror rust_cli_recorder.make_plan + rust/src/store/mcap.rs:
    # stream names, schema ID 0, LCM-encoded bytes, metadata and Zstd chunks.
    with path.open("wb") as dest:
        writer = Writer(dest, compression=CompressionType.ZSTD, enable_crcs=True)
        writer.start(profile="dimos", library="dimos-memory-recorder")
        channels = {}
        for i, (name, kind) in enumerate(fit.STREAM_TYPES.items()):
            channels[name] = writer.register_channel(
                name,
                "lcm",
                0,
                {
                    "dimos.payload_type": f"{kind.__module__}.{kind.__qualname__}",
                    "dimos.stream_name": name,
                    "dimos.port": f"stream_{i}",
                    "dimos.observation_time": "publish_time",
                },
            )
        seq: Counter[str] = Counter()
        for name, ts, message in records:
            writer.add_message(channels[name], ts, message.lcm_encode(), ts - 1_000_000, seq[name])
            seq[name] += 1
        if corrupt:
            writer.add_message(channels[fit.DIAGNOSTICS], WALL, b"not an LCM String", WALL)
            writer.add_message(channels["imu_torso"], WALL, b"not an LCM Imu", WALL)
        writer.finish()


def _messages(events: list[dict[str, Any]]) -> list[tuple[str, int, Any]]:
    # Recorder reception order need not equal the diagnostic monotonic clock.
    return [(fit.DIAGNOSTICS, e["unix_ns"] + 12_000_000, String(json.dumps(e))) for e in events]


@pytest.fixture(scope="module")
def capture(tmp_path_factory):
    log = Capture()
    for i in range(3):
        log.chassis(start=1 + i * 3, axis=i)
    log.chassis(start=10, ramp=True)
    for i, axis in enumerate(("torso-j2", "shoulder", "elbow", "wrist")):
        log.upper(f"{axis}:step:0.1", start=14 + 3 * i)
    log.upper("elbow:chirp", start=26)
    for i, case in enumerate(("zero", "arms-forward", "torso-bent")):
        log.upper(case, start=34 + 5 * i)
    events = log.ordered()
    events[15]["header_ns"] = events[15]["unix_ns"] + 20_000_000  # deliberate future stamp
    path = tmp_path_factory.mktemp("sysid") / "memory.mcap"
    fallback = [
        ("joint_state", WALL, JointState(ts=WALL / 1e9, name=list(UPPER), position=[0.0] * 18)),
        ("odometry", WALL, Odometry(ts=WALL / 1e9)),
        ("imu_chassis", WALL, Imu(ts=WALL / 1e9, linear_acceleration=Vector3(1, 2, 3))),
        ("imu_torso", WALL, Imu(ts=WALL / 1e9)),
    ]
    _write_mcap(path, [*_messages(events[::-1]), *fallback], corrupt=True)
    return path, events


@pytest.fixture(scope="module")
def report(capture):
    return fit.analyze_file(capture[0])


def test_rust_wire_decode_and_audit(capture, report):
    recording = fit.read_recording(capture[0])
    assert recording.events[0].seq == 0
    assert [e.monotonic_ns for e in recording.events] == sorted(
        e.monotonic_ns for e in recording.events
    )
    imu = recording.fallback["imu_chassis"][0].message
    joint_state = recording.fallback["joint_state"][0].message
    assert isinstance(imu, Imu) and imu.linear_acceleration.z == 3
    assert recording.fallback["imu_torso"][0].message.ts == pytest.approx(WALL / 1e9)
    assert isinstance(joint_state, JointState) and joint_state.name == list(UPPER)
    assert recording.fallback["odometry"][0].publish_time_ns == WALL - 1_000_000
    audit = report["quality"]
    assert audit["channel_counts"][fit.DIAGNOSTICS] == len(capture[1]) + 1
    assert audit["decoded_counts"][fit.DIAGNOSTICS] == len(capture[1])
    assert audit["corrupt_counts"] == {fit.DIAGNOSTICS: 1, "imu_torso": 1}
    assert audit["seq_gaps"] == [{"first": 18, "last": 18}]
    assert audit["seq_missing"] == 1
    tx = audit["raw_streams"][f"tx {fit.BASE_TX}"]
    rx = audit["raw_streams"][f"rx {fit.BASE_RX}"]
    assert tx["hz"] == pytest.approx(50)
    assert rx["hz"] == pytest.approx(100)
    assert rx["jitter_ms"] == pytest.approx(0)
    assert rx["header_age_ms"]["median"] == 9
    assert sum(s["future_headers"] for s in audit["raw_streams"].values()) == 1
    assert any("seq gaps" in w for w in audit["warnings"])


def test_chassis_params_and_end_to_end_latency(report):
    for axis, data in report["chassis"].items():
        trial = data["fits"][0]
        assert trial["waveform"] == "step"
        assert trial["model_dead_time"] == pytest.approx({"ms": 25.0, "ticks_50hz": 1.25}, abs=0.7)
        assert trial["tau_s"] == pytest.approx(TAU, abs=0.008)
        assert trial["bw_hz"] == pytest.approx(1 / (math.tau * TAU), rel=0.06)
        assert trial["steady_state_gain"] == pytest.approx(GAIN * (0.5 - DEADBAND) / 0.5, abs=0.02)
        onset = trial["step_onset"]
        assert onset["tx_to_callback_onset"]["ms"] == pytest.approx(25, abs=7)
        assert onset["rx_header_to_callback_proxy"]["ms"] == 9
        assert onset["tx_to_source_onset_proxy"]["ms"] == pytest.approx(
            onset["tx_to_callback_onset"]["ms"] - 9
        )
        assert trial["cross_correlation"]["ms"] == pytest.approx(25, abs=18)
        key = "decel_rad_s2" if axis == "wz" else "decel_mps2"
        assert data["coasts"][0][key] == pytest.approx(DECEL, abs=0.04)
    ramp = report["chassis"]["vx"]["ramps"][0]
    assert ramp["delay_from_step_calibration"]
    assert ramp["deadband_mps"] == pytest.approx(DEADBAND, abs=0.003)
    dr = report["sim2real_recommendations"]["latency"]
    assert dr["action_delay_ticks_50hz"] == [1, 2]
    assert dr["measured_delay_ge_30ms"] is False
    assert dr["measured_delay_ge_40ms"] is False


def test_upper_step_chirp_and_gravity_params(report):
    for data in report["upper_body"].values():
        step = data["fits"][0]
        assert step["waveform"] == "step"
        assert step["model_dead_time"]["ms"] == pytest.approx(25.0, abs=0.5)
        assert step["step_onset"]["tx_to_callback_onset"]["ms"] == pytest.approx(25, abs=10)
        assert (
            step["cross_correlation"]["ms"] > step["model_dead_time"]["ms"]
        )  # dynamics contribute phase lag
        assert step["wn_rad_s"] == pytest.approx(WN, rel=0.025)
        assert step["zeta"] == pytest.approx(ZETA, abs=0.025)
        assert step["bw_hz"] > 0
        assert step["model_overshoot_pct"] == pytest.approx(12.63, abs=0.3)
        assert 0.3 < step["model_settling_time_s"] < 0.6
    (chirp,) = [
        trial for trial in report["upper_body"]["elbow"]["fits"] if trial["waveform"] == "chirp"
    ]
    assert chirp["model_dead_time"]["ms"] == pytest.approx(25.0, abs=1)
    assert chirp["wn_rad_s"] == pytest.approx(WN, rel=0.025)
    assert chirp["zeta"] == pytest.approx(ZETA, abs=0.025)
    assert chirp["cross_correlation"]["coefficient"] > 0.25
    assert [s["pose"] for s in report["gravity_holds"]] == ["zero", "arms-forward", "torso-bent"]
    for hold in report["gravity_holds"]:
        assert len(hold["joints"]) == 18
        shoulder = hold["joints"][UPPER[4]]
        assert shoulder["droop_rad"]["median"] == pytest.approx(0.013)
        assert shoulder["vendor_effort"]["mean"] == 5
    assert {s["kind"] for s in report["segments"]} == {"chassis", "upper_body", "gravity_hold"}


@pytest.mark.parametrize(
    ("delay", "ge30", "ge40"), [(0.03, True, False), (0.04, True, True), (0.055, True, True)]
)
def test_delay_flags_at_threshold(tmp_path, delay, ge30, ge40):
    log = Capture()
    log.chassis(start=1.0, delay=delay)
    path = tmp_path / "memory.mcap"
    _write_mcap(path, _messages(log.ordered()))
    data = fit.analyze_file(path)["sim2real_recommendations"]["latency"]
    assert data["model_dead_time_ms"] == pytest.approx([delay * 1000] * 2, abs=0.01)
    assert data["measured_delay_ge_30ms"] is ge30
    assert data["measured_delay_ge_40ms"] is ge40


def test_jsonl_window_and_cli(tmp_path, capture):
    source = tmp_path / "events.jsonl"
    source.write_text("\n".join(map(json.dumps, capture[1][::-1])) + "\n{bad json}\n")
    out, md = tmp_path / "report.json", tmp_path / "report.md"
    subprocess.run(
        [
            sys.executable,
            "-m",
            fit.__name__,
            str(source),
            "--out",
            str(out),
            "--markdown",
            str(md),
            "--window",
            "0",
            "2.8",
        ],
        check=True,
    )
    data = json.loads(out.read_text())
    assert data["quality"]["corrupt_counts"] == {fit.DIAGNOSTICS: 1}
    assert len(data["segments"]) == 1
    assert data["segments"][0]["axes"] == ["vx"]
    assert data["upper_body"]["torso-j2"]["fits"] == []
    assert "≥40 ms: no" in md.read_text()
    assert "Dead time" in md.read_text()


def test_fallback_is_not_a_raw_latency_measurement(tmp_path):
    log = Capture()
    log.chassis(start=1.0)
    log.upper("wrist:step:0.1", start=4)
    events = log.ordered()
    records = _messages([e for e in events if e["direction"] == "tx"])
    for e in events:
        if e["direction"] != "rx":
            continue
        stamp = e["unix_ns"]
        if e["topic"] == fit.BASE_RX:
            vx = e["values"]["linear"][0]
            records.append(
                (
                    "odometry",
                    stamp + 8_000_000,
                    Odometry(ts=stamp / 1e9, twist=Twist(Vector3(vx, 0, 0))),
                )
            )
        elif e["topic"] == "/hdas/feedback_arm_left":
            records.append(
                (
                    "joint_state",
                    stamp + 8_000_000,
                    JointState(
                        ts=stamp / 1e9, name=list(UPPER[4:11]), position=e["values"]["position"]
                    ),
                )
            )
    path = tmp_path / "fallback.mcap"
    _write_mcap(path, records)
    data = fit.analyze_file(path)
    for trial, stream in (
        (data["chassis"]["vx"]["fits"][0], "odometry"),
        (data["upper_body"]["wrist"]["fits"][0], "joint_state"),
    ):
        assert trial["rx_source"] == f"{stream}_recorder_clock"
        assert "step_onset" not in trial
        assert "cross_correlation" not in trial
    assert data["sim2real_recommendations"]["latency"]["model_dead_time_ms"] is None
    assert any("imu_chassis: missing" in w for w in data["quality"]["warnings"])


def test_nonlinear_speed_cap_flag(tmp_path):
    log = Capture()
    log.upper("shoulder:chirp", start=1, speed=0.50)
    source = tmp_path / "saturation.mcap"
    _write_mcap(source, _messages(log.ordered()))
    report = fit.analyze_file(source)
    trial = report["upper_body"]["shoulder"]["fits"][0]
    assert "possible_tracking_speed_saturation" in trial["flags"]
    assert report["sim2real_recommendations"]["latency"]["model_dead_time_ms"] is None


@pytest.mark.parametrize("damage", ["header", "zstd"])
def test_corrupt_container_reports_warnings(tmp_path, damage):
    source = tmp_path / "broken.mcap"
    if damage == "header":
        source.write_bytes(b"broken MCAP")
    else:
        log = Capture()
        log.chassis(start=1.0)
        _write_mcap(source, _messages(log.ordered()))
        compressed = source.read_bytes()
        magic = bytes.fromhex("28 b5 2f fd")
        assert magic in compressed
        source.write_bytes(compressed.replace(magic, b"BAD!", 1))
    report = fit.analyze_file(source)
    assert any("MCAP read failed" in w for w in report["quality"]["warnings"])
    assert report["segments"] == []
    assert report["sim2real_recommendations"]["latency"]["measured_delay_ge_40ms"] is None
