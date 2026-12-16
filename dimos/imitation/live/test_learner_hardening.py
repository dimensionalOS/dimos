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

"""Hardening tests for LiveImitationModule and LiveLearnerServer."""

from __future__ import annotations

from pathlib import Path
import shutil
import socket
import ssl
import subprocess
import threading
import time
from typing import Any

import numpy as np
import pytest

from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.imitation.live.a1z_blueprint import live_imitation_a1z
from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer
import dimos.imitation.live.module as live_module
from dimos.imitation.live.module import LiveImitationModule
from dimos.imitation.live.piper_blueprint import (
    _piper_actor_and_cameras,
    _piper_control,
    live_imitation_piper,
)
from dimos.inference.wire import recv_frame, send_frame
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory


class _RecordingControl:
    def __init__(self, *, reject: bool = False) -> None:
        self.trajectories: list[JointTrajectory] = []
        self.cancelled = 0
        self.reject = reject

    def execute_trajectory(self, trajectory: JointTrajectory) -> TrajectoryExecutionResult:
        self.trajectories.append(trajectory)
        if self.reject:
            return TrajectoryExecutionResult(
                status=TrajectoryExecutionStatus.ESTOPPED, message="rejected"
            )
        return TrajectoryExecutionResult(status=TrajectoryExecutionStatus.ACCEPTED)

    def cancel_trajectory(self) -> TrajectoryCancellationResult:
        self.cancelled += 1
        return TrajectoryCancellationResult(status=TrajectoryCancellationStatus.CANCELLED)

    def list_tasks(self) -> list[str]:
        return ["joint_trajectory"]


class _RejectingControl:
    def __init__(
        self,
        *,
        reject_after: int | None = None,
        reject_status: TrajectoryExecutionStatus = TrajectoryExecutionStatus.ESTOPPED,
    ) -> None:
        self.trajectories: list[JointTrajectory] = []
        self.cancelled = 0
        self.reject_after = reject_after
        self.reject_status = reject_status

    def execute_trajectory(self, trajectory: JointTrajectory) -> TrajectoryExecutionResult:
        if self.reject_after is not None and len(self.trajectories) >= self.reject_after:
            return TrajectoryExecutionResult(
                status=self.reject_status,
                message="coordinator rejected trajectory",
            )
        self.trajectories.append(trajectory)
        return TrajectoryExecutionResult(status=TrajectoryExecutionStatus.ACCEPTED)

    def cancel_trajectory(self) -> TrajectoryCancellationResult:
        self.cancelled += 1
        return TrajectoryCancellationResult(status=TrajectoryCancellationStatus.CANCELLED)

    def list_tasks(self) -> list[str]:
        return ["joint_trajectory"]


def _feed_obs(
    actor: LiveImitationModule,
    joint_names: list[str],
    qpos: list[float],
    *,
    ts: float | None = None,
) -> None:
    stamp = time.time() if ts is None else ts
    actor._on_joint_state(
        JointState(ts=stamp, name=joint_names, position=qpos, velocity=[0.0] * len(qpos))
    )
    frame = np.full((64, 64, 3), 120, dtype=np.uint8)
    actor._on_image("external", Image(data=frame, format=ImageFormat.RGB, ts=time.time()))


def test_pending_upload_flush_deferred_during_rollout_and_resumed_on_ready(
    tmp_path: Path,
) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    actor = LiveImitationModule(
        joint_names=joint_names,
        learner_address="127.0.0.1:9",
        cameras=["external"],
        bounds=[[-2.0, 2.0], [-2.0, 2.0]],
        rate=20.0,
        image_size=32,
        task_config_path=str(tmp_path / "flush_task.json"),
    )
    control = _RecordingControl()
    actor._control = control
    uploaded_ids: list[str] = []

    class _FakeClient:
        def __init__(self) -> None:
            self.connected = True
            self.wire_rtt_ms: float | None = None
            self.info: dict[str, Any] = {"ready": True, "episodes": 1, "autonorm": 1, "status": {}}

        def connect(self, timeout_s: float = 2.0) -> None:
            del timeout_s
            self.connected = True

        def status(self, *, nonblocking: bool = False) -> dict[str, Any]:
            del nonblocking
            return self.info

        def upload_episode(
            self,
            payload: bytes,
            outcome: str,
            *,
            replay_of: int = -1,
            upload_id: str | None = None,
        ) -> dict[str, Any]:
            del payload, outcome, replay_of
            uploaded_ids.append(str(upload_id or ""))
            return {"saved_file": f"{len(uploaded_ids):06d}.hdf5", "episodes": len(uploaded_ids)}

        def close(self) -> None:
            self.connected = False

    actor._client = _FakeClient()  # type: ignore[assignment]
    try:
        spool_one = actor._pending_dir / "ep_000001_a.hdf5"
        spool_one.parent.mkdir(parents=True, exist_ok=True)
        spool_one.write_bytes(b"ep1")
        pending_one = live_module._PendingUpload(
            episode_number=1,
            rows=4,
            replay_of=-1,
            is_full_demo=True,
            payload=b"ep1",
            upload_id="ep_000001_a",
            spool_path=spool_one,
        )
        actor._pending_uploads.append(pending_one)

        for active_phase in ("PRIMING", "POLICY", "REPLAY"):
            actor._phase = active_phase
            actor.get_status()
            actor.connect_learner()
            assert actor._upload_future is None
            assert uploaded_ids == []

        # Returning to READY via mark_failure triggers deferred pending upload immediately.
        actor._phase = "POLICY"
        actor.mark_failure()
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=5.0)
        assert uploaded_ids == ["ep_000001_a"]
        assert len(actor._pending_uploads) == 0

        # Background flush also stops before uploading the next item if a rollout starts mid-queue.
        spool_two = actor._pending_dir / "ep_000002_b.hdf5"
        spool_two.write_bytes(b"ep2")
        actor._pending_uploads.append(
            live_module._PendingUpload(
                episode_number=2,
                rows=4,
                replay_of=-1,
                is_full_demo=True,
                payload=b"ep2",
                upload_id="ep_000002_b",
                spool_path=spool_two,
            )
        )
        actor._phase = "REPLAY"
        actor._flush_pending_uploads_bg()
        assert uploaded_ids == ["ep_000001_a"]
        assert len(actor._pending_uploads) == 1

        # Aborting replay back to READY flushes the deferred pending upload.
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor._last_demo_actions = [np.array([0.02, 0.0], dtype=np.float32)]
        actor._last_demo_number = 1
        actor._phase = "READY"
        actor._upload_future = None
        actor._phase = "REPLAY"
        actor._episode = None
        with actor._state_lock:
            actor._abort_replay_unlocked("Replay aborted: test")
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=5.0)
        assert uploaded_ids == ["ep_000001_a", "ep_000002_b"]
        assert len(actor._pending_uploads) == 0
    finally:
        actor.stop()


def test_replay_aligns_to_start_pose_before_advancing_and_aborts_on_timeout(
    tmp_path: Path,
) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    actor = LiveImitationModule(
        joint_names=joint_names,
        learner_address="127.0.0.1:9",
        cameras=["external"],
        bounds=[[-2.0, 2.0], [-2.0, 2.0]],
        rate=20.0,
        image_size=32,
        task_config_path=str(tmp_path / "replay_align_task.json"),
    )
    control = _RecordingControl()
    actor._control = control
    try:
        demo_actions = [
            np.array([1.0, -0.5], dtype=np.float32),
            np.array([1.05, -0.45], dtype=np.float32),
        ]
        actor._last_demo_actions = [act.copy() for act in demo_actions]
        actor._last_demo_number = 7

        # 1. Far start pose: sends one velocity-scaled align trajectory, holds idx=0, records 0 rows.
        _feed_obs(actor, joint_names, [0.0, 0.0])
        status = actor.replay_last()
        assert status["phase"] == "REPLAY"
        assert actor._replay_aligned is False
        assert actor._replay_idx == 0

        actor._tick()
        assert len(control.trajectories) == 1
        align_traj = control.trajectories[-1]
        assert align_traj.points[-1].time_from_start == pytest.approx(1.0 / 0.8, rel=1e-3)
        assert np.allclose(align_traj.points[-1].positions, [1.0, -0.5], atol=1e-5)
        assert actor._replay_aligned is False
        assert actor._replay_idx == 0
        assert actor._episode is not None
        assert len(actor._episode.rows) == 0
        assert actor._episode.pending is None

        # Mid-motion tick does not re-issue trajectory or record align-wait rows.
        _feed_obs(actor, joint_names, [0.5, -0.25])
        actor._tick()
        assert len(control.trajectories) == 1
        assert actor._replay_idx == 0
        assert len(actor._episode.rows) == 0
        assert actor._episode.pending is None

        # Once within 0.08 rad of first_target, aligns and executes step 0 on the same tick.
        _feed_obs(actor, joint_names, [0.97, -0.48])
        actor._tick()
        assert actor._replay_aligned is True
        assert actor._replay_idx == 1
        assert len(control.trajectories) == 2
        assert actor._episode.pending is not None
        assert np.allclose(actor._episode.pending["command"], [1.0, -0.5], atol=1e-5)
        actor.mark_failure()

        # 2. Already near demo start pose: advances immediately on tick 1 with zero slowdown.
        traj_count_before = len(control.trajectories)
        _feed_obs(actor, joint_names, [0.98, -0.49])
        actor.replay_last()
        actor._tick()
        assert actor._replay_aligned is True
        assert actor._replay_idx == 1
        assert len(control.trajectories) == traj_count_before + 1
        actor.mark_failure()

        # 3. Timeout waiting for alignment aborts replay cleanly back to READY.
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.replay_last()
        actor._tick()
        assert actor._phase == "REPLAY"
        assert actor._replay_align_sent is True
        cancelled_before = control.cancelled
        actor._replay_align_deadline = time.monotonic() - 0.01
        actor._tick()
        assert actor._phase == "READY"
        assert actor._episode is None
        assert actor._replay_of == -1
        assert control.cancelled == cancelled_before + 1
        assert "timed out" in actor.get_status()["message"].lower()
    finally:
        actor.stop()


def test_blueprints_wire_raw_joint_state_and_module_rejects_stale_or_duplicate_ts(
    tmp_path: Path,
) -> None:
    from dimos.core.coordination.blueprints import autoconnect

    solid_a1z = live_imitation_a1z.solidify(choices={"arm": "mock", "camera": "webcam"})
    assert solid_a1z.remapping_map[("LiveImitation", "coordinator_joint_state")] == "joint_state"
    a1z_coord = next(
        atom for atom in solid_a1z.active_blueprints if atom.module.__name__ == "A1ZCoordinator"
    )
    assert a1z_coord.kwargs["publish_joint_state"] is False

    solid_piper = live_imitation_piper.solidify(choices={"arm": "mock", "camera": "webcam"})
    assert solid_piper.remapping_map[("LiveImitation", "coordinator_joint_state")] == "joint_state"
    piper_coord = next(
        atom for atom in solid_piper.active_blueprints if atom.module.__name__ == "PiperCoordinator"
    )
    assert piper_coord.kwargs["publish_joint_state"] is False

    sim_composed = autoconnect(
        _piper_control,
        _piper_actor_and_cameras(simulated=True),
    ).remappings([("LiveImitation", "coordinator_joint_state", "joint_state")])
    solid_sim = sim_composed.solidify(choices={"arm": "mock"})
    assert solid_sim.remapping_map[("LiveImitation", "external_image")] == "color_image"
    assert solid_sim.remapping_map[("LiveImitation", "coordinator_joint_state")] == "joint_state"

    joint_names = ["arm/joint1", "arm/gripper"]
    actor = LiveImitationModule(
        joint_names=joint_names,
        learner_address="127.0.0.1:9",
        cameras=["external"],
        rate=20.0,
        image_size=32,
        max_observation_age_s=0.12,
        task_config_path=str(tmp_path / "stale_ts_task.json"),
    )
    try:
        # Stale message timestamp is rejected outright.
        _feed_obs(actor, joint_names, [0.5, 0.02], ts=time.time() - 5.0)
        assert actor._snapshot() is None

        # Fresh timestamp is accepted.
        first_ts = time.time()
        _feed_obs(actor, joint_names, [0.1, 0.03], ts=first_ts)
        snap = actor._snapshot()
        assert snap is not None
        assert np.allclose(snap["qpos"], [0.1, 0.03])

        # Re-publishing the same timestamp does not refresh freshness or overwrite qpos.
        deadline = time.monotonic() + 0.18
        while time.monotonic() < deadline:
            actor._on_joint_state(
                JointState(ts=first_ts, name=joint_names, position=[0.9, 0.07], velocity=[0.0, 0.0])
            )
            frame = np.full((64, 64, 3), 120, dtype=np.uint8)
            actor._on_image("external", Image(data=frame, format=ImageFormat.RGB, ts=time.time()))
            time.sleep(0.02)
        assert actor._snapshot() is None
        assert np.allclose(actor._qpos, [0.1, 0.03])

        # Split arm + gripper messages: if gripper stops updating while arm keeps reporting, goes stale.
        base_ts = time.time()
        actor._on_joint_state(
            JointState(ts=base_ts, name=["arm/joint1"], position=[0.2], velocity=[0.0])
        )
        actor._on_joint_state(JointState(ts=base_ts, name=["arm/gripper"], position=[0.04]))
        frame = np.full((64, 64, 3), 120, dtype=np.uint8)
        actor._on_image("external", Image(data=frame, format=ImageFormat.RGB, ts=time.time()))
        assert actor._snapshot() is not None

        split_deadline = time.monotonic() + 0.18
        while time.monotonic() < split_deadline:
            actor._on_joint_state(
                JointState(ts=time.time(), name=["arm/joint1"], position=[0.25], velocity=[0.0])
            )
            actor._on_image("external", Image(data=frame, format=ImageFormat.RGB, ts=time.time()))
            time.sleep(0.02)
        assert actor._snapshot() is None

        # Zero timestamp (ts=0.0) continues to be accepted cleanly.
        _feed_obs(actor, joint_names, [0.3, 0.05], ts=0.0)
        snap_zero = actor._snapshot()
        assert snap_zero is not None
        assert np.allclose(snap_zero["qpos"], [0.3, 0.05])
    finally:
        actor.stop()


def test_learner_per_ip_limit_and_cumulative_tls_hello_deadline(tmp_path: Path) -> None:
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "per_ip_run",
            host="127.0.0.1",
            port=0,
            token="hardening-tok",
            max_clients=8,
            hello_timeout_s=5.0,
            device="cpu",
            precision="fp32",
        )
    )
    assert server._peer_ip_limit("127.0.0.1") is None
    assert server._peer_ip_limit("::1") is None
    assert server._peer_ip_limit("::ffff:127.0.0.1") is None
    assert server._peer_ip_limit("203.0.113.10") == 2

    port = server.bind()
    assert server._listener is not None
    real_accept = server._listener.accept
    fake_peers = iter(
        [
            ("203.0.113.10", 40001),
            ("203.0.113.10", 40002),
            ("203.0.113.10", 40003),
            ("203.0.113.11", 40004),
        ]
    )

    class _TaggedListener:
        def __init__(self, inner: socket.socket) -> None:
            self._inner = inner

        def accept(self) -> tuple[socket.socket, tuple[str, int]]:
            accepted_sock, real_addr = real_accept()
            return accepted_sock, next(fake_peers, real_addr)

        def __getattr__(self, attr: str) -> Any:
            return getattr(self._inner, attr)

    server._listener = _TaggedListener(server._listener)  # type: ignore[assignment]
    srv_thread = threading.Thread(target=server.serve, daemon=True)
    srv_thread.start()
    flood_socks: list[socket.socket] = []
    try:
        # 2 idle sockets from 203.0.113.10 fill its per-IP quota (2 of 8 global slots).
        for _ in range(2):
            flood_socks.append(socket.create_connection(("127.0.0.1", port), timeout=2.0))
        wait_deadline = time.monotonic() + 2.0
        while time.monotonic() < wait_deadline:
            with server._clients_lock:
                if server._peer_counts.get("203.0.113.10") == 2:
                    break
            time.sleep(0.01)
        assert server._peer_counts.get("203.0.113.10") == 2

        # 3rd socket from 203.0.113.10 is rejected immediately despite 6 free global slots.
        rejected_sock = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        try:
            rejected_sock.settimeout(0.5)
            started = time.monotonic()
            try:
                closed_immediately = rejected_sock.recv(16) == b""
            except ConnectionResetError:
                closed_immediately = True
            assert closed_immediately is True
            assert time.monotonic() - started < 0.5
        finally:
            rejected_sock.close()

        # Different remote IP (203.0.113.11) can still connect and authenticate cleanly.
        with socket.create_connection(("127.0.0.1", port), timeout=2.0) as other_peer:
            send_frame(
                other_peer,
                {
                    "op": "hello",
                    "token": "hardening-tok",
                    "rate": 20.0,
                    "chunk": 5,
                    "execute": 4,
                    "prefetch": 1,
                    "dim": 2,
                    "image_shape": [16, 16, 3],
                    "bounds": [[-1.0, 1.0], [-1.0, 1.0]],
                    "step": [0.1, 0.1],
                    "accel_limits": [100.0, 100.0],
                    "cameras": ["external"],
                    "joint_names": ["arm/joint1", "arm/joint2"],
                },
            )
            reply, _ = recv_frame(other_peer)
            assert "error" not in reply

        for sock in flood_socks:
            sock.close()
        flood_socks.clear()
        with server._clients_lock:
            threads = list(server._client_threads)
        for handler_thread in threads:
            handler_thread.join(timeout=2.0)
        with server._clients_lock:
            assert server._peer_counts == {}
    finally:
        for sock in flood_socks:
            sock.close()
        server.stop()
        srv_thread.join(timeout=5.0)

    # Cumulative hello_deadline spans both TLS handshake and hello frame read.
    openssl_bin = shutil.which("openssl")
    if openssl_bin is not None:
        cert_path = tmp_path / "server.crt"
        key_path = tmp_path / "server.key"
        subprocess.run(
            [
                openssl_bin,
                "req",
                "-x509",
                "-newkey",
                "rsa:2048",
                "-nodes",
                "-keyout",
                str(key_path),
                "-out",
                str(cert_path),
                "-days",
                "1",
                "-subj",
                "/CN=127.0.0.1",
                "-addext",
                "subjectAltName=IP:127.0.0.1",
            ],
            check=True,
            capture_output=True,
        )
        tls_server = LiveLearnerServer(
            LearnerConfig(
                run_dir=tmp_path / "tls_deadline_run",
                host="127.0.0.1",
                port=0,
                token="tls-tok",
                tls_cert=cert_path,
                tls_key=key_path,
                hello_timeout_s=0.35,
                max_clients=4,
                device="cpu",
                precision="fp32",
            )
        )
        tls_port = tls_server.bind()
        tls_thread = threading.Thread(target=tls_server.serve, daemon=True)
        tls_thread.start()
        try:
            # 1. Slowloris partial TLS ClientHello disconnects within cumulative hello_timeout_s.
            started = time.monotonic()
            with socket.create_connection(("127.0.0.1", tls_port), timeout=2.0) as slow_tls:
                slow_tls.settimeout(0.1)
                # Valid TLS record header advertising 100 bytes of handshake payload, dripped slowly.
                slow_tls.sendall(b"\x16\x03\x01\x00\x64")
                disconnected = False
                while time.monotonic() - started < 1.5:
                    try:
                        slow_tls.sendall(b"\x01")
                    except OSError:
                        disconnected = True
                        break
                    try:
                        if slow_tls.recv(16) == b"":
                            disconnected = True
                            break
                    except TimeoutError:
                        pass
                    except OSError:
                        disconnected = True
                        break
                    time.sleep(0.06)
                elapsed = time.monotonic() - started
                assert disconnected is True
                assert elapsed < 0.9

            # 2. Normal TLS handshake + valid hello still succeeds cleanly under cumulative deadline.
            client_ctx = ssl.create_default_context(cafile=str(cert_path))
            client_ctx.minimum_version = ssl.TLSVersion.TLSv1_2
            raw_client = socket.create_connection(("127.0.0.1", tls_port), timeout=2.0)
            with client_ctx.wrap_socket(raw_client, server_hostname="127.0.0.1") as tls_client:
                send_frame(
                    tls_client,
                    {
                        "op": "hello",
                        "token": "tls-tok",
                        "rate": 20.0,
                        "chunk": 5,
                        "execute": 4,
                        "prefetch": 1,
                        "dim": 2,
                        "image_shape": [16, 16, 3],
                        "bounds": [[-1.0, 1.0], [-1.0, 1.0]],
                        "step": [0.1, 0.1],
                        "accel_limits": [100.0, 100.0],
                        "cameras": ["external"],
                        "joint_names": ["arm/joint1", "arm/joint2"],
                    },
                )
                tls_reply, _ = recv_frame(tls_client)
                assert "error" not in tls_reply
        finally:
            tls_server.stop()
            tls_thread.join(timeout=5.0)


def test_send_target_keeps_measured_boundary_start_and_clamps_only_target(
    tmp_path: Path,
) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    measured_qpos = np.array([2.0, 0.0], dtype=np.float32)
    target_qpos = np.array([2.0, 0.0], dtype=np.float32)
    start_tolerance = 0.05

    class _ToleranceControl(_RecordingControl):
        def execute_trajectory(self, trajectory: JointTrajectory) -> TrajectoryExecutionResult:
            start_positions = trajectory.points[0].positions
            max_err = max(
                abs(start_val - float(meas_val))
                for start_val, meas_val in zip(start_positions, measured_qpos, strict=True)
            )
            if max_err > start_tolerance:
                return TrajectoryExecutionResult(
                    status=TrajectoryExecutionStatus.START_STATE_MISMATCH,
                    message=f"start error {max_err:.3f} > {start_tolerance}",
                )
            return super().execute_trajectory(trajectory)

    actor = LiveImitationModule(
        joint_names=joint_names,
        learner_address="127.0.0.1:9",
        cameras=["external"],
        bounds=[[-2.0, 2.0], [-2.0, 2.0]],
        rate=20.0,
        image_size=32,
        task_config_path=str(tmp_path / "send_target_boundary.json"),
    )
    control = _ToleranceControl()
    actor._control = control
    try:
        sent = actor._send_target(measured_qpos, target_qpos)
        assert sent is not None
        assert len(control.trajectories) == 1
        traj = control.trajectories[0]
        assert traj.points[0].positions == pytest.approx([2.0, 0.0])
        assert traj.points[1].positions == pytest.approx([1.94, 0.0])
        assert sent == pytest.approx(np.array([1.94, 0.0], dtype=np.float32))
    finally:
        actor.stop()


def test_replay_aborts_cleanly_when_coordinator_rejects_trajectory(tmp_path: Path) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    actor = LiveImitationModule(
        joint_names=joint_names,
        learner_address="127.0.0.1:1",
        cameras=["external"],
        bounds=[[-2.0, 2.0], [-2.0, 2.0]],
        max_step=[0.2, 0.2],
        accel_limits=[300.0, 300.0],
        rate=20.0,
        chunk=5,
        execute=4,
        prefetch=1,
        image_size=32,
        task_config_path=str(tmp_path / "replay_reject_task.json"),
    )
    try:
        demo_actions = [
            np.array([0.05, -0.02], dtype=np.float32),
            np.array([0.10, -0.04], dtype=np.float32),
            np.array([0.15, -0.06], dtype=np.float32),
        ]
        actor._last_demo_actions = [action.copy() for action in demo_actions]
        actor._last_demo_number = 1

        # Case 1: coordinator rejects the very first replay command.
        reject_immediately = _RejectingControl(reject_after=0)
        actor._control = reject_immediately
        _feed_obs(actor, joint_names, [0.0, 0.0])
        status = actor.replay_last()
        assert status["phase"] == "REPLAY"
        episode_first = actor._episode
        assert episode_first is not None
        assert actor._replay_idx == 0

        actor._tick()

        assert actor._replay_idx == 0
        assert episode_first.pending is None
        assert episode_first.rows == []
        assert actor._episode is None
        assert actor._phase == "READY"
        assert actor._replay_of == -1
        assert reject_immediately.cancelled == 1
        assert "rejected" in actor.get_status()["message"].lower()

        # Case 2: first replay command is accepted, second is rejected (start state unavailable).
        reject_on_second = _RejectingControl(
            reject_after=1,
            reject_status=TrajectoryExecutionStatus.START_STATE_UNAVAILABLE,
        )
        actor._control = reject_on_second
        _feed_obs(actor, joint_names, [0.0, 0.0])
        status = actor.replay_last()
        assert status["phase"] == "REPLAY"
        episode_second = actor._episode
        assert episode_second is not None

        actor._tick()
        assert actor._replay_idx == 1
        assert actor._phase == "REPLAY"
        assert len(reject_on_second.trajectories) == 1

        time.sleep(0.055)
        _feed_obs(actor, joint_names, [0.05, -0.02])
        actor._tick()

        assert actor._replay_idx == 1
        assert episode_second.pending is None
        assert len(episode_second.rows) == 1
        assert np.allclose(episode_second.rows[0]["action"], demo_actions[0])
        assert actor._episode is None
        assert actor._phase == "READY"
        assert actor._replay_of == -1
        assert reject_on_second.cancelled == 1
        assert "rejected" in actor.get_status()["message"].lower()

        # Calling mark_success after an aborted replay must not enqueue any broken episode.
        after_save = actor.mark_success()
        assert after_save["phase"] == "READY"
        assert after_save["pending_uploads"] == 0
        assert actor._saved_history == []
    finally:
        actor.stop()
