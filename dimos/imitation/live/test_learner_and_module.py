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

from __future__ import annotations

from concurrent.futures import Future
import json
import os
from pathlib import Path
import select
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time

import numpy as np
from pydantic import ValidationError
import pytest
from typer.testing import CliRunner

from dimos.cli.commands.imitation import imitation_app
from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.imitation.live.blueprints import (
    _piper_actor_and_cameras,
    live_imitation_a1z,
    live_imitation_piper,
)
from dimos.imitation.live.cli import _dispatch_key, _toggle_gui_setup_step
import dimos.imitation.live.client as live_client
from dimos.imitation.live.episode import EpisodeRecorder, load_episode
from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer, train_offline
import dimos.imitation.live.module as live_module
from dimos.imitation.live.module import LiveImitationConfig, LiveImitationModule
import dimos.inference.wire as live_wire
from dimos.inference.wire import recv_frame, send_frame
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory


class _FakeControl:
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


class _FakeFloat:
    def __init__(self) -> None:
        self.events: list[bool] = []

    def set_gravity_float(self, enabled: bool) -> bool:
        self.events.append(bool(enabled))
        return bool(enabled)


def _feed_obs(module: LiveImitationModule, joint_names: list[str], qpos: list[float]) -> None:
    module._on_joint_state(
        JointState(ts=time.time(), name=joint_names, position=qpos, velocity=[0.0] * len(qpos))
    )
    frame = np.full((64, 64, 3), 120, dtype=np.uint8)
    module._on_image("external", Image(data=frame, format=ImageFormat.RGB, ts=time.time()))


def test_end_to_end_collect_autonorm_train_finetune_and_rollout(tmp_path: Path) -> None:
    run_dir = tmp_path / "run_a"
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=run_dir,
            host="127.0.0.1",
            port=0,
            token="test-tok",
            autonorm=1,
            batch=5,
            micro=3,
            updates=1,
            candidates=8,
            replay_weight=2,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    actor: LiveImitationModule | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        joint_names = ["arm/joint1", "arm/joint2", "arm/gripper"]
        actor = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            token="test-tok",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0], [0.0, 0.1]],
            max_step=[0.2, 0.2, 0.02],
            accel_limits=[300.0, 300.0, 40.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=1,
            image_size=32,
            reset_duration_s=0.05,
            task_config_path=str(tmp_path / "task.json"),
        )
        fake_control = _FakeControl()
        fake_float = _FakeFloat()
        actor._control = fake_control
        actor._gravity_float = fake_float

        actor.connect_learner()
        _feed_obs(actor, joint_names, [0.0, 0.0, 0.05])
        actor.save_reset_pose()
        actor.set_crop("external", 0, 0, 64)
        saved_cfg = Path(actor.save_task_config())
        assert saved_cfg.is_file()
        assert len(actor.get_preview_jpeg(128)) > 100
        assert len(actor.get_setup_preview_jpeg("external", 128)) > 100
        actor.adjust_crop("external", dx=4, dy=4, dsize=-8)

        # 1. Collect one human demo -> triggers autonorm=1 and starts live training (including partial microbatch).
        st = actor.start_episode("human")
        assert st["phase"] == "HUMAN"
        with pytest.raises(RuntimeError, match="cannot reset"):
            actor.go_reset()
        for step in range(12):
            _feed_obs(actor, joint_names, [step * 0.03, -step * 0.02, 0.05])
            actor._tick()
            time.sleep(0.055)
        st = actor.mark_success()
        assert st["phase"] == "READY"
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=30.0)
        # Model initialization + warmup now runs asynchronously on a background thread.
        ready_deadline = time.monotonic() + 30.0
        while time.monotonic() < ready_deadline:
            st = actor.get_status()
            if st["learner_ready"]:
                break
            time.sleep(0.05)
        assert st["learner_ready"] is True
        assert st["learner_episodes"] == 1
        assert st["has_replay"] is True

        # 2. Record a hands-free replay of the demo.
        _feed_obs(actor, joint_names, [0.0, 0.0, 0.05])
        st = actor.replay_last()
        assert st["phase"] == "REPLAY"
        for _ in range(3):
            _feed_obs(actor, joint_names, [0.1, -0.05, 0.05])
            actor._tick()
            time.sleep(0.055)
        actor.mark_success()
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=30.0)
        st = actor.get_status()
        assert st["learner_episodes"] == 2
        assert len(fake_control.trajectories) >= 3

        # 3. Roll out the live policy, intervene (takeover), hand back, and save.
        _feed_obs(actor, joint_names, [0.0, 0.0, 0.05])
        st = actor.start_episode("policy")
        assert st["phase"] == "PRIMING"
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            _feed_obs(actor, joint_names, [0.0, 0.0, 0.05])
            actor._tick()
            if actor.get_status()["phase"] == "POLICY":
                break
            time.sleep(0.05)
        assert actor.get_status()["phase"] == "POLICY"
        _feed_obs(actor, joint_names, [0.02, -0.01, 0.05])
        actor._tick()
        assert _dispatch_key(actor, "1", "1", actor.get_status())
        assert actor.get_status()["phase"] == "HUMAN"
        _feed_obs(actor, joint_names, [0.04, -0.02, 0.05])
        actor._tick()
        assert _dispatch_key(actor, "1", "1", actor.get_status())
        assert actor.get_status()["phase"] == "PRIMING"
        assert _dispatch_key(actor, "3", "1", actor.get_status())
        assert actor.get_status()["phase"] == "READY"
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=15.0)
        assert actor.get_status()["learner_episodes"] == 3
        assert _dispatch_key(actor, "x", "1", actor.get_status())
        assert actor.get_status()["learner_episodes"] == 2
        assert not (run_dir / "episodes" / "000002.hdf5").exists()

        # Reset stays MOVING until reset_duration_s elapses, then returns to READY.
        assert actor.go_reset()["phase"] == "MOVING"
        time.sleep(0.07)
        assert actor.get_status()["phase"] == "READY"
        assert fake_float.events == [True, False, True, False]
    finally:
        if actor is not None:
            actor.stop()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)

    assert (run_dir / "checkpoint.pt").is_file()

    # 4. Offline fine-tuning from the saved checkpoint onto a new run directory.
    run_ft = tmp_path / "run_finetune"
    (run_ft / "episodes").mkdir(parents=True)
    for name in ("spec.json", "norm.json", "episodes.jsonl"):
        (run_ft / name).write_text((run_dir / name).read_text(encoding="utf-8"), encoding="utf-8")
    for ep_file in (run_dir / "episodes").glob("*.hdf5"):
        (run_ft / "episodes" / ep_file.name).write_bytes(ep_file.read_bytes())

    stats = train_offline(
        LearnerConfig(
            run_dir=run_ft,
            batch=4,
            micro=4,
            replay_weight=2,
            device="cpu",
            precision="fp32",
            init_checkpoint=run_dir / "checkpoint.pt",
        ),
        steps=2,
        log_every=1,
        save_every_steps=2,
    )
    assert stats["updates"] == 2
    assert (run_ft / "checkpoint.pt").is_file()


def test_live_imitation_piper_blueprint_solidifies_and_cli_help() -> None:
    bp = live_imitation_piper.solidify(choices={"arm": "mock", "camera": "webcam"})
    module_names = {atom.module.__name__ for atom in bp.active_blueprints}
    assert "LiveImitationModule" in module_names
    assert "PiperCoordinator" in module_names
    piper_actor_atom = next(
        atom for atom in bp.active_blueprints if atom.module is LiveImitationModule
    )
    assert piper_actor_atom.kwargs["cameras"] == ["external"]

    bp_a1z = live_imitation_a1z.solidify(choices={"arm": "mock", "camera": "dual-v4l2"})
    a1z_names = {atom.module.__name__ for atom in bp_a1z.active_blueprints}
    assert "LiveImitationModule" in a1z_names
    assert "A1ZCoordinator" in a1z_names
    a1z_dual_atom = next(
        atom for atom in bp_a1z.active_blueprints if atom.module is LiveImitationModule
    )
    assert a1z_dual_atom.kwargs["cameras"] == ["external", "wrist"]

    bp_a1z_single = live_imitation_a1z.solidify(choices={"arm": "mock", "camera": "webcam"})
    a1z_single_atom = next(
        atom for atom in bp_a1z_single.active_blueprints if atom.module is LiveImitationModule
    )
    assert a1z_single_atom.kwargs["cameras"] == ["external"]

    result = CliRunner().invoke(imitation_app, ["live", "--help"])
    assert result.exit_code == 0, result.output
    for sub in ("learner", "train", "clean", "control"):
        assert sub in result.output


def test_wire_rejects_unpermitted_or_oversized_arrays() -> None:
    left, right = socket.socketpair()
    try:
        raw_header = json.dumps(
            {"op": "hello", "_arrays": {"huge": ["uint8", [1024 * 1024 * 1024]]}}
        ).encode("utf-8")
        left.sendall(struct.pack(">I", len(raw_header)) + raw_header)
        with pytest.raises(ValueError, match="not permitted"):
            recv_frame(right, allow_arrays=False)
    finally:
        left.close()
        right.close()

    left2, right2 = socket.socketpair()
    try:
        raw_header = json.dumps(
            {"op": "episode", "_arrays": {"huge": ["uint8", [1024 * 1024 * 1024]]}}
        ).encode("utf-8")
        left2.sendall(struct.pack(">I", len(raw_header)) + raw_header)
        with pytest.raises(ValueError, match="exceeds maximum"):
            recv_frame(right2, max_array_bytes=1024)
    finally:
        left2.close()
        right2.close()


def test_learner_checks_joint_order_security_and_idle_peers(tmp_path: Path) -> None:
    # Plaintext token on non-loopback host is rejected by default.
    with pytest.raises(ValueError, match="unencrypted non-loopback"):
        LiveLearnerServer(
            LearnerConfig(run_dir=tmp_path / "sec", host="0.0.0.0", port=0, token="secret")
        )

    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "order",
            host="127.0.0.1",
            port=0,
            token="tok",
            hello_timeout_s=0.15,
            max_clients=2,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        # Idle unauthenticated client is disconnected after hello_timeout_s.
        idle_sock = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        try:
            idle_sock.settimeout(1.0)
            assert idle_sock.recv(16) == b""
        finally:
            idle_sock.close()

        # First actor establishes spec with ordered joint_names.
        base_hello = {
            "op": "hello",
            "token": "tok",
            "rate": 20.0,
            "chunk": 5,
            "execute": 4,
            "prefetch": 1,
            "dim": 2,
            "image_shape": [32, 32, 3],
            "bounds": [[-1.0, 1.0], [-1.0, 1.0]],
            "step": [0.1, 0.1],
            "accel_limits": [100.0, 100.0],
            "cameras": ["external"],
            "joint_names": ["arm/joint1", "arm/joint2"],
        }
        with socket.create_connection(("127.0.0.1", port), timeout=2.0) as client_a:
            send_frame(client_a, base_hello)
            reply_a, _ = recv_frame(client_a)
            assert "error" not in reply_a

        with server._clients_lock:
            closing_threads = list(server._client_threads)
        for closing_thread in closing_threads:
            closing_thread.join(timeout=2.0)

        # Second actor with swapped joint_names is rejected despite identical bounds/limits.
        swapped_hello = {**base_hello, "joint_names": ["arm/joint2", "arm/joint1"]}
        with socket.create_connection(("127.0.0.1", port), timeout=2.0) as client_b:
            send_frame(client_b, swapped_hello)
            reply_b, _ = recv_frame(client_b)
            assert "error" in reply_b
    finally:
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_actor_pending_upload_undo_prefetch_zero_and_fallback_safety(tmp_path: Path) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    # Remote token over plaintext TCP is rejected by default.
    remote_actor = LiveImitationModule(
        joint_names=joint_names,
        learner_address="192.0.2.10:8299",
        token="secret",
        cameras=["external"],
        task_config_path=str(tmp_path / "remote_task.json"),
    )
    try:
        with pytest.raises(ValueError, match="unencrypted remote"):
            remote_actor.connect_learner()
        # Setup float preview explicitly rejects when GravityFloatSpec is unavailable.
        with pytest.raises(RuntimeError, match="GravityFloatSpec"):
            remote_actor.set_float_preview(True)
    finally:
        remote_actor.stop()

    # Start a live learner to verify pending upload preservation + identity-checked undo.
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "undo_run",
            host="127.0.0.1",
            port=0,
            autonorm=5,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    actor: LiveImitationModule | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        actor = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0]],
            max_step=[0.2, 0.2],
            accel_limits=[300.0, 300.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=0,
            image_size=32,
            task_config_path=str(tmp_path / "task.json"),
        )
        fake_control = _FakeControl()
        actor._control = fake_control
        actor.connect_learner()

        # Upload episode A successfully.
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        for step in range(4):
            _feed_obs(actor, joint_names, [step * 0.05, 0.0])
            actor._tick()
            time.sleep(0.055)
        actor.mark_success()
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=15.0)
        assert actor.get_status()["learner_episodes"] == 1
        assert actor.get_status()["pending_uploads"] == 0

        # Simulate learner outage during episode B upload -> B stays pending locally.
        actor._client.close()
        original_connect = actor._client.connect
        actor._client.connect = lambda timeout_s=2.0: (_ for _ in ()).throw(OSError("offline"))  # type: ignore[method-assign]
        _feed_obs(actor, joint_names, [0.1, 0.0])
        actor.start_episode("human")
        for step in range(4):
            _feed_obs(actor, joint_names, [0.1 + step * 0.05, 0.0])
            actor._tick()
            time.sleep(0.055)
        actor.mark_success()
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=15.0)
        assert actor.get_status()["pending_uploads"] == 1
        spooled_files = list((tmp_path / "pending_uploads_task").glob("*.hdf5"))
        assert len(spooled_files) == 1

        # Restore connectivity and undo B -> must remove pending B WITHOUT deleting A on learner!
        actor._client.connect = original_connect  # type: ignore[method-assign]
        undo_status = actor.discard_last_saved()
        assert undo_status["pending_uploads"] == 0
        assert not spooled_files[0].exists()
        assert actor.get_status()["learner_episodes"] == 1

        # Verify fallback on failed inflight cancels trajectory, clears _committed, and does NOT move.
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        actor._phase = "POLICY"
        actor._committed.append(np.array([0.05, 0.0], dtype=np.float32))
        failed_future: Future[tuple[np.ndarray, dict[str, object]]] = Future()
        failed_future.set_exception(RuntimeError("boom"))
        actor._inflight = failed_future
        sent_before = len(fake_control.trajectories)
        cancelled_before = fake_control.cancelled
        actor._tick()
        assert actor._phase == "HUMAN"
        assert len(actor._committed) == 0
        assert len(fake_control.trajectories) == sent_before
        assert fake_control.cancelled == cancelled_before + 1
        actor.mark_failure()

        # Verify prefetch=0 requests the next chunk when the last queued command is popped.
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        actor._phase = "POLICY"
        actor._prefetch = 0
        actor._committed.append(np.array([0.05, 0.0], dtype=np.float32))
        requested_delays: list[int] = []
        actor._request_chunk = lambda snap, delay: requested_delays.append(delay)  # type: ignore[method-assign]
        actor._tick()
        assert requested_delays == [0]
        actor.mark_failure()
    finally:
        if actor is not None:
            actor.stop()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_tls_wire_and_remote_security_guards(tmp_path: Path) -> None:
    # Non-loopback server without token is refused even with allow_insecure_remote=True.
    with pytest.raises(ValueError, match="unauthenticated non-loopback"):
        LiveLearnerServer(
            LearnerConfig(
                run_dir=tmp_path / "remote_no_tok",
                host="0.0.0.0",
                port=0,
                token="",
                device="cpu",
            )
        )
    with pytest.raises(ValueError, match="unauthenticated non-loopback"):
        LiveLearnerServer(
            LearnerConfig(
                run_dir=tmp_path / "remote_no_tok_insecure",
                host="0.0.0.0",
                port=0,
                token="",
                allow_insecure_remote=True,
                device="cpu",
            )
        )

    # Non-loopback server with token but no TLS is refused unless allow_insecure_remote=True.
    with pytest.raises(ValueError, match="unencrypted non-loopback"):
        LiveLearnerServer(
            LearnerConfig(
                run_dir=tmp_path / "remote_tok_no_tls",
                host="0.0.0.0",
                port=0,
                token="secret",
                device="cpu",
            )
        )

    # Non-loopback client without token is refused even when allow_insecure_remote=True.
    remote_actor = LiveImitationModule(
        joint_names=["arm/joint1", "arm/joint2"],
        learner_address="192.0.2.10:8299",
        token="",
        cameras=["external"],
        task_config_path=str(tmp_path / "remote_notok_task.json"),
    )
    try:
        with pytest.raises(ValueError, match="unauthenticated remote"):
            remote_actor.connect_learner()
    finally:
        remote_actor.stop()

    insecure_remote_client = live_client._LearnerClient(
        address="192.0.2.10:8299",
        token="",
        hello={},
        allow_insecure_remote=True,
    )
    with pytest.raises(ValueError, match="unauthenticated remote"):
        insecure_remote_client.connect()

    # recv_frame must never pass non-zero flags (SSLSocket.recv_into rejects MSG_WAITALL).
    class _StrictNoFlagsSocket:
        def __init__(self, inner: socket.socket) -> None:
            self._inner = inner

        def sendall(self, data: bytes) -> None:
            self._inner.sendall(data)

        def recv_into(self, buffer: memoryview, nbytes: int = 0, flags: int = 0) -> int:
            if flags != 0:
                raise ValueError("non-zero flags not allowed in calls to recv_into() on SSLSocket")
            return self._inner.recv_into(buffer, nbytes)

    left_sock, right_sock = socket.socketpair()
    try:
        payload = {"arr": np.arange(6, dtype=np.float32)}
        send_frame(left_sock, {"op": "test"}, payload)
        header, arrays = recv_frame(_StrictNoFlagsSocket(right_sock))  # type: ignore[arg-type]
        assert header == {"op": "test"}
        assert np.array_equal(arrays["arr"], payload["arr"])
    finally:
        left_sock.close()
        right_sock.close()

    # End-to-end TLS handshake + frame exchange when openssl CLI is available.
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
                run_dir=tmp_path / "tls_run",
                host="127.0.0.1",
                port=0,
                token="tls-secret",
                tls_cert=cert_path,
                tls_key=key_path,
                device="cpu",
                precision="fp32",
            )
        )
        srv_thread: threading.Thread | None = None
        tls_actor: LiveImitationModule | None = None
        try:
            port = tls_server.bind()
            srv_thread = threading.Thread(target=tls_server.serve, daemon=True)
            srv_thread.start()
            tls_actor = LiveImitationModule(
                joint_names=["arm/joint1", "arm/joint2"],
                learner_address=f"127.0.0.1:{port}",
                token="tls-secret",
                tls=True,
                tls_ca=str(cert_path),
                cameras=["external"],
                task_config_path=str(tmp_path / "tls_task.json"),
            )
            status = tls_actor.connect_learner()
            assert status["learner_connected"] is True
        finally:
            if tls_actor is not None:
                tls_actor.stop()
            tls_server.stop()
            if srv_thread is not None:
                srv_thread.join(timeout=5.0)


def test_upload_idempotency_oversized_guard_and_cancel_inflight(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "idemp_run",
            host="127.0.0.1",
            port=0,
            autonorm=5,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    actor: LiveImitationModule | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        actor = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0]],
            max_step=[0.2, 0.2],
            accel_limits=[300.0, 300.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=1,
            image_size=32,
            task_config_path=str(tmp_path / "idemp_task.json"),
        )
        actor._control = _FakeControl()
        actor.connect_learner()

        # 1. Idempotent retry with the same upload_id creates only 1 episode on the learner.
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        for step in range(4):
            _feed_obs(actor, joint_names, [step * 0.05, 0.0])
            actor._tick()
            time.sleep(0.055)
        assert actor._episode is not None
        hdf5_bytes = actor._episode.to_hdf5_bytes("success")
        actor.mark_failure()

        first_reply = actor._client.upload_episode(hdf5_bytes, "success", upload_id="dedup-001")
        retry_reply = actor._client.upload_episode(hdf5_bytes, "success", upload_id="dedup-001")
        assert first_reply["saved_file"] == "000000.hdf5"
        assert retry_reply["saved_file"] == "000000.hdf5"
        assert retry_reply["episodes"] == 1
        assert len(list((tmp_path / "idemp_run" / "episodes").glob("*.hdf5"))) == 1

        # 2. Local-only oversized episode is tracked for undo without deleting earlier remote episode.
        monkeypatch.setattr(live_module, "MAX_EPISODE_BYTES", 16)
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        for step in range(4):
            _feed_obs(actor, joint_names, [step * 0.05, 0.0])
            actor._tick()
            time.sleep(0.055)
        oversize_status = actor.mark_success()
        assert oversize_status["pending_uploads"] == 0
        assert "exceeds" in oversize_status["message"]
        local_files = list((tmp_path / "pending_uploads_idemp_task").glob("*.hdf5"))
        assert len(local_files) == 1
        assert actor._saved_history[-1].local_path == local_files[0]
        monkeypatch.undo()

        # Undo must remove the local-only file and preserve the previously uploaded episode on learner.
        undo_local_status = actor.discard_last_saved()
        assert not local_files[0].exists()
        assert undo_local_status["learner_episodes"] == 1
        assert (tmp_path / "idemp_run" / "episodes" / "000000.hdf5").is_file()

        # 3. Cancelling while an upload is in-flight cleans up the episode once the upload finishes.
        entered_upload = threading.Event()
        release_upload = threading.Event()
        real_upload = actor._client.upload_episode

        def _slow_upload(
            payload: bytes,
            outcome: str,
            replay_of: int = -1,
            *,
            upload_id: str | None = None,
        ) -> dict[str, object]:
            entered_upload.set()
            assert release_upload.wait(timeout=10.0)
            return real_upload(payload, outcome, replay_of=replay_of, upload_id=upload_id)

        monkeypatch.setattr(actor._client, "upload_episode", _slow_upload)
        _feed_obs(actor, joint_names, [0.1, 0.0])
        actor.start_episode("human")
        for step in range(4):
            _feed_obs(actor, joint_names, [0.1 + step * 0.05, 0.0])
            actor._tick()
            time.sleep(0.055)
        actor.mark_success()
        assert entered_upload.wait(timeout=5.0)

        # Simulate discard_last_saved timing out on the slow upload future, cancelling item in-flight.
        with actor._state_lock:
            pending_item = actor._saved_history[-1].pending
            assert pending_item is not None
            pending_item.cancelled = True
            actor._saved_history.pop()
            actor._pending_uploads.clear()

        release_upload.set()
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=15.0)
        assert server._state()["episodes"] == 1
    finally:
        if actor is not None:
            actor.stop()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_get_status_nonblocking_while_upload_holds_lock(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "nonblock_run",
            host="127.0.0.1",
            port=0,
            autonorm=5,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    actor: LiveImitationModule | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        actor = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0]],
            max_step=[0.2, 0.2],
            accel_limits=[300.0, 300.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=1,
            image_size=32,
            task_config_path=str(tmp_path / "nonblock_task.json"),
        )
        actor._control = _FakeControl()
        actor.connect_learner()

        lock_acquired = threading.Event()
        release_upload = threading.Event()
        real_call_unlocked = actor._client._call_unlocked

        def _slow_call_unlocked(
            header: dict[str, object],
            arrays: dict[str, np.ndarray] | None = None,
            *,
            timeout_s: float = 5.0,
        ) -> tuple[dict[str, object], dict[str, np.ndarray]]:
            if header.get("op") in ("episode", "episode_chunk"):
                lock_acquired.set()
                assert release_upload.wait(timeout=10.0)
            return real_call_unlocked(header, arrays, timeout_s=timeout_s)

        monkeypatch.setattr(actor._client, "_call_unlocked", _slow_call_unlocked)

        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        for step in range(4):
            _feed_obs(actor, joint_names, [step * 0.05, 0.0])
            actor._tick()
            time.sleep(0.055)
        actor.mark_success()
        assert lock_acquired.wait(timeout=5.0)

        started_at = time.monotonic()
        live_status = actor.get_status()
        elapsed_s = time.monotonic() - started_at
        assert elapsed_s < 0.5
        assert live_status["learner_connected"] is True
        assert live_status["phase"] == "READY"

        release_upload.set()
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=15.0)
        assert actor.get_status()["learner_episodes"] == 1
    finally:
        if actor is not None:
            actor.stop()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_restart_reloads_and_flushes_pending_uploads_without_overwrite(tmp_path: Path) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    task_cfg_path = str(tmp_path / "restart_task.json")
    pending_dir = tmp_path / "pending_uploads_restart_task"
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "restart_run",
            host="127.0.0.1",
            port=0,
            autonorm=5,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    actor_one: LiveImitationModule | None = None
    other_actor: LiveImitationModule | None = None
    actor_two: LiveImitationModule | None = None
    actor_three: LiveImitationModule | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        # First actor saves an episode while learner is offline.
        actor_one = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0]],
            max_step=[0.2, 0.2],
            accel_limits=[300.0, 300.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=1,
            image_size=32,
            task_config_path=task_cfg_path,
        )
        actor_one._control = _FakeControl()
        actor_one._client.connect = lambda timeout_s=2.0: (_ for _ in ()).throw(OSError("offline"))  # type: ignore[method-assign]
        _feed_obs(actor_one, joint_names, [0.0, 0.0])
        actor_one.start_episode("human")
        for step in range(4):
            _feed_obs(actor_one, joint_names, [step * 0.05, 0.0])
            actor_one._tick()
            time.sleep(0.055)
        actor_one.mark_success()
        assert actor_one._upload_future is not None
        actor_one._upload_future.result(timeout=15.0)
        first_pending = list(pending_dir.glob("ep_*.hdf5"))
        assert len(first_pending) == 1
        first_pending_name = first_pending[0].name
        first_pending_bytes = first_pending[0].read_bytes()
        actor_one.stop()
        actor_one = None

        # A different task JSON in the same folder must not reload pending backups from restart_task.json.
        other_actor = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0]],
            max_step=[0.2, 0.2],
            accel_limits=[300.0, 300.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=1,
            image_size=32,
            task_config_path=str(tmp_path / "other_task.json"),
        )
        assert other_actor.get_status()["pending_uploads"] == 0
        other_actor.stop()
        other_actor = None

        # Restarted actor against same task_config_path reloads pending file and never overwrites it.
        actor_two = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0]],
            max_step=[0.2, 0.2],
            accel_limits=[300.0, 300.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=1,
            image_size=32,
            task_config_path=task_cfg_path,
        )
        actor_two._control = _FakeControl()
        real_connect = actor_two._client.connect
        actor_two._client.connect = lambda timeout_s=2.0: (_ for _ in ()).throw(OSError("offline"))  # type: ignore[method-assign]
        assert actor_two.get_status()["pending_uploads"] == 1
        assert actor_two._episode_counter >= 1

        # Record a second episode while still offline -> both files coexist on disk.
        _feed_obs(actor_two, joint_names, [0.2, 0.0])
        actor_two.start_episode("human")
        for step in range(4):
            _feed_obs(actor_two, joint_names, [0.2 + step * 0.05, 0.0])
            actor_two._tick()
            time.sleep(0.055)
        actor_two.mark_success()
        assert actor_two._upload_future is not None
        actor_two._upload_future.result(timeout=15.0)
        all_pending = sorted(path.name for path in pending_dir.glob("ep_*.hdf5"))
        assert len(all_pending) == 2
        assert first_pending_name in all_pending

        # Reconnect -> both reloaded and newly recorded episodes flush to learner.
        actor_two._client.connect = real_connect  # type: ignore[method-assign]
        actor_two.connect_learner()
        assert actor_two._upload_future is not None
        actor_two._upload_future.result(timeout=15.0)
        flushed_status = actor_two.get_status()
        assert flushed_status["pending_uploads"] == 0
        assert flushed_status["learner_episodes"] == 2
        assert list(pending_dir.glob("ep_*.hdf5")) == []
        actor_two.stop()
        actor_two = None

        # Simulate crash before unlink: restoring the exact pending file deduplicates via filename stem upload_id.
        (pending_dir / first_pending_name).write_bytes(first_pending_bytes)
        actor_three = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0]],
            max_step=[0.2, 0.2],
            accel_limits=[300.0, 300.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=1,
            image_size=32,
            task_config_path=task_cfg_path,
        )
        actor_three._control = _FakeControl()
        actor_three.connect_learner()
        assert actor_three._upload_future is not None
        actor_three._upload_future.result(timeout=15.0)
        dedup_status = actor_three.get_status()
        assert dedup_status["pending_uploads"] == 0
        assert dedup_status["learner_episodes"] == 2
        assert list(pending_dir.glob("ep_*.hdf5")) == []
    finally:
        if actor_one is not None:
            actor_one.stop()
        if other_actor is not None:
            other_actor.stop()
        if actor_two is not None:
            actor_two.stop()
        if actor_three is not None:
            actor_three.stop()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_multichunk_episode_upload_and_idempotent_retry(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    run_dir = tmp_path / "chunk_run"
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=run_dir,
            host="127.0.0.1",
            port=0,
            autonorm=5,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    actor: LiveImitationModule | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        actor = LiveImitationModule(
            joint_names=joint_names,
            learner_address=f"127.0.0.1:{port}",
            cameras=["external"],
            bounds=[[-2.0, 2.0], [-2.0, 2.0]],
            max_step=[0.2, 0.2],
            accel_limits=[300.0, 300.0],
            rate=20.0,
            chunk=5,
            execute=4,
            prefetch=1,
            image_size=32,
            task_config_path=str(tmp_path / "chunk_task.json"),
        )
        actor._control = _FakeControl()
        actor.connect_learner()

        # Shrink MAX_ARRAY_BYTES on both client and wire receiver so the episode requires multiple bounded frames.
        monkeypatch.setattr(live_client, "MAX_ARRAY_BYTES", 4096)
        monkeypatch.setattr(live_wire, "MAX_ARRAY_BYTES", 4096)

        rng = np.random.default_rng(7)
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        for step in range(8):
            actor._on_joint_state(
                JointState(
                    ts=time.time(),
                    name=joint_names,
                    position=[step * 0.04, -step * 0.02],
                    velocity=[0.0, 0.0],
                )
            )
            noisy_frame = rng.integers(0, 256, size=(64, 64, 3), dtype=np.uint8)
            actor._on_image(
                "external", Image(data=noisy_frame, format=ImageFormat.RGB, ts=time.time())
            )
            actor._tick()
            time.sleep(0.055)

        assert actor._episode is not None
        sample_bytes = actor._episode.to_hdf5_bytes("success")
        assert len(sample_bytes) > 4096

        actor.mark_success()
        assert actor._upload_future is not None
        actor._upload_future.result(timeout=15.0)
        status_after = actor.get_status()
        assert status_after["pending_uploads"] == 0
        assert status_after["learner_episodes"] == 1

        saved_episode_path = run_dir / "episodes" / "000000.hdf5"
        assert saved_episode_path.is_file()
        loaded_episode = load_episode(saved_episode_path)
        assert len(loaded_episode["qpos"]) >= 7

        # Direct chunked upload with explicit upload_id is idempotent on retry.
        first_chunked = actor._client.upload_episode(
            sample_bytes, "success", upload_id="chunk-dedup-001"
        )
        retry_chunked = actor._client.upload_episode(
            sample_bytes, "success", upload_id="chunk-dedup-001"
        )
        assert first_chunked["saved_file"] == "000001.hdf5"
        assert retry_chunked["saved_file"] == "000001.hdf5"
        assert retry_chunked["episodes"] == 2
        assert len(list((run_dir / "episodes").glob("*.hdf5"))) == 2
        staging_dir = run_dir / "episodes" / ".staging"
        if staging_dir.is_dir():
            assert list(staging_dir.glob("*.part")) == []
    finally:
        if actor is not None:
            actor.stop()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_save_task_config_rejects_unconfigured_or_outside_paths(tmp_path: Path) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    outside = tmp_path / "outside.json"

    unconfigured = LiveImitationModule(
        joint_names=joint_names,
        cameras=["external"],
        task_config_path=None,
    )
    try:
        with pytest.raises(ValueError, match="task_config_path must be configured"):
            unconfigured.save_task_config()
        with pytest.raises(ValueError, match="task_config_path must be configured"):
            unconfigured.save_task_config(str(outside))
        assert not outside.exists()
    finally:
        unconfigured.stop()

    configured_path = tmp_path / "allowed_task.json"
    configured = LiveImitationModule(
        joint_names=joint_names,
        cameras=["external"],
        task_config_path=str(configured_path),
    )
    try:
        with pytest.raises(ValueError, match="must match configured task_config_path"):
            configured.save_task_config(str(outside))
        with pytest.raises(ValueError, match="must match configured task_config_path"):
            configured.save_task_config("")
        assert not outside.exists()

        saved_default = Path(configured.save_task_config())
        assert saved_default == configured_path.resolve()
        assert saved_default.is_file()

        saved_explicit = Path(configured.save_task_config(str(configured_path)))
        assert saved_explicit == configured_path.resolve()
    finally:
        configured.stop()


def test_learner_stop_closes_active_clients_and_joins_threads(tmp_path: Path) -> None:
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "stop_clients_run",
            host="127.0.0.1",
            port=0,
            token="stop-tok",
            client_idle_timeout_s=60.0,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    client_sock: socket.socket | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        client_sock = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        send_frame(
            client_sock,
            {
                "op": "hello",
                "token": "stop-tok",
                "rate": 20.0,
                "chunk": 5,
                "execute": 4,
                "prefetch": 1,
                "dim": 2,
                "image_shape": [32, 32, 3],
                "bounds": [[-1.0, 1.0], [-1.0, 1.0]],
                "step": [0.1, 0.1],
                "accel_limits": [100.0, 100.0],
                "cameras": ["external"],
                "joint_names": ["arm/joint1", "arm/joint2"],
            },
        )
        reply, _ = recv_frame(client_sock)
        assert "error" not in reply

        with server._clients_lock:
            tracked_threads = list(server._client_threads)
            tracked_socks = list(server._client_socks)
        assert len(tracked_threads) == 1
        assert len(tracked_socks) == 1
        assert tracked_threads[0].is_alive()

        server.stop()
        srv_thread.join(timeout=5.0)
        assert not srv_thread.is_alive()

        # Active client socket is closed and no _handle_client threads remain alive.
        assert not tracked_threads[0].is_alive()
        with server._clients_lock:
            assert len(server._client_threads) == 0
            assert len(server._client_socks) == 0
        leaked_threads = [
            thread
            for thread in threading.enumerate()
            if thread.is_alive() and "_handle_client" in thread.name
        ]
        assert leaked_threads == []

        client_sock.settimeout(1.0)
        try:
            trailing_bytes = client_sock.recv(16)
            assert trailing_bytes == b""
        except OSError:
            pass
    finally:
        if client_sock is not None:
            client_sock.close()
        server.stop()
        if srv_thread is not None and srv_thread.is_alive():
            srv_thread.join(timeout=5.0)


def test_learner_frozen_requires_checkpoint(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError, match="frozen mode requires"):
        LiveLearnerServer(
            LearnerConfig(
                run_dir=tmp_path / "frozen_no_ckpt",
                host="127.0.0.1",
                port=0,
                frozen=True,
                device="cpu",
                precision="fp32",
            )
        )

    with pytest.raises(FileNotFoundError, match="frozen mode requires"):
        LiveLearnerServer(
            LearnerConfig(
                run_dir=tmp_path / "frozen_missing_init",
                host="127.0.0.1",
                port=0,
                frozen=True,
                init_checkpoint=tmp_path / "does_not_exist.pt",
                device="cpu",
                precision="fp32",
            )
        )


def test_clamp_qpos_preserves_gripper_endpoints_and_margins_arm_joints(tmp_path: Path) -> None:
    actor = LiveImitationModule(
        joint_names=["arm/joint1", "arm/gripper"],
        cameras=["external"],
        bounds=[[-2.0, 2.0], [0.0, 0.07]],
        task_config_path=str(tmp_path / "clamp_task.json"),
    )
    try:
        clamped_low = actor._clamp_qpos([-2.0, 0.0])
        assert clamped_low[0] == pytest.approx(-1.94, abs=1e-9)
        assert clamped_low[1] == pytest.approx(0.0, abs=1e-9)

        clamped_high = actor._clamp_qpos([2.0, 0.07])
        assert clamped_high[0] == pytest.approx(1.94, abs=1e-9)
        assert clamped_high[1] == pytest.approx(0.07, abs=1e-9)

        clamped_beyond = actor._clamp_qpos([-3.0, -0.02])
        assert clamped_beyond[0] == pytest.approx(-1.94, abs=1e-9)
        assert clamped_beyond[1] == pytest.approx(0.0, abs=1e-9)

        clamped_above = actor._clamp_qpos([3.0, 0.09])
        assert clamped_above[0] == pytest.approx(1.94, abs=1e-9)
        assert clamped_above[1] == pytest.approx(0.07, abs=1e-9)
    finally:
        actor.stop()


def test_live_imitation_config_rejects_invalid_chunk_execute_prefetch() -> None:
    with pytest.raises(ValidationError, match="prefetch"):
        LiveImitationConfig(joint_names=["j1"], chunk=5, execute=5, prefetch=5)

    with pytest.raises(ValidationError, match="execute"):
        LiveImitationConfig(joint_names=["j1"], chunk=5, execute=6, prefetch=1)


def test_load_task_config_skips_reset_pose_on_joint_names_mismatch(tmp_path: Path) -> None:
    mismatch_path = tmp_path / "mismatch_task.json"
    mismatch_path.write_text(
        json.dumps(
            {
                "joint_names": ["other/joint1", "other/joint2"],
                "reset_pose": [0.4, -0.3],
            }
        ),
        encoding="utf-8",
    )
    actor_mismatch = LiveImitationModule(
        joint_names=["arm/joint1", "arm/joint2"],
        cameras=["external"],
        task_config_path=str(mismatch_path),
    )
    try:
        assert actor_mismatch._reset_pose is None
        assert actor_mismatch.get_status()["has_reset_pose"] is False
    finally:
        actor_mismatch.stop()

    matching_path = tmp_path / "matching_task.json"
    matching_path.write_text(
        json.dumps(
            {
                "joint_names": ["arm/joint1", "arm/joint2"],
                "reset_pose": [0.4, -0.3],
            }
        ),
        encoding="utf-8",
    )
    actor_match = LiveImitationModule(
        joint_names=["arm/joint1", "arm/joint2"],
        cameras=["external"],
        task_config_path=str(matching_path),
    )
    try:
        assert actor_match._reset_pose is not None
        assert np.allclose(actor_match._reset_pose, np.array([0.4, -0.3], dtype=np.float32))
        assert actor_match.get_status()["has_reset_pose"] is True
    finally:
        actor_match.stop()


def test_stale_observation_in_policy_cancels_and_clears_inflight(tmp_path: Path) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    actor = LiveImitationModule(
        joint_names=joint_names,
        cameras=["external"],
        bounds=[[-2.0, 2.0], [-2.0, 2.0]],
        max_step=[0.2, 0.2],
        accel_limits=[300.0, 300.0],
        rate=20.0,
        chunk=5,
        execute=4,
        prefetch=1,
        image_size=32,
        task_config_path=str(tmp_path / "stale_task.json"),
    )
    try:
        fake_control = _FakeControl()
        actor._control = fake_control
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        actor._phase = "POLICY"
        actor._committed.append(np.array([0.05, 0.0], dtype=np.float32))
        pending_future: Future[tuple[np.ndarray, dict[str, object]]] = Future()
        actor._inflight = pending_future

        # Expire joint observations so _snapshot() returns None.
        with actor._obs_lock:
            actor._joint_ts = time.monotonic() - (actor.config.max_observation_age_s + 5.0)
        cancelled_before = fake_control.cancelled

        actor._tick()

        assert fake_control.cancelled == cancelled_before + 1
        assert len(actor._committed) == 0
        assert actor._inflight is None
        assert pending_future.cancelled() is True
        assert actor._phase == "PRIMING"
    finally:
        actor.stop()


def test_rejected_trajectory_aborts_replay_and_falls_back_in_policy(tmp_path: Path) -> None:
    class _RejectControl(_FakeControl):
        def execute_trajectory(self, trajectory: JointTrajectory) -> TrajectoryExecutionResult:
            self.trajectories.append(trajectory)
            return TrajectoryExecutionResult(
                status=TrajectoryExecutionStatus.ESTOPPED, message="coordinator e-stop"
            )

    joint_names = ["arm/joint1", "arm/joint2"]
    actor = LiveImitationModule(
        joint_names=joint_names,
        cameras=["external"],
        bounds=[[-2.0, 2.0], [-2.0, 2.0]],
        max_step=[0.2, 0.2],
        accel_limits=[300.0, 300.0],
        rate=20.0,
        chunk=5,
        execute=4,
        prefetch=1,
        image_size=32,
        task_config_path=str(tmp_path / "reject_task.json"),
    )
    try:
        reject_control = _RejectControl()
        actor._control = reject_control
        actor._last_demo_actions = [
            np.array([0.05, 0.0], dtype=np.float32),
            np.array([0.10, 0.0], dtype=np.float32),
        ]
        actor._last_demo_number = 0
        _feed_obs(actor, joint_names, [0.0, 0.0])

        replay_status = actor.replay_last()
        assert replay_status["phase"] == "REPLAY"
        assert actor._replay_idx == 0

        cancelled_before = reject_control.cancelled
        actor._tick()

        assert actor._replay_idx == 0
        assert actor._episode is None
        assert actor._replay_of == -1
        assert actor._phase == "READY"
        assert reject_control.cancelled == cancelled_before + 1
        assert "rejected" in actor.get_status()["message"].lower()

        # In POLICY, a rejected trajectory falls back cleanly to HUMAN without popping or recording.
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        actor._phase = "POLICY"
        actor._committed.append(np.array([0.05, 0.0], dtype=np.float32))
        assert actor._episode is not None
        rows_before = len(actor._episode.rows)

        actor._tick()

        assert actor._phase == "HUMAN"
        assert len(actor._committed) == 0
        assert len(actor._episode.rows) == rows_before
        assert actor._episode.pending is None
        actor.mark_failure()
    finally:
        actor.stop()


def test_tab_ignored_during_active_episode(tmp_path: Path) -> None:
    joint_names = ["arm/joint1", "arm/joint2"]
    actor = LiveImitationModule(
        joint_names=joint_names,
        cameras=["external"],
        task_config_path=str(tmp_path / "tab_task.json"),
    )
    try:
        actor._control = _FakeControl()
        fake_float = _FakeFloat()
        actor._gravity_float = fake_float
        _feed_obs(actor, joint_names, [0.0, 0.0])

        ready_status = actor.get_status()
        assert ready_status["phase"] == "READY"
        assert _toggle_gui_setup_step(actor, 2, ready_status) == 1
        assert _toggle_gui_setup_step(actor, 1, ready_status) == 2

        actor.start_episode("human")
        active_status = actor.get_status()
        assert active_status["phase"] == "HUMAN"

        # Tab is ignored by both _dispatch_key and _toggle_gui_setup_step during active episodes.
        assert _dispatch_key(actor, "\t", "1", active_status) is True
        assert actor.get_status()["phase"] == "HUMAN"
        assert _toggle_gui_setup_step(actor, 2, active_status) == 2
        actor.mark_failure()
    finally:
        actor.stop()


def test_sim_piper_blueprint_remaps_external_image_and_lazy_imports() -> None:
    sim_bp = _piper_actor_and_cameras(simulated=True)
    solid_sim = sim_bp.solidify()
    assert solid_sim.remapping_map[("LiveImitation", "external_image")] == "color_image"

    repo_root = Path(__file__).resolve().parents[3]
    env = {**os.environ, "PYTHONPATH": str(repo_root)}
    probe_generic = subprocess.run(
        [
            sys.executable,
            "-c",
            (
                "import sys; "
                "from dimos.imitation.live.blueprints import build_live_imitation_blueprint; "
                "assert build_live_imitation_blueprint is not None; "
                "bad = [name for name in sys.modules "
                "if name.startswith(('dimos.robot.manipulators.a1z', 'dimos.robot.manipulators.piper'))]; "
                "assert not bad, f'eagerly imported: {bad}'"
            ),
        ],
        check=False,
        capture_output=True,
        text=True,
        env=env,
    )
    assert probe_generic.returncode == 0, probe_generic.stderr

    probe_piper = subprocess.run(
        [
            sys.executable,
            "-c",
            (
                "import sys; "
                "from dimos.imitation.live.blueprints import live_imitation_piper; "
                "assert live_imitation_piper is not None; "
                "bad = [name for name in sys.modules if name.startswith('dimos.robot.manipulators.a1z')]; "
                "assert not bad, f'piper imported a1z: {bad}'"
            ),
        ],
        check=False,
        capture_output=True,
        text=True,
        env=env,
    )
    assert probe_piper.returncode == 0, probe_piper.stderr

    probe_a1z = subprocess.run(
        [
            sys.executable,
            "-c",
            (
                "import sys; "
                "from dimos.imitation.live.blueprints import live_imitation_a1z; "
                "assert live_imitation_a1z is not None; "
                "bad = [name for name in sys.modules if name.startswith('dimos.robot.manipulators.piper')]; "
                "assert not bad, f'a1z imported piper: {bad}'"
            ),
        ],
        check=False,
        capture_output=True,
        text=True,
        env=env,
    )
    assert probe_a1z.returncode == 0, probe_a1z.stderr


def _build_demo_hello(dim: int = 2, image_side: int = 16) -> dict[str, object]:
    return {
        "rate": 20.0,
        "chunk": 5,
        "execute": 4,
        "prefetch": 1,
        "dim": dim,
        "image_shape": [image_side, image_side, 3],
        "bounds": [[-2.0, 2.0] for _ in range(dim)],
        "step": [0.2 for _ in range(dim)],
        "accel_limits": [300.0 for _ in range(dim)],
        "cameras": ["external"],
        "joint_names": [f"arm/joint{idx}" for idx in range(dim)],
    }


def _build_episode_bytes(qpos_dim: int, *, inject_nan: bool = False) -> bytes:
    rec = EpisodeRecorder(number=1, rate=20.0)
    image = np.full((16, 16, 3), 100, dtype=np.uint8)
    for step in range(4):
        qpos = np.full(qpos_dim, step * 0.05, dtype=np.float32)
        if inject_nan and step == 1:
            qpos[0] = float("nan")
        sample = {
            "time": step * 0.05,
            "qpos": qpos,
            "qvel": np.zeros(qpos_dim, dtype=np.float32),
            "image": image,
        }
        rec.finish(sample)
        rec.begin(sample, "human")
    rec.finish(
        {
            "time": 0.20,
            "qpos": np.full(qpos_dim, 0.20, dtype=np.float32),
            "qvel": np.zeros(qpos_dim, dtype=np.float32),
            "image": image,
        }
    )
    return rec.to_hdf5_bytes("success", replay_of=-1)


def test_loopback_auto_token_enforced_and_cleaned_up(tmp_path: Path) -> None:
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "auto_tok_run",
            host="127.0.0.1",
            port=0,
            token="",
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    client: live_client._LearnerClient | None = None
    token_path: Path | None = None
    try:
        port = server.bind()
        token_path = live_client.local_token_path(port)
        assert token_path.is_file()
        assert (token_path.stat().st_mode & 0o777) == 0o600
        assert token_path.read_text(encoding="utf-8").strip() == server._active_token

        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        # Unauthenticated raw socket is rejected on loopback.
        with socket.create_connection(("127.0.0.1", port), timeout=2.0) as raw_sock:
            raw_sock.settimeout(2.0)
            send_frame(raw_sock, {"op": "hello", "token": "", **_build_demo_hello()})
            with pytest.raises((ConnectionError, OSError)):
                recv_frame(raw_sock)

        # Same-UID _LearnerClient with empty token auto-reads the 0o600 token file.
        client = live_client._LearnerClient(
            address=f"127.0.0.1:{port}",
            token="",
            hello=_build_demo_hello(),
        )
        reply = client.connect(timeout_s=2.0)
        assert "error" not in reply
    finally:
        if client is not None:
            client.close()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)
    assert token_path is not None
    assert not token_path.exists()


def test_malformed_episode_upload_rejected_without_corrupting_run(tmp_path: Path) -> None:
    run_dir = tmp_path / "malformed_run"
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=run_dir,
            host="127.0.0.1",
            port=0,
            autonorm=5,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    client: live_client._LearnerClient | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        client = live_client._LearnerClient(
            address=f"127.0.0.1:{port}",
            token="",
            hello=_build_demo_hello(dim=2, image_side=16),
        )
        client.connect(timeout_s=2.0)

        # Wrong qpos dim and NaN values are rejected before committing to disk or ledger.
        for bad_bytes in (
            _build_episode_bytes(qpos_dim=3),
            _build_episode_bytes(qpos_dim=2, inject_nan=True),
        ):
            bad_reply, _ = client._call(
                {"op": "episode", "outcome": "success", "replay_of": -1},
                {"data": np.frombuffer(bad_bytes, dtype=np.uint8)},
            )
            assert "error" in bad_reply
            episodes_dir = run_dir / "episodes"
            saved_files = list(episodes_dir.glob("*.hdf5")) if episodes_dir.is_dir() else []
            assert saved_files == []
            assert not (run_dir / "episodes.jsonl").exists()

        # Subsequent valid upload still succeeds cleanly.
        valid_reply = client.upload_episode(_build_episode_bytes(qpos_dim=2), "success")
        assert valid_reply["saved_file"] == "000000.hdf5"
        assert valid_reply["episodes"] == 1
        assert len(list((run_dir / "episodes").glob("*.hdf5"))) == 1
    finally:
        if client is not None:
            client.close()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)

    # Restarting on the same run directory reloads cleanly.
    restarted = LiveLearnerServer(
        LearnerConfig(run_dir=run_dir, host="127.0.0.1", port=0, device="cpu", precision="fp32")
    )
    try:
        assert restarted._state()["episodes"] == 1
    finally:
        restarted.stop()


def test_slowloris_hello_disconnects_and_frees_semaphore_slot(tmp_path: Path) -> None:
    server = LiveLearnerServer(
        LearnerConfig(
            run_dir=tmp_path / "slowloris_run",
            host="127.0.0.1",
            port=0,
            hello_timeout_s=0.25,
            max_clients=1,
            device="cpu",
            precision="fp32",
        )
    )
    srv_thread: threading.Thread | None = None
    client: live_client._LearnerClient | None = None
    try:
        port = server.bind()
        srv_thread = threading.Thread(target=server.serve, daemon=True)
        srv_thread.start()

        with socket.create_connection(("127.0.0.1", port), timeout=2.0) as slow_sock:
            started = time.monotonic()
            slow_sock.sendall(struct.pack(">I", 1024))
            disconnected = False
            while time.monotonic() - started < 1.5:
                readable, _, _ = select.select([slow_sock], [], [], 0.05)
                if readable:
                    try:
                        chunk = slow_sock.recv(16)
                    except OSError:
                        disconnected = True
                        break
                    if chunk == b"":
                        disconnected = True
                        break
                try:
                    slow_sock.sendall(b"{")
                except OSError:
                    disconnected = True
                    break
            elapsed = time.monotonic() - started
            assert disconnected is True
            assert elapsed < 0.8

        # Wait for the timed-out handler thread to finish unwinding and release its semaphore slot.
        with server._clients_lock:
            handler_threads = list(server._client_threads)
        for handler_thread in handler_threads:
            handler_thread.join(timeout=2.0)
            assert not handler_thread.is_alive()

        # The single max_clients=1 semaphore slot is now free for a valid client.
        client = live_client._LearnerClient(
            address=f"127.0.0.1:{port}",
            token="",
            hello=_build_demo_hello(),
        )
        reply = client.connect(timeout_s=2.0)
        assert "error" not in reply
    finally:
        if client is not None:
            client.close()
        server.stop()
        if srv_thread is not None:
            srv_thread.join(timeout=5.0)


def test_cli_learner_has_no_token_flag() -> None:
    res = CliRunner().invoke(imitation_app, ["live", "learner", "--help"])
    assert res.exit_code == 0 and "--token" not in res.output


def test_reset_clamping_and_discard_safety(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    joints = ["arm/joint1", "arm/joint2"]
    actor = LiveImitationModule(
        joint_names=joints,
        learner_address="127.0.0.1:9",
        cameras=["external"],
        bounds=[[-2.0, 2.0], [-2.0, 2.0]],
        rate=20.0,
        image_size=32,
        reset_duration_s=0.05,
        task_config_path=str(tmp_path / "safety_task.json"),
    )
    fake_ctrl = _FakeControl()
    actor._control = fake_ctrl
    try:
        # 1. go_reset scales duration by 0.8 rad/s, polls arrival, and cancels on timeout.
        _feed_obs(actor, joints, [0.0, 0.0])
        actor.save_reset_pose()
        _feed_obs(actor, joints, [1.6, 0.0])
        assert actor.go_reset()["phase"] == "MOVING"
        assert fake_ctrl.trajectories[-1].points[-1].time_from_start >= 1.99
        time.sleep(0.06)
        assert actor.get_status()["phase"] == "MOVING"
        actor._reset_deadline = time.monotonic() - 0.01
        actor._reset_max_deadline = time.monotonic() + 5.0
        assert actor.get_status()["phase"] == "MOVING"
        _feed_obs(actor, joints, [0.02, 0.0])
        assert actor.get_status()["phase"] == "READY"
        _feed_obs(actor, joints, [1.0, 0.0])
        actor.go_reset()
        cancelled_before = fake_ctrl.cancelled
        actor._reset_deadline = time.monotonic() - 0.02
        actor._reset_max_deadline = time.monotonic() - 0.01
        assert actor.get_status()["phase"] == "READY"
        assert fake_ctrl.cancelled == cancelled_before + 1

        # 2. _send_target records the clamped command in both replay and policy rows.
        raw_cmd = np.array([2.0, -2.0], dtype=np.float32)
        clamped = np.asarray(actor._clamp_qpos(raw_cmd), dtype=np.float32)
        assert not np.allclose(raw_cmd, clamped)
        _feed_obs(actor, joints, [1.9, -1.9])
        actor._last_demo_actions, actor._last_demo_number = [raw_cmd.copy()], 1
        actor.replay_last()
        actor._tick()
        assert actor._episode is not None and actor._episode.pending is not None
        assert np.allclose(actor._episode.pending["command"], clamped)
        actor.mark_failure()
        actor.start_episode("human")
        actor._phase = "POLICY"
        actor._committed.append(raw_cmd.copy())
        actor._tick()
        assert actor._episode is not None and actor._episode.pending is not None
        assert np.allclose(actor._episode.pending["command"], clamped)
        actor.mark_failure()

        # 3. discard_last_saved preserves record on in-flight timeout and remote discard error.
        spool = actor._pending_dir / "ep_000001_test.hdf5"
        spool.parent.mkdir(parents=True, exist_ok=True)
        spool.write_bytes(b"placeholder")
        pending = live_module._PendingUpload(1, 2, -1, True, b"placeholder", "up-1", spool)
        actor._pending_uploads.append(pending)
        actor._saved_history.append(live_module._SavedEpisodeRecord(1, True, None, pending, spool))

        class _RunningFut:
            def result(self, timeout: float | None = None) -> None:
                raise TimeoutError("still uploading")

            def done(self) -> bool:
                return False

        actor._upload_future = _RunningFut()  # type: ignore[assignment]
        assert "in flight" in actor.discard_last_saved()["message"].lower()
        assert len(actor._saved_history) == 1 and spool.is_file()

        actor._upload_future = None
        actor._saved_history[-1].remote_file = "000000.hdf5"
        actor._saved_history[-1].pending = None
        monkeypatch.setattr(actor._client, "_sock", object())
        monkeypatch.setattr(
            actor._client,
            "discard_last",
            lambda **_kw: (_ for _ in ()).throw(ConnectionError("link dropped")),
        )
        assert "failed" in actor.discard_last_saved()["message"].lower()
        assert len(actor._saved_history) == 1
    finally:
        actor._upload_future = None
        actor._client._sock = None
        actor.stop()


def test_learner_undo_below_autonorm_train_error_and_clean_stop(tmp_path: Path) -> None:
    run_dir = tmp_path / "undo_autonorm_run"
    server = LiveLearnerServer(
        LearnerConfig(run_dir=run_dir, host="127.0.0.1", port=0, autonorm=1, device="cpu")
    )

    class _FakeAlgo:
        def __init__(self, *, fail: bool = False, block_on_stop: bool = False) -> None:
            self.rows, self.num_rows, self.updates, self.closed = [1, 2, 3], 3, 0, False
            self.fail, self.block_on_stop = fail, block_on_stop
            self.entered, self.stopped_cleanly = threading.Event(), threading.Event()

        def train_block(
            self, updates: int | None = None, *, stop_event: threading.Event | None = None
        ) -> dict[str, float | int] | None:
            self.entered.set()
            if self.fail:
                raise RuntimeError("boom_train_err")
            if self.block_on_stop and stop_event is not None:
                stop_event.wait(timeout=5.0)
                self.stopped_cleanly.set()
            return None

        def pop_last_episode(self) -> int:
            return 0

        def save_checkpoint(self, path: Path) -> Path:
            return path / "checkpoint.pt"

        def close(self) -> None:
            self.closed = True

    try:
        # 1. Undo dropping usable demos below autonorm stops train thread, closes algo, unlinks norm.
        (run_dir / "episodes" / "000000.hdf5").write_bytes(b"ep")
        norm_path = run_dir / "norm.json"
        norm_path.write_text("{}", encoding="utf-8")
        server.ledger = [
            {"file": "000000.hdf5", "outcome": "success", "replay_of": -1, "rows": 4, "human": 1.0}
        ]
        algo_undo = _FakeAlgo(block_on_stop=True)
        stop_ev = threading.Event()
        server.algo, server.norm, server._train_stop = algo_undo, {"qpos": {}}, stop_ev  # type: ignore[assignment]
        server._train_thread = threading.Thread(
            target=server._train_loop, args=(algo_undo, stop_ev), daemon=True
        )
        server._train_thread.start()
        assert algo_undo.entered.wait(timeout=2.0)
        reply = server._discard_last_episode(expected_file="000000.hdf5")
        assert reply["discarded"] == "000000.hdf5" and reply["ready"] is False
        assert server.algo is None and server.norm is None and not norm_path.exists()
        assert algo_undo.stopped_cleanly.is_set() and algo_undo.closed

        # 2. Unhandled exception in _train_loop surfaces error and flips ready=False.
        algo_err, err_stop = _FakeAlgo(fail=True), threading.Event()
        server.algo, server._train_stop = algo_err, err_stop  # type: ignore[assignment]
        err_thread = threading.Thread(
            target=server._train_loop, args=(algo_err, err_stop), daemon=True
        )
        server._train_thread = err_thread
        err_thread.start()
        err_thread.join(timeout=5.0)
        assert server._state()["ready"] is False and server._state()["error"] == "boom_train_err"

        # 3. stop() signals stop_event so training exits promptly before algo.close().
        server._train_error = None
        algo_stop, stop_ev2 = _FakeAlgo(block_on_stop=True), threading.Event()
        server.algo, server._train_stop = algo_stop, stop_ev2  # type: ignore[assignment]
        stop_thread = threading.Thread(
            target=server._train_loop, args=(algo_stop, stop_ev2), daemon=True
        )
        server._train_thread = stop_thread
        stop_thread.start()
        assert algo_stop.entered.wait(timeout=2.0)
        server.stop()
        assert algo_stop.stopped_cleanly.is_set() and algo_stop.closed
    finally:
        server.stop()
