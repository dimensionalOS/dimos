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
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import threading
import time

import numpy as np
import pytest
from typer.testing import CliRunner

from dimos.cli.commands.imitation import imitation_app
from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.imitation.live.blueprints import live_imitation_a1z, live_imitation_piper
from dimos.imitation.live.cli import _dispatch_key
from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer, train_offline
import dimos.imitation.live.module as live_module
from dimos.imitation.live.module import LiveImitationModule
from dimos.imitation.live.wire import recv_frame, send_frame
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory


class _FakeControl:
    def __init__(self) -> None:
        self.trajectories: list[JointTrajectory] = []
        self.cancelled = 0

    def execute_trajectory(self, trajectory: JointTrajectory) -> TrajectoryExecutionResult:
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
        spooled_files = list((tmp_path / "pending_uploads").glob("*.hdf5"))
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
    # Non-loopback server without token is refused unless allow_insecure_remote=True.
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

    # Non-loopback client without token and without TLS is refused too.
    remote_actor = LiveImitationModule(
        joint_names=["arm/joint1", "arm/joint2"],
        learner_address="192.0.2.10:8299",
        token="",
        cameras=["external"],
        task_config_path=str(tmp_path / "remote_notok_task.json"),
    )
    try:
        with pytest.raises(ValueError, match="unencrypted remote"):
            remote_actor.connect_learner()
    finally:
        remote_actor.stop()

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

        # 2. Oversized episode is kept locally without poison-pilling the upload queue.
        monkeypatch.setattr(live_module, "MAX_ARRAY_BYTES", 16)
        _feed_obs(actor, joint_names, [0.0, 0.0])
        actor.start_episode("human")
        for step in range(4):
            _feed_obs(actor, joint_names, [step * 0.05, 0.0])
            actor._tick()
            time.sleep(0.055)
        oversize_status = actor.mark_success()
        assert oversize_status["pending_uploads"] == 0
        assert "exceeds" in oversize_status["message"]
        assert len(list((tmp_path / "pending_uploads").glob("*.hdf5"))) == 1
        monkeypatch.undo()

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
