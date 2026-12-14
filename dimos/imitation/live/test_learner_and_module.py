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

from pathlib import Path
import threading
import time

import numpy as np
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
from dimos.imitation.live.module import LiveImitationModule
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


def _feed_obs(module: LiveImitationModule, joint_names: list[str], q: list[float]) -> None:
    module._on_joint_state(
        JointState(ts=time.time(), name=joint_names, position=q, velocity=[0.0] * len(q))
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
            batch=4,
            micro=4,
            updates=1,
            candidates=8,
            replay_weight=2,
            device="cpu",
            precision="fp32",
        )
    )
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
        task_config_path=str(tmp_path / "task.json"),
    )
    fake_control = _FakeControl()
    fake_float = _FakeFloat()
    actor._control = fake_control
    actor._gravity_float = fake_float

    try:
        actor.connect_learner()
        _feed_obs(actor, joint_names, [0.0, 0.0, 0.05])
        actor.save_reset_pose()
        actor.set_crop("external", 0, 0, 64)
        saved_cfg = Path(actor.save_task_config())
        assert saved_cfg.is_file()
        assert len(actor.get_preview_jpeg(128)) > 100
        assert len(actor.get_setup_preview_jpeg("external", 128)) > 100
        actor.adjust_crop("external", dx=4, dy=4, dsize=-8)

        # 1. Collect one human demo -> triggers autonorm=1 and starts live training.
        st = actor.start_episode("human")
        assert st["phase"] == "HUMAN"
        for i in range(12):
            _feed_obs(actor, joint_names, [i * 0.03, -i * 0.02, 0.05])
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
        assert actor.go_reset()["phase"] == "READY"
        assert fake_float.events == [True, False, True, False]
    finally:
        actor.stop()
        server.stop()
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

    bp_a1z = live_imitation_a1z.solidify(choices={"arm": "mock", "camera": "dual-v4l2"})
    a1z_names = {atom.module.__name__ for atom in bp_a1z.active_blueprints}
    assert "LiveImitationModule" in a1z_names
    assert "A1ZCoordinator" in a1z_names

    result = CliRunner().invoke(imitation_app, ["live", "--help"])
    assert result.exit_code == 0, result.output
    for sub in ("learner", "train", "clean", "control"):
        assert sub in result.output
