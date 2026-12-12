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

"""PolicySubject against a scripted policy module: no dimos, no checkpoint."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from dimos.evals.agents.policy import LAUNCH_TASK, STATUS_FILE, PolicySubject
from dimos.evals.environments.mujoco_sim import MujocoEnvironment
from dimos.evals.types import RunningEnvironment
from dimos.imitation.policy.lerobot.module import RolloutStatus

JOINTS = ("arm/joint1", "arm/drive_joint")
ENV = RunningEnvironment(mcp_url="", streams=(), artifacts={})


def _status(**overrides: Any) -> RolloutStatus:
    status: RolloutStatus = {
        "active": False,
        "policy_path": "ckpt",
        "task": LAUNCH_TASK,
        "device": None,
        "policy_ready": True,
        "observations_ready": True,
        "chunks_accepted": 0,
        "last_error": None,
    }
    status.update(overrides)  # type: ignore[typeddict-item]
    return status


class FakePolicy:
    """Rollout controls whose rollout runs until stopped, or fails after ``fail_after`` polls."""

    def __init__(self, *, ready_after: int = 0, fail_after: int | None = None) -> None:
        self.calls: list[str] = []
        self.task = LAUNCH_TASK
        self.ready_after = ready_after
        self.fail_after = fail_after
        self.active = False
        self.polls = 0

    def _now(self, **overrides: Any) -> RolloutStatus:
        return _status(task=self.task, active=self.active, chunks_accepted=self.polls, **overrides)

    def set_task(self, task: str) -> RolloutStatus:
        self.calls.append("set_task")
        self.task = task
        return self._now()

    def preflight_rollout(self) -> RolloutStatus:
        self.calls.append("preflight_rollout")
        ready = self.calls.count("preflight_rollout") > self.ready_after
        return self._now(policy_ready=ready, last_error=None if ready else "loading")

    def start_rollout(self) -> RolloutStatus:
        self.calls.append("start_rollout")
        self.active = True
        return self._now()

    def rollout_status(self) -> RolloutStatus:
        self.polls += 1
        if self.fail_after is not None and self.polls >= self.fail_after:
            self.active = False
            return self._now(last_error="policy returned NaN")
        return self._now()

    def stop_rollout(self) -> RolloutStatus:
        self.calls.append("stop_rollout")
        self.active = False
        return self._now()


class FakeApp:
    def __init__(self) -> None:
        self.stopped = False

    def stop(self) -> None:
        self.stopped = True


def _subject(policy: FakePolicy, app: FakeApp, **config: Any) -> PolicySubject:
    subject = PolicySubject(
        **{"policy_path": "ckpt", "joint_names": JOINTS, "poll_s": 0.01, "rollout_s": 0.1, **config}
    )
    subject._connect = lambda deadline: (app, policy)  # type: ignore[method-assign]
    return subject


def test_module_env_configures_the_launched_policy_module() -> None:
    subject = PolicySubject(policy_path="ckpt", joint_names=JOINTS, fps=15.0, device="cuda")

    assert subject.module_env() == {
        "LEROBOTPOLICYMODULE__POLICY_PATH": "ckpt",
        "LEROBOTPOLICYMODULE__TASK": LAUNCH_TASK,
        "LEROBOTPOLICYMODULE__JOINT_NAMES": json.dumps(list(JOINTS)),
        "LEROBOTPOLICYMODULE__FPS": "15.0",
        "LEROBOTPOLICYMODULE__ROBOT_TYPE": "",
        "LEROBOTPOLICYMODULE__IMAGE_WIDTH": "640",
        "LEROBOTPOLICYMODULE__IMAGE_HEIGHT": "480",
        "LEROBOTPOLICYMODULE__DEVICE": "cuda",
    }


def test_live_environment_launches_with_the_subject_module_env() -> None:
    subject = PolicySubject(policy_path="ckpt", joint_names=JOINTS)
    environment = MujocoEnvironment(blueprint=["xarm-sim-policy"])

    environment.preflight(subject)
    subject.preflight(environment)

    assert environment._module_env == subject.module_env()


def test_preflight_refuses_an_environment_without_a_live_robot() -> None:
    subject = PolicySubject(policy_path="ckpt", joint_names=JOINTS)

    with pytest.raises(RuntimeError, match="needs a live robot"):
        subject.preflight(object())  # type: ignore[arg-type]


def test_run_sets_the_task_rolls_out_and_stops(tmp_path: Path) -> None:
    policy, app = FakePolicy(ready_after=2), FakeApp()

    trajectory = _subject(policy, app).run("pick up the cube", ENV, tmp_path, timeout_s=5.0)

    assert policy.task == "pick up the cube"
    assert policy.calls[0] == "set_task"
    assert policy.calls.count("preflight_rollout") == 3
    assert policy.calls[-2:] == ["start_rollout", "stop_rollout"]
    assert app.stopped
    assert trajectory.extra.ended_by == "answer"
    assert trajectory.steps[0].message == "pick up the cube"
    assert trajectory.final_answer.startswith("rollout ended (answer) after ")
    lines = [json.loads(line) for line in (tmp_path / STATUS_FILE).read_text().splitlines()]
    assert lines[0]["policy_ready"] and lines[-1]["active"] is False
    assert all("time" in line for line in lines)


def test_a_policy_error_ends_the_case_as_an_error(tmp_path: Path) -> None:
    policy, app = FakePolicy(fail_after=2), FakeApp()

    trajectory = _subject(policy, app, rollout_s=5.0).run("pick", ENV, tmp_path, timeout_s=5.0)

    assert trajectory.extra.ended_by == "error"
    assert trajectory.extra.error == "policy returned NaN"
    assert policy.calls[-1] == "stop_rollout"


def test_a_policy_that_never_gets_ready_is_an_error(tmp_path: Path) -> None:
    policy, app = FakePolicy(ready_after=1000), FakeApp()
    subject = _subject(policy, app, ready_timeout_s=0.05)

    trajectory = subject.run("pick", ENV, tmp_path, timeout_s=5.0)

    assert (trajectory.extra.ended_by, trajectory.extra.error) == ("error", "loading")
    assert "start_rollout" not in policy.calls
    assert app.stopped


def test_rollout_without_rollout_s_runs_to_the_case_deadline(tmp_path: Path) -> None:
    policy, app = FakePolicy(), FakeApp()
    subject = _subject(policy, app)
    subject.config.rollout_s = None

    trajectory = subject.run("pick", ENV, tmp_path, timeout_s=0.1)

    assert trajectory.extra.ended_by == "timeout"
    assert policy.calls[-1] == "stop_rollout"
