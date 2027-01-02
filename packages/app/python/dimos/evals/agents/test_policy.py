# Copyright 2026-2027 Dimensional Inc.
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
import time
from typing import TYPE_CHECKING, Any, Literal, cast

import pytest
from pytest_mock import MockerFixture

from dimos.evals.agents.policy import LAUNCH_TASK, STATUS_FILE, PolicySubject
from dimos.evals.environments.mujoco_sim import MujocoEnvironment
from dimos.evals.types import RunningEnvironment
from dimos.imitation.policy.lerobot.module import RolloutControlSpec, RolloutStatus

if TYPE_CHECKING:
    from dimos.porcelain.dimos import Dimos

StopOutcome = Literal["stopped", "still_active", "cancel_failed", "raises", "policy_failed"]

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
        "rollout_error": None,
        "stop_error": None,
    }
    return cast("RolloutStatus", {**status, **overrides})


class FakePolicy:
    """Scripted rollout controls; each flag makes one RPC misbehave."""

    def __init__(
        self,
        *,
        ready_after: int = 0,
        fail_after: int | None = None,
        slow_load: bool = False,
        start_fails: bool = False,
        stop: StopOutcome = "stopped",
        load_error: str | None = None,
    ) -> None:
        self.calls: list[str] = []
        self.task = LAUNCH_TASK
        self.ready_after = ready_after
        self.fail_after = fail_after
        self.slow_load = slow_load
        self.start_fails = start_fails
        self.stop = stop
        self.load_error = load_error
        self.loaded = False
        self.active = False
        self.polls = 0

    def _now(self, **overrides: Any) -> RolloutStatus:
        now = {
            "task": self.task,
            "active": self.active,
            "chunks_accepted": self.polls,
            "policy_ready": self.loaded,
        }
        return _status(**{**now, **overrides})

    def set_task(self, task: str) -> RolloutStatus:
        self.calls.append("set_task")
        self.task = task
        return self._now()

    def preflight_rollout(self) -> RolloutStatus:
        self.calls.append("preflight_rollout")
        if self.slow_load:
            raise TimeoutError("RPC call timed out")
        if self.load_error:
            return self._now(policy_ready=False, last_error=self.load_error)
        if self.calls.count("preflight_rollout") > self.ready_after:
            self.loaded = True
            return self._now()
        return self._now(policy_ready=False, observations_ready=False, last_error="no image")

    def start_rollout(self) -> RolloutStatus:
        self.calls.append("start_rollout")
        self.active = True
        if self.start_fails:
            raise TimeoutError("RPC call timed out")
        return self._now()

    def rollout_status(self) -> RolloutStatus:
        self.calls.append("rollout_status")
        self.polls += 1
        if self.slow_load and self.polls >= 2:
            self.loaded = True
        if self.fail_after is not None and self.polls >= self.fail_after:
            self.active = False
            return self._now(last_error="policy returned NaN", rollout_error="policy returned NaN")
        return self._now()

    def stop_rollout(self) -> RolloutStatus:
        self.calls.append("stop_rollout")
        if self.stop == "raises":
            raise TimeoutError("RPC call timed out")
        if self.stop == "still_active":
            problem = "policy rollout did not stop within 2.0 seconds"
            return self._now(last_error=problem, stop_error=problem)
        if self.stop == "cancel_failed":
            self.active = False
            problem = "Failed to cancel policy trajectory"
            return self._now(last_error=problem, stop_error=problem)
        if self.stop == "policy_failed":
            self.active = False
            return self._now(last_error="policy returned NaN", rollout_error="policy returned NaN")
        self.active = False
        return self._now()


class FakeApp:
    def __init__(self) -> None:
        self.stopped = False

    def stop(self) -> None:
        self.stopped = True


def _subject(policy: FakePolicy, app: FakeApp, **config: Any) -> PolicySubject:
    class Connected(PolicySubject):
        def _connect(
            self, ready_by: float, instance_name: str | None
        ) -> tuple[Dimos, RolloutControlSpec]:
            return cast("tuple[Dimos, RolloutControlSpec]", (app, policy))

    return Connected(
        **{
            "policy_path": "ckpt",
            "joint_names": JOINTS,
            "poll_s": 0.01,
            "rollout_s": 0.1,
            "settle_s": 0.0,
            **config,
        }
    )


def test_module_env_configures_the_launched_policy_module() -> None:
    subject = PolicySubject(policy_path="ckpt", joint_names=JOINTS, fps=15.0, device="cuda")

    assert subject.module_env() == {
        "LEROBOTPOLICYMODULE__POLICY_PATH": "ckpt",
        "LEROBOTPOLICYMODULE__TASK": LAUNCH_TASK,
        "LEROBOTPOLICYMODULE__JOINT_NAMES": json.dumps(list(JOINTS)),
        "LEROBOTPOLICYMODULE__FPS": "15.0",
        "LEROBOTPOLICYMODULE__DEVICE": "cuda",
    }


def test_the_policy_is_found_by_its_rollout_protocol_whatever_its_name(
    mocker: MockerFixture,
) -> None:
    app = mocker.MagicMock()
    mocker.patch("dimos.porcelain.dimos.Dimos.connect", return_value=app)
    subject = PolicySubject(policy_path="ckpt", joint_names=JOINTS)

    _, policy = subject._connect(time.monotonic() + 5.0, None)

    app.find_module_by_spec.assert_called_once_with(RolloutControlSpec, instance_name=None)
    assert policy is app.find_module_by_spec.return_value


def test_live_environment_launches_with_the_subject_module_env() -> None:
    subject = PolicySubject(policy_path="ckpt", joint_names=JOINTS)
    environment = MujocoEnvironment(blueprint=["xarm-sim-policy"])

    environment.preflight(subject)
    subject.preflight(environment)

    assert environment._module_env == subject.module_env()


def test_run_sets_the_task_rolls_out_and_stops(tmp_path: Path) -> None:
    policy, app = FakePolicy(ready_after=2), FakeApp()

    trajectory = _subject(policy, app).run("pick up the cube", ENV, tmp_path, timeout_s=5.0)

    assert policy.task == "pick up the cube"
    assert policy.calls[0] == "set_task"
    assert policy.calls.count("preflight_rollout") == 3
    assert [call for call in policy.calls if call != "rollout_status"][-2:] == [
        "start_rollout",
        "stop_rollout",
    ]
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

    assert (trajectory.extra.ended_by, trajectory.extra.error) == ("error", "no image")
    assert "start_rollout" not in policy.calls
    assert app.stopped


def test_a_policy_error_first_seen_in_the_stop_reply_is_an_error(tmp_path: Path) -> None:
    policy, app = FakePolicy(stop="policy_failed"), FakeApp()

    trajectory = _subject(policy, app).run("pick", ENV, tmp_path, timeout_s=5.0)

    assert (trajectory.extra.ended_by, trajectory.extra.error) == ("error", "policy returned NaN")
    assert app.stopped


@pytest.mark.parametrize("stop", ["still_active", "cancel_failed", "raises"])
def test_a_failed_stop_is_reported_but_the_rollout_is_graded(
    tmp_path: Path, stop: StopOutcome
) -> None:
    policy, app = FakePolicy(stop=stop), FakeApp()

    trajectory = _subject(policy, app).run("pick", ENV, tmp_path, timeout_s=5.0)

    assert (trajectory.extra.ended_by, trajectory.extra.error) == ("answer", "")
    assert "STOP NOT CONFIRMED" in trajectory.final_answer


def test_a_failed_start_still_stops_the_rollout(tmp_path: Path) -> None:
    policy, app = FakePolicy(start_fails=True), FakeApp()

    trajectory = _subject(policy, app).run("pick", ENV, tmp_path, timeout_s=5.0)

    assert trajectory.extra.ended_by == "error"
    assert policy.calls[-2:] == ["start_rollout", "stop_rollout"]


def test_a_preflight_that_times_out_waits_for_the_load_without_a_second_one(
    tmp_path: Path,
) -> None:
    policy, app = FakePolicy(slow_load=True), FakeApp()

    trajectory = _subject(policy, app).run("pick", ENV, tmp_path, timeout_s=5.0)

    assert policy.calls.count("preflight_rollout") == 1
    assert policy.calls.index("rollout_status") < policy.calls.index("start_rollout")
    assert trajectory.extra.ended_by == "answer"


class FakeClock:
    """The subject's ``time``: sleeping moves the clock, so no test waits or races."""

    def __init__(self) -> None:
        self.now = 0.0

    def monotonic(self) -> float:
        return self.now

    def time(self) -> float:
        return 1_800_000_000.0 + self.now

    def sleep(self, seconds: float) -> None:
        self.now += max(0.0, seconds)


def test_setup_time_is_not_taken_from_the_rollout(tmp_path: Path, mocker: MockerFixture) -> None:
    mocker.patch("dimos.evals.agents.rollout.time", FakeClock())
    policy, app = FakePolicy(ready_after=20), FakeApp()
    subject = _subject(policy, app, rollout_s=None, poll_s=1.0)

    trajectory = subject.run("pick", ENV, tmp_path, timeout_s=10.0)

    assert trajectory.extra.ended_by == "timeout"
    assert policy.polls == 9
    assert policy.calls[-1] == "stop_rollout"


def test_a_checkpoint_that_cannot_load_fails_at_once(tmp_path: Path) -> None:
    policy, app = FakePolicy(load_error="Policy image shape does not match"), FakeApp()

    trajectory = _subject(policy, app).run("pick", ENV, tmp_path, timeout_s=5.0)

    assert trajectory.extra.error == "Policy image shape does not match"
    assert policy.calls == ["set_task", "preflight_rollout"]


class StalledStatus:
    """A status RPC that never answers: it uses up the whole wait it is given."""

    def __init__(self) -> None:
        self.waits: list[float] = []

    def call_with_timeout(self, rpc_timeout: float) -> RolloutStatus:
        self.waits.append(rpc_timeout)
        raise TimeoutError("RPC call timed out")


def test_a_stalled_status_call_does_not_hold_back_the_stop(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    policy, app = FakePolicy(), FakeApp()
    stalled = StalledStatus()
    mocker.patch.object(policy, "rollout_status", stalled)

    trajectory = _subject(policy, app, rollout_s=30.0).run("pick", ENV, tmp_path, timeout_s=60.0)

    assert policy.calls[-1] == "stop_rollout"
    assert len(stalled.waits) == 1 and stalled.waits[0] <= 30.0
    assert trajectory.extra.ended_by == "answer"


def test_verify_candidate_before_start(tmp_path: Path) -> None:
    policy, app = FakePolicy(), FakeApp()
    trajectory = _subject(policy, app, candidate_sha256="a" * 64).run(
        "pick up the cube", ENV, tmp_path, timeout_s=5.0
    )
    assert "Preflight candidate differs" in trajectory.extra.error
    assert "start_rollout" not in policy.calls
    assert app.stopped


@pytest.mark.parametrize("changed_at", ["start_rollout", "rollout_status", "stop_rollout"])
def test_pinned_rollout_stops_on_first_candidate_mismatch(
    tmp_path: Path, mocker: MockerFixture, changed_at: str
) -> None:
    mocker.patch("dimos.evals.agents.rollout.time", FakeClock())
    candidate = "1" * 64

    class ChangedPolicy(FakePolicy):
        def _now(self, **overrides: Any) -> RolloutStatus:
            status = super()._now(**overrides)
            if self.calls[-1] != changed_at:
                status["candidate_sha256"] = candidate
            elif changed_at != "start_rollout":
                status["candidate_sha256"] = "2" * 64
            return status

    policy, app = ChangedPolicy(stop="cancel_failed"), FakeApp()
    trajectory = _subject(policy, app, candidate_sha256=candidate).run(
        "pick", ENV, tmp_path, timeout_s=5.0
    )
    remaining = policy.calls[policy.calls.index(changed_at) + 1 :]
    assert remaining == ([] if changed_at == "stop_rollout" else ["stop_rollout"])
    assert trajectory.extra.ended_by == "error"
    assert "Loaded candidate changed" in trajectory.extra.error
    assert "STOP NOT CONFIRMED: Failed to cancel policy trajectory" in trajectory.extra.error
    assert app.stopped


def test_pinned_rollout_preserves_both_start_and_stop_failure(tmp_path: Path) -> None:
    candidate = "1" * 64

    class PinnedPolicy(FakePolicy):
        def _now(self, **overrides: Any) -> RolloutStatus:
            return super()._now(candidate_sha256=candidate, **overrides)

    policy, app = PinnedPolicy(start_fails=True, stop="cancel_failed"), FakeApp()
    trajectory = _subject(policy, app, candidate_sha256=candidate).run(
        "pick", ENV, tmp_path, timeout_s=5.0
    )
    assert trajectory.extra.ended_by == "error"
    assert "RPC call timed out" in trajectory.extra.error
    assert "STOP NOT CONFIRMED: Failed to cancel policy trajectory" in trajectory.extra.error
    assert app.stopped
